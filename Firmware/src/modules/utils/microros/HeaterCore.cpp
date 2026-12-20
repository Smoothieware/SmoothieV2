#include "HeaterCore.h"

#include <cmath>

namespace HeaterCore {
namespace {
using MotionCore::Family;
using MotionCore::Op;
using OperationState::Event;

bool valid_target(double t, const Info &info)
{
    // Rejected, never clamped: a ROS target is applied literally.
    return std::isfinite(t) && t > min_target_celsius && t >= info.min_c && t <= info.max_c;
}

bool same_target(float a, double b) { return std::fabs(static_cast<double>(a) - b) <= 0.001; }
}  // namespace

Op *Core::slot(uint64_t op_id)
{
    if (op_id == 0) return nullptr;
    for (Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}

const Op *Core::find(uint64_t op_id) const { return const_cast<Core *>(this)->slot(op_id); }

bool Core::active() const
{
    for (const Op &op : ops_)
        if (op.id != 0 && !OperationState::terminal(op.state)) return true;
    for (unsigned h = 0; h < max_heaters; ++h)
        if ((ros_heat_ & (1u << h)) && hw_.target(h) > 0.0F) return true;
    return false;
}

bool Core::tuning(unsigned heater) const
{
    if (tuning_ == 0) return false;
    const Op *op = find(tuning_);
    return op != nullptr && !OperationState::terminal(op->state) && op->axes == heater;
}

Op &Core::record(uint64_t id, Family f, unsigned heater, uint64_t now_ms)
{
    // Reuse the oldest finished slot; the caller checked that one exists.
    unsigned at = next_slot_;
    for (unsigned n = 0; n < op_capacity; ++n, at = (at + 1) % op_capacity)
        if (ops_[at].id == 0 || OperationState::terminal(ops_[at].state)) break;
    next_slot_ = (at + 1) % op_capacity;
    Op &op = ops_[at];
    op = Op{};
    op.id = id;
    op.family = f;
    op.state = OperationState::State::Accepted;
    op.result = Status::Pending;
    op.started_ms = now_ms;
    op.axes = static_cast<uint8_t>(heater);
    (void)OperationState::apply(op.state, Event::Start);
    waits_[at] = Wait{};
    return op;
}

void Core::end(Op &op, Event e, Status result, uint64_t now_ms)
{
    if (e == Event::CancelDone) (void)OperationState::apply(op.state, Event::CancelRequested);
    if (!OperationState::apply(op.state, e)) return;
    op.result = result;
    op.ended_ms = now_ms;
}

void Core::end_waits(unsigned heater, Status result, uint64_t now_ms)
{
    for (Op &op : ops_)
        if (op.id != 0 && op.family == Family::HeaterWait && op.axes == heater && !OperationState::terminal(op.state))
            end(op, Event::Failed, result, now_ms);
}

Status Core::apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    op_id = 0;
    if (r.operation < set_target || r.operation > set_pid) return Status::Invalid;
    if (r.heater >= max_heaters || !hw_.info(r.heater).present) return Status::NotConfigured;
    const Info &info = hw_.info(r.heater);
    if (info.readonly) return Status::Unsupported;  // no heater: nothing to write
    const unsigned h = r.heater;

    switch (r.operation) {
    case set_pid: {
        auto gain_ok = [](double g) { return std::isfinite(g) && g >= 0.0 && g <= max_pid_gain; };
        if (!gain_ok(r.kp) || !gain_ok(r.ki) || !gain_ok(r.kd) || (r.kp == 0.0 && r.ki == 0.0 && r.kd == 0.0))
            return Status::Invalid;
        if (hw_.halted()) return Status::Faulted;
        if (tuning(h)) return Status::Busy;  // the tune restores its own starting gains
        hw_.write_pid(h, {static_cast<float>(r.kp), static_cast<float>(r.ki), static_cast<float>(r.kd)});
        return Status::Ok;
    }
    case set_target:
        if (!valid_target(r.target_c, info)) return Status::Invalid;
        hw_.write_target(h, static_cast<float>(r.target_c));
        ros_heat_ |= static_cast<uint8_t>(1u << h);
        end_waits(h, Status::Conflict, now_ms);
        return Status::Ok;

    case off:
        hw_.write_off(h);
        ros_heat_ &= static_cast<uint8_t>(~(1u << h));
        end_waits(h, Status::Conflict, now_ms);
        return Status::Ok;

    case wait: {
        if (!std::isfinite(r.target_c) || !std::isfinite(r.tolerance_c) || r.tolerance_c <= 0.0 ||
            r.timeout_ms < min_timeout_ms || r.timeout_ms > max_timeout_ms || r.dwell_ms > max_dwell_ms ||
            r.dwell_ms > r.timeout_ms)
            return Status::Invalid;
        // A wait names the target it waits for: the heater must be set to it.
        if (hw_.target(h) <= 0.0F || !same_target(hw_.target(h), r.target_c)) return Status::Conflict;
        unsigned live = 0;
        for (const Op &op : ops_) {
            if (op.id == 0 || OperationState::terminal(op.state)) continue;
            if (op.family == Family::HeaterWait && op.axes == h) return Status::Busy;
            ++live;
        }
        if (live >= op_capacity) return Status::Capacity;
        op_id = next_op++;
        Op &op = record(op_id, Family::HeaterWait, h, now_ms);
        Wait &w = waits_[&op - ops_];
        w.target = hw_.target(h);
        w.tolerance = static_cast<float>(r.tolerance_c);
        w.dwell_ms = r.dwell_ms;
        w.timeout_ms = r.timeout_ms;
        return Status::Ok;
    }

    default: {  // autotune
        if (!valid_target(r.target_c, info)) return Status::Invalid;
        const unsigned cycles = r.cycles == 0 ? default_tune_cycles : r.cycles;
        if (cycles < min_tune_cycles || cycles > max_tune_cycles) return Status::Invalid;
        const uint32_t timeout = r.timeout_ms == 0 ? max_timeout_ms : r.timeout_ms;
        if (timeout < min_timeout_ms || timeout > max_timeout_ms) return Status::Invalid;
        if (tuning_ != 0) return Status::Busy;
        unsigned live = 0;
        for (const Op &op : ops_) live += op.id != 0 && !OperationState::terminal(op.state);
        if (live >= op_capacity) return Status::Capacity;
        end_waits(h, Status::Conflict, now_ms);  // the tune drives the heater itself
        op_id = next_op++;
        (void)record(op_id, Family::HeaterAutotune, h, now_ms);
        tune_cancel_ = false;
        tuning_ = op_id;
        tune_target_ = static_cast<float>(r.target_c);
        tune_cycles_ = static_cast<uint8_t>(cycles);
        tune_timeout_ms_ = timeout;
        return Status::Ok;
    }
    }
}

void Core::run_tune(uint64_t now_ms)
{
    Op *op = slot(tuning_);
    if (op == nullptr || OperationState::terminal(op->state)) {
        tuning_ = 0;
        return;
    }
    const unsigned h = op->axes;
    const uint64_t id = tuning_;
    if (tune_cancel_) {  // cancelled before it started
        tuning_ = 0;
        end(*op, Event::CancelDone, Status::Cancelled, now_ms);
        return;
    }
    const Gains before = hw_.gains(h);
    TuneEnd result = hw_.halted() ? TuneEnd::Halted : hw_.tune(h, tune_target_, tune_cycles_, tune_timeout_ms_, tune_cancel_);
    tuning_ = 0;
    if (tune_cancel_ && result == TuneEnd::Completed) result = TuneEnd::Cancelled;
    hw_.write_off(h);  // never left heating; no previous target restored
    op = slot(id);
    if (op == nullptr) return;
    if (result == TuneEnd::Completed) {
        end(*op, Event::Completed, Status::Ok, now_ms);
        return;
    }
    hw_.write_gains(h, before);  // a tune that did not finish leaves the old gains
    if (result == TuneEnd::Cancelled) end(*op, Event::CancelDone, Status::Cancelled, now_ms);
    else if (result == TuneEnd::Halted) end(*op, Event::SafetyAbort, Status::Aborted, now_ms);
    else if (result == TuneEnd::Unresolved || result == TuneEnd::Timeout) end(*op, Event::Failed, Status::Timeout, now_ms);
    else end(*op, Event::Failed, Status::Faulted, now_ms);
}

Status Core::cancel(uint64_t op_id, uint64_t now_ms)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::Invalid;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    if (op->family == Family::HeaterAutotune) {
        // Seen by the tune at its next 50 ms step, or before it starts.
        tune_cancel_ = true;
        (void)OperationState::apply(op->state, Event::CancelRequested);
        return Status::Ok;
    }
    end(*op, Event::CancelDone, Status::Cancelled, now_ms);  // the target stays set
    return Status::Ok;
}

void Core::step(uint64_t now_ms)
{
    if (hw_.halted()) ros_heat_ = 0;  // the halt turned every heater off
    for (unsigned k = 0; k < op_capacity; ++k) {
        Op &op = ops_[k];
        if (op.id == 0 || op.family != Family::HeaterWait || OperationState::terminal(op.state)) continue;
        Wait &w = waits_[k];
        const unsigned h = op.axes;
        if (hw_.halted()) {
            end(op, Event::SafetyAbort, Status::Aborted, now_ms);
            continue;
        }
        const float t = hw_.temperature(h);
        if (!std::isfinite(t)) {
            hw_.write_off(h);  // local reaction, whatever the network does
            end(op, Event::Failed, Status::Faulted, now_ms);
            continue;
        }
        if (!same_target(hw_.target(h), w.target)) {
            end(op, Event::Failed, Status::Conflict, now_ms);
            continue;
        }
        if (std::fabs(t - w.target) <= w.tolerance) {
            if (!w.in_band) {
                w.in_band = true;
                w.band_since = now_ms;
            }
            if (now_ms - w.band_since >= w.dwell_ms) {
                end(op, Event::Completed, Status::Ok, now_ms);
                continue;
            }
        } else {
            w.in_band = false;  // the dwell must be continuous
        }
        if (now_ms - op.started_ms >= w.timeout_ms) end(op, Event::Failed, Status::Timeout, now_ms);
    }
    if (tuning_ != 0) run_tune(now_ms);
}
}  // namespace HeaterCore
