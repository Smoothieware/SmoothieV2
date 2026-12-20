#include "ProbeCore.h"

#include <cmath>

namespace ProbeCore {
using Event = OperationState::Event;
using Family = MotionCore::Family;

Status Core::apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    op_id = 0;
    if (r.operation < probe || r.operation > level_calibrate) return Status::Invalid;
    const Info &info = hw_.info();
    const uint32_t timeout = r.timeout_ms == 0 ? default_timeout_ms : r.timeout_ms;
    if (r.operation == level_measure || r.operation == level_apply) {
        // Every legacy strategy activates (and may save) compensation while
        // it probes: no dry run or separate activation can be offered.
        return Status::Unsupported;
    }
    if (r.operation == probe) {
        if (!info.present) return Status::NotConfigured;
        if (r.axis > 2) return Status::Invalid;
        if (!std::isfinite(r.speed_mm_s) || r.speed_mm_s <= 0.0 || r.speed_mm_s > info.max_speed_mm_s)
            return Status::Invalid;
        if (!std::isfinite(r.travel_mm) || r.travel_mm < 0.0 || r.travel_mm > info.max_travel_mm)
            return Status::Invalid;
    } else if (!info.present || !info.calibration) {
        return Status::NotConfigured;
    }
    if (timeout < min_timeout_ms || timeout > max_timeout_ms) return Status::Invalid;
    if (!hw_.position_known()) return Status::PositionUnknown;
    if (pending_ != 0) return Status::Busy;
    if (hw_.triggered()) return Status::Conflict;  // stuck or already touching
    op_id = next_op++;
    Op &op = record(op_id, r.operation == probe ? Family::Probe : Family::Level, r.axis, now_ms);
    op.position_known = true;
    request_ = r;
    request_.timeout_ms = timeout;
    if (r.operation == probe && r.travel_mm == 0.0) request_.travel_mm = info.max_travel_mm;
    cancel_ = false;
    pending_ = op_id;
    return Status::Ok;
}

void Core::step(uint64_t now_ms)
{
    if (pending_ == 0) return;
    Op *op = slot(pending_);
    pending_ = 0;
    if (op != nullptr && !OperationState::terminal(op->state)) run(*op, now_ms);
}

void Core::run(Op &op, uint64_t now_ms)
{
    if (cancel_) {
        end(op, Event::CancelDone, Status::Cancelled, detail_cancelled, now_ms);
        return;
    }
    if (hw_.halted()) {
        op.position_known = false;
        end(op, Event::SafetyAbort, Status::Aborted, detail_halted, now_ms);
        return;
    }
    if (hw_.triggered()) {
        end(op, Event::Failed, Status::Conflict, detail_triggered, now_ms);
        return;
    }
    const uint64_t id = op.id;
    End result;
    if (op.family == Family::Probe) {
        float moved = 0.0F;
        result = hw_.probe(request_.axis, request_.reverse, static_cast<float>(request_.speed_mm_s),
                           static_cast<float>(request_.travel_mm), request_.timeout_ms, cancel_, moved);
        op.value = moved;  // recorded before any retract
    } else {
        result = hw_.calibrate(request_.timeout_ms, cancel_);
    }
    Op *o = slot(id);
    if (o == nullptr) return;
    if (cancel_ && result != End::Halted) result = End::Cancelled;
    switch (result) {
    case End::Halted:
        o->position_known = false;
        end(*o, Event::SafetyAbort, Status::Aborted, detail_halted, now_ms);
        return;
    case End::Cancelled: end(*o, Event::CancelDone, Status::Cancelled, detail_cancelled, now_ms); return;
    case End::Timeout: end(*o, Event::Failed, Status::Timeout, detail_timeout, now_ms); return;
    case End::NoContact:
        if (o->family == Family::Level) {
            end(*o, Event::Failed, Status::Faulted, detail_strategy_failed, now_ms);
            return;
        }
        (void)hw_.retract();  // back to the start; the failure is the missing contact
        end(*o, Event::Failed, Status::Expired, detail_no_contact, now_ms);
        return;
    case End::Contact:
        if (o->family == Family::Probe && !hw_.retract()) {
            end(*o, Event::Failed, Status::IoError, detail_retract_failed, now_ms);
            return;
        }
        end(*o, Event::Completed, Status::Ok, detail_contact, now_ms);
        return;
    }
}

Status Core::cancel(uint64_t op_id, uint64_t)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::Invalid;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    // Seen before the move starts, or by the binding while it moves.
    cancel_ = true;
    (void)OperationState::apply(op->state, Event::CancelRequested);
    return Status::Ok;
}

const Op *Core::find(uint64_t op_id) const { return const_cast<Core *>(this)->slot(op_id); }

bool Core::active() const
{
    for (const Op &op : ops_)
        if (op.id != 0 && !OperationState::terminal(op.state)) return true;
    return false;
}

Op *Core::slot(uint64_t op_id)
{
    if (op_id == 0) return nullptr;
    for (Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}

Op &Core::record(uint64_t id, Family f, uint8_t axis, uint64_t now_ms)
{
    // One operation runs at a time: the oldest finished slot is free.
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
    op.axes = static_cast<uint8_t>(1u << axis);
    (void)OperationState::apply(op.state, Event::Start);
    return op;
}

void Core::end(Op &op, Event e, Status result, uint8_t detail, uint64_t now_ms)
{
    if (e == Event::CancelDone) (void)OperationState::apply(op.state, Event::CancelRequested);
    if (!OperationState::apply(op.state, e)) return;
    op.result = result;
    op.detail = detail;
    op.ended_ms = now_ms;
}
}  // namespace ProbeCore
