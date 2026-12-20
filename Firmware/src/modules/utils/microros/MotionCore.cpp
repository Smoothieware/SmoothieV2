#include "MotionCore.h"

#include <cmath>

using SmoothieCommand::Status;
using OperationState::Event;
using OperationState::State;

namespace MotionCore {

namespace {
constexpr double pi = 3.14159265358979323846;
bool finite(double v) { return std::isfinite(v); }
constexpr double two_pi = 2.0 * pi;
// Allowed difference between start and end radius, and the chord error of the
// segments (mm_max_arc_error in Robot.cpp defaults to 0.01).
constexpr double arc_radius_tol_mm = 0.5, arc_radius_tol_rel = 0.001, arc_chord_error_mm = 0.01;
constexpr double arc_min_radius_mm = 0.01, arc_full_circle_eps_mm = 1e-4;
}  // namespace

double to_native(double si, bool rotary) { return rotary ? si * (180.0 / pi) : si * 1000.0; }
double to_si(double native, bool rotary) { return rotary ? native * (pi / 180.0) : native / 1000.0; }

Op *Core::slot(uint64_t op_id)
{
    if (op_id == 0) return nullptr;
    for (Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}

const Op *Core::find(uint64_t op_id) const { return const_cast<Core *>(this)->slot(op_id); }

unsigned Core::live_count() const
{
    unsigned n = 0;
    for (const Op &op : ops_) n += op.id != 0 && !OperationState::terminal(op.state);
    return n;
}

Op &Core::record(uint64_t op_id, Family f, uint8_t axes, uint64_t now_ms)
{
    Op &op = ops_[next_slot_];
    next_slot_ = (next_slot_ + 1) % op_capacity;
    op = Op{};
    op.id = op_id;
    op.family = f;
    op.state = State::Accepted;
    op.result = Status::Pending;
    op.started_ms = now_ms;
    op.axes = axes;
    return op;
}

void Core::finish(Op &op, Event e, Status s, uint64_t now_ms)
{
    if (e == Event::CancelDone && op.state != State::Cancelling) (void)OperationState::apply(op.state, Event::CancelRequested);
    if (!OperationState::apply(op.state, e)) return;
    op.result = s;
    op.ended_ms = now_ms;
    op.position_known = e == Event::Completed;
    if (e == Event::Completed && op.id > completed_fence_) completed_fence_ = op.id;
}

void Core::finish_all(Event e, Status s, uint64_t now_ms)
{
    for (Op &op : ops_)
        if (op.id != 0 && !OperationState::terminal(op.state)) finish(op, e, s, now_ms);
}

Status Core::submit_move(const MoveRequest &r, uint64_t op_id, uint64_t now_ms)
{
    if (m_.halted()) return Status::Faulted;
    if (home_op_ != 0 || stopping_) return Status::Busy;
    if (q_count_ == queue_capacity) return Status::Capacity;
    if (r.count == 0 || r.count > max_axes) return Status::Invalid;

    // Start from where the last accepted move ends.
    float from[max_axes];
    if (q_count_ != 0) {
        const Pending &last = queue_[(q_head_ + q_count_ - 1) % queue_capacity];
        for (unsigned i = 0; i < max_axes; ++i) from[i] = last.target[i];
    } else {
        m_.position(from);
    }
    float target[max_axes];
    for (unsigned i = 0; i < max_axes; ++i) target[i] = from[i];

    uint8_t mask = 0;
    bool linear = false, rotary = false;
    for (unsigned k = 0; k < r.count; ++k) {
        const Target &t = r.targets[k];
        if (t.axis >= max_axes || (mask & (1u << t.axis)) || !m_.axis(t.axis).present || !finite(t.position))
            return Status::Invalid;
        mask |= static_cast<uint8_t>(1u << t.axis);
        const AxisInfo &a = m_.axis(t.axis);
        const double native = to_native(t.position, a.rotary);
        if (!finite(native) || std::fabs(native) > 1e7) return Status::Invalid;
        if (a.min_pos <= a.max_pos && (native < a.min_pos || native > a.max_pos)) return Status::Invalid;
        target[t.axis] = static_cast<float>(native);
        (a.rotary ? rotary : linear) = true;
    }
    if (linear && !(finite(r.linear_speed) && r.linear_speed > 0)) return Status::Invalid;
    if (rotary && !(finite(r.angular_speed) && r.angular_speed > 0)) return Status::Invalid;
    if (m_.must_home()) return Status::PositionUnknown;

    // Arc geometry (X-Y plane, native millimetres).
    const bool arc = r.arc_direction != arc_none;
    double cx = 0, cy = 0, r0 = 0, r1 = 0, a0 = 0, sweep = 0, arc_len = 0;
    if (arc) {
        if (r.arc_direction > arc_counterclockwise || (mask & 3u) != 3u || m_.axis(0).rotary || m_.axis(1).rotary ||
            !finite(r.center_x) || !finite(r.center_y))
            return Status::Invalid;
        cx = to_native(r.center_x, false);
        cy = to_native(r.center_y, false);
        if (std::fabs(cx) > 1e7 || std::fabs(cy) > 1e7) return Status::Invalid;
        const double sx = from[0] - cx, sy = from[1] - cy, ex = target[0] - cx, ey = target[1] - cy;
        r0 = std::hypot(sx, sy);
        r1 = std::hypot(ex, ey);
        if (r0 < arc_min_radius_mm || r1 < arc_min_radius_mm ||
            std::fabs(r0 - r1) > std::fmax(arc_radius_tol_mm, arc_radius_tol_rel * r0))
            return Status::Invalid;
        a0 = std::atan2(sy, sx);
        const double a1 = std::atan2(ey, ex);
        const bool ccw = r.arc_direction == arc_counterclockwise;
        sweep = ccw ? a1 - a0 : a0 - a1;  // magnitude, travelling the chosen way
        if (sweep < 0) sweep += two_pi;
        if (std::hypot(target[0] - from[0], target[1] - from[1]) < arc_full_circle_eps_mm) sweep = two_pi;
        arc_len = 0.5 * (r0 + r1) * sweep;
        if (!ccw) sweep = -sweep;
    }

    // Common duration satisfying both rate classes.
    double lin = 0, rot = 0;
    for (unsigned i = 0; i < max_axes; ++i) {
        if (!m_.axis(i).present) continue;
        if (arc && i < 2) continue;  // replaced by the arc length below
        const double d = static_cast<double>(target[i]) - from[i];
        (m_.axis(i).rotary ? rot : lin) += d * d;
    }
    if (arc) lin += arc_len * arc_len;
    lin = std::sqrt(lin);
    rot = std::sqrt(rot);
    double duration = 0;
    if (lin > 0) duration = lin / to_native(r.linear_speed, false);
    if (rot > 0) {
        const double t = rot / to_native(r.angular_speed, true);
        if (t > duration) duration = t;
    }
    if (r.max_duration_ms != 0 && duration * 1000.0 > r.max_duration_ms) return Status::Invalid;
    if (duration > 0) {
        for (unsigned i = 0; i < max_axes; ++i) {
            const AxisInfo &a = m_.axis(i);
            if (!a.present || a.max_rate <= 0) continue;
            const double d = arc && i < 2 ? arc_len : std::fabs(static_cast<double>(target[i]) - from[i]);
            const double v = d / duration;
            if (v > a.max_rate * 1.000001) return Status::Invalid;
        }
    }

    Op &op = record(op_id, Family::Move, mask, now_ms);
    accepted_fence_ = op_id;
    if (duration == 0) {
        // Already there: nothing to append; completes once queued motion ends.
        (void)OperationState::apply(op.state, Event::Start);
        m_.arm(true);
        return Status::Ok;
    }
    Pending &p = queue_[(q_head_ + q_count_) % queue_capacity];
    p.op = op_id;
    for (unsigned i = 0; i < max_axes; ++i) {
        p.target[i] = target[i];
        p.from[i] = from[i];
    }
    p.rate = static_cast<float>((lin > 0 ? lin : rot) / duration);
    unsigned n = m_.segments(from, target, p.rate);
    if (n == 0) n = 1;
    p.arc = arc;
    if (arc) {
        const double rmax = std::fmax(r0, r1);
        const double step = rmax > arc_chord_error_mm ? 2.0 * std::acos(1.0 - arc_chord_error_mm / rmax) : pi;
        const double need = std::ceil(std::fabs(sweep) / step);
        if (need > n) n = need > 65535.0 ? 65535u : static_cast<unsigned>(need);
        p.cx = static_cast<float>(cx);
        p.cy = static_cast<float>(cy);
        p.r0 = static_cast<float>(r0);
        p.r1 = static_cast<float>(r1);
        p.a0 = static_cast<float>(a0);
        p.sweep = static_cast<float>(sweep);
    }
    if (n > 65535) n = 65535;
    p.segments = static_cast<uint16_t>(n);
    p.done = 0;
    ++q_count_;
    m_.arm(true);
    return Status::Ok;
}

Status Core::submit_home(uint8_t mask, uint64_t op_id, uint64_t now_ms)
{
    if (m_.halted()) return Status::Faulted;
    if (mask == 0) return Status::Invalid;
    for (unsigned i = 0; i < max_axes; ++i)
        if ((mask & (1u << i)) && !m_.axis(i).present) return Status::Invalid;
    if (live_count() != 0) return Status::Busy;
    record(op_id, Family::Home, mask, now_ms);
    accepted_fence_ = op_id;
    home_op_ = op_id;
    home_mask_ = mask;
    m_.arm(true);
    return Status::Ok;
}

Status Core::set_feed_override(double percent)
{
    if (m_.halted()) return Status::Faulted;
    if (!finite(percent) || percent < min_feed_override_percent || percent > max_feed_override_percent)
        return Status::Invalid;
    m_.set_feed_override(static_cast<float>(percent));
    return Status::Ok;
}

Status Core::set_position(const PositionRequest &r)
{
    if (m_.halted()) return Status::Faulted;
    if (r.count == 0 || r.count > max_axes) return Status::Invalid;
    float native[max_axes]{};
    uint8_t mask = 0;
    for (unsigned i = 0; i < r.count; ++i) {
        const Target &t = r.targets[i];
        if (t.axis >= max_axes || (mask & (1u << t.axis)) || !m_.axis(t.axis).present) return Status::Invalid;
        const AxisInfo &a = m_.axis(t.axis);
        const double value = to_native(t.position, a.rotary);
        if (!finite(value) || std::fabs(value) > 1e7) return Status::Invalid;
        if (a.min_pos <= a.max_pos && (value < a.min_pos || value > a.max_pos)) return Status::Invalid;
        native[t.axis] = static_cast<float>(value);
        mask |= static_cast<uint8_t>(1u << t.axis);
    }
    if (live_count() != 0 || !m_.idle()) return Status::Busy;
    for (unsigned i = 0; i < max_axes; ++i)
        if (mask & (1u << i)) m_.set_position(i, native[i]);
    return Status::Ok;
}

Status Core::hold(uint64_t op_id)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::Invalid;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    if (op->family != Family::Move) return Status::Unsupported;
    if (stopping_) return Status::Busy;
    if (!hold_) {
        hold_ = true;
        m_.feed_hold(true);
    }
    for (Op &o : ops_)
        if (o.id != 0 && o.family == Family::Move) (void)OperationState::apply(o.state, Event::HoldRequested);
    return Status::Ok;
}

Status Core::resume(uint64_t op_id)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::Invalid;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    if (!hold_ || stopping_) return Status::Conflict;
    hold_ = false;
    m_.feed_hold(false);
    for (Op &o : ops_) {
        if (o.id == 0 || o.family != Family::Move) continue;
        (void)OperationState::apply(o.state, Event::HoldReached);
        (void)OperationState::apply(o.state, Event::Resume);
    }
    return Status::Ok;
}

Status Core::stop(uint64_t op_id)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::Invalid;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    // Configured homing only stops on a halt: use FAULT_HALT for a home.
    if (op->family != Family::Move) return Status::Unsupported;
    if (!stopping_) {
        stopping_ = true;
        m_.feed_hold(true);
    }
    for (Op &o : ops_)
        if (o.id != 0 && o.family == Family::Move) (void)OperationState::apply(o.state, Event::CancelRequested);
    return Status::Ok;
}

void Core::on_halt(uint64_t now_ms)
{
    finish_all(Event::SafetyAbort, Status::Aborted, now_ms);
    q_count_ = 0;
    home_op_ = 0;
    hold_ = stopping_ = false;
    m_.arm(false);
}

void Core::step(uint64_t now_ms)
{
    if (live_count() == 0) return;
    if (m_.halted()) {
        on_halt(now_ms);
        return;
    }
    if (home_op_ != 0) {
        Op *op = slot(home_op_);
        const uint8_t mask = home_mask_;
        if (op != nullptr) (void)OperationState::apply(op->state, Event::Start);
        const uint8_t homed = m_.home(mask);
        home_op_ = 0;
        op = slot(op ? op->id : 0);
        if (m_.halted()) {
            on_halt(now_ms);
            return;
        }
        if (op != nullptr) {
            op->homed = homed;
            if ((homed & mask) == mask) finish(*op, Event::Completed, Status::Ok, now_ms);
            else finish(*op, Event::Failed, Status::PositionUnknown, now_ms);
        }
    }
    if (stopping_) {
        if (!(m_.holding() || m_.idle())) return;
        m_.discard();
        q_count_ = 0;
        hold_ = stopping_ = false;
        finish_all(Event::CancelDone, Status::Cancelled, now_ms);
    }
    if (hold_) {
        if (m_.holding() || m_.idle())
            for (Op &o : ops_)
                if (o.id != 0) (void)OperationState::apply(o.state, Event::HoldReached);
        return;
    }
    // Append while the planner has room; never wait here.
    while (q_count_ != 0 && m_.room()) {
        Pending &p = queue_[q_head_];
        Op *op = slot(p.op);
        if (op != nullptr && p.done == 0) (void)OperationState::apply(op->state, Event::Start);
        float now_pos[max_axes], delta[max_axes];
        m_.position(now_pos);
        const double f = static_cast<double>(p.done + 1) / p.segments;
        for (unsigned i = 0; i < max_axes; ++i) {
            float end = p.done + 1 == p.segments
                            ? p.target[i]
                            : static_cast<float>(p.from[i] + (static_cast<double>(p.target[i]) - p.from[i]) * f);
            if (p.arc && i < 2 && p.done + 1 != p.segments) {
                const double a = p.a0 + static_cast<double>(p.sweep) * f;
                const double rad = p.r0 + (static_cast<double>(p.r1) - p.r0) * f;
                end = static_cast<float>(i == 0 ? p.cx + rad * std::cos(a) : p.cy + rad * std::sin(a));
            }
            delta[i] = m_.axis(i).present && end != now_pos[i] ? end - now_pos[i] : NAN;
        }
        if (!m_.append(delta, p.rate) && m_.halted()) {
            on_halt(now_ms);
            return;
        }
        if (++p.done == p.segments) {
            q_head_ = (q_head_ + 1) % queue_capacity;
            --q_count_;
        }
    }
    // Every operation fully appended completes once the machine is idle.
    if (m_.idle()) {
        for (Op &o : ops_) {
            if (o.id == 0 || o.family != Family::Move || OperationState::terminal(o.state)) continue;
            bool queued = false;
            for (unsigned k = 0; k < q_count_; ++k) queued |= queue_[(q_head_ + k) % queue_capacity].op == o.id;
            if (!queued) finish(o, Event::Completed, Status::Ok, now_ms);
        }
    }
    if (live_count() == 0) m_.arm(false);
}

Snapshot Core::snapshot() const
{
    Snapshot s{};
    m_.position(s.requested);
    s.accepted_fence = accepted_fence_;
    s.completed_fence = completed_fence_;
    s.held = hold_ && m_.holding();
    s.stopping = stopping_;
    s.homed = m_.homed_mask();
    return s;
}

}  // namespace MotionCore
