#include "ToolCore.h"

#include <cmath>
#include <cstring>

namespace ToolCore {
using OperationState::Event;

namespace {
// Appends " <letter><value>" with four decimals (no printf float support needed).
void put(char *line, size_t cap, char letter, float v)
{
    size_t n = std::strlen(line);
    if (n + 24 >= cap) return;
    line[n++] = ' ';
    line[n++] = letter;
    if (v < 0.0F) {
        line[n++] = '-';
        v = -v;
    }
    const uint64_t scaled = static_cast<uint64_t>(std::llround(static_cast<double>(v) * 10000.0));
    char digits[24];
    int d = 0;
    uint64_t whole = scaled / 10000;
    do {
        digits[d++] = static_cast<char>('0' + whole % 10);
        whole /= 10;
    } while (whole != 0 && d < 20);
    while (d > 0) line[n++] = digits[--d];
    line[n++] = '.';
    const unsigned frac = static_cast<unsigned>(scaled % 10000);
    line[n++] = static_cast<char>('0' + frac / 1000);
    line[n++] = static_cast<char>('0' + frac / 100 % 10);
    line[n++] = static_cast<char>('0' + frac / 10 % 10);
    line[n++] = static_cast<char>('0' + frac % 10);
    line[n] = '\0';
}

void put_uint(char *line, size_t cap, char letter, unsigned v)
{
    size_t n = std::strlen(line);
    if (n + 14 >= cap) return;
    if (letter != '\0') line[n++] = letter;
    char digits[12];
    int d = 0;
    do {
        digits[d++] = static_cast<char>('0' + v % 10);
        v /= 10;
    } while (v != 0);
    while (d > 0) line[n++] = digits[--d];
    line[n] = '\0';
}

bool has(const Request &r, uint8_t slot) { return (r.have & (1u << slot)) != 0; }
}  // namespace

int option_slot(Service s, const char *name)
{
    if (name == nullptr) return -1;
    if (s == Service::Extruder) {
        if (std::strcmp(name, "flow_percent") == 0) return opt_flow_percent;
        if (std::strcmp(name, "filament_diameter_mm") == 0) return opt_filament_diameter;
        return -1;
    }
    if (s == Service::Cycle) {
        static const char *const names[max_values] = {"x", "y", "z", "r", "f", "q", "p"};
        for (unsigned i = 0; i < max_values; ++i)
            if (std::strcmp(name, names[i]) == 0) return static_cast<int>(i);
    }
    return -1;
}

Status Core::apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    op_id = 0;
    switch (r.service) {
    case Service::Extruder: return extruder(r, next_op, now_ms, op_id);
    case Service::Tool: return tool(r);
    case Service::Cycle: return cycle(r, next_op, now_ms, op_id);
    }
    return Status::Invalid;
}

Status Core::extruder(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    if (r.operation != set_factor && r.operation != retract && r.operation != unretract) return Status::Invalid;
    if (r.index >= max_extruders || r.index >= hw_.extruder_count() || !hw_.extruder(r.index).present)
        return Status::NotConfigured;
    const ExtruderInfo &e = hw_.extruder(r.index);
    if (r.operation == set_factor) {
        const bool flow = has(r, opt_flow_percent), dia = has(r, opt_filament_diameter);
        if (!flow && !dia) return Status::Invalid;
        const float pct = r.values[opt_flow_percent], mm = r.values[opt_filament_diameter];
        if (flow && (!std::isfinite(pct) || pct < 10.0F || pct > 500.0F)) return Status::Invalid;
        if (dia && (!std::isfinite(mm) || (mm != 0.0F && (mm < 1.0F || mm > 4.0F)))) return Status::Invalid;
        if (flow && !e.selected) return Status::Conflict;  // legacy M221 acts on the selected extruder only
        if (hw_.halted()) return Status::Faulted;
        if (running_ != 0 || !hw_.idle()) return Status::Busy;  // factors change only at idle
        if (dia) {
            line_[0] = '\0';
            std::strcpy(line_, "M200");
            put(line_, sizeof line_, 'D', mm);
            std::strcat(line_, " ");
            put_uint(line_, sizeof line_, 'P', e.tool_id);
            if (!hw_.dispatch(line_)) return Status::Busy;
        }
        if (flow) {
            hw_.set_flow(r.index, pct / 100.0F);
            flow_[r.index] = pct / 100.0F;
        }
        return Status::Ok;
    }
    // G10/G11 act on the selected extruder only.
    if (!e.selected) return Status::Conflict;
    if (e.has_hotend && (e.hotend_target_c <= 0.0F || e.hotend_c < e.hotend_target_c - hot_margin_c))
        return Status::Conflict;  // cold extrusion
    if (hw_.halted()) return Status::Faulted;
    if (running_ != 0 || !hw_.idle()) return Status::Busy;
    std::strcpy(line_, r.operation == retract ? "G10" : "G11");
    if (!hw_.dispatch(line_)) return Status::Busy;
    retract_target_ = r.index;
    retract_value_ = r.operation == retract;
    return start(MotionCore::Family::Extruder, next_op, now_ms, default_timeout_ms, op_id);
}

Status Core::tool(const Request &r)
{
    if (r.operation < select || r.operation > set_options) return Status::Invalid;
    switch (r.target) {
    case Target::Extruder:
        if (r.operation != select) return Status::Unsupported;
        if (r.index >= hw_.extruder_count() || !hw_.extruder(r.index).present) return Status::NotConfigured;
        if (hw_.halted()) return Status::Faulted;
        if (running_ != 0 || !hw_.idle()) return Status::Busy;  // logical selection, at idle
        line_[0] = '\0';
        put_uint(line_, sizeof line_, 'T', hw_.extruder(r.index).tool_id);
        return hw_.dispatch(line_) ? Status::Ok : Status::Busy;
    case Target::Laser:
        // Power is the M221 scale on the motion-synchronised power; there is
        // no arm state and no manual fire through ROS.
        if (r.operation != set_power) return Status::Unsupported;
        if (!hw_.laser_present()) return Status::NotConfigured;
        if (!std::isfinite(r.power) || r.power < 0.0F || r.power > 1.0F) return Status::Invalid;
        if (hw_.halted()) return Status::Faulted;
        hw_.set_laser_scale(r.power);
        laser_scale_ = r.power;
        return Status::Ok;
    case Target::Lathe:
    case Target::Els:
    case Target::Drilling: return Status::Unsupported;
    }
    return Status::Invalid;
}

Status Core::cycle(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id)
{
    if (r.target != Target::Drilling) return Status::Invalid;
    if (!hw_.cycles_present()) return Status::NotConfigured;
    if (hw_.halted()) return Status::Faulted;
    if (r.have >= (1u << max_values)) return Status::Invalid;
    for (unsigned i = 0; i < max_values; ++i)
        if (has(r, static_cast<uint8_t>(i)) && !std::isfinite(r.values[i])) return Status::Invalid;
    if (!has(r, opt_z) || !has(r, opt_r) || !has(r, opt_f)) return Status::Invalid;
    const float z = r.values[opt_z], rp = r.values[opt_r], f = r.values[opt_f];
    if (rp <= z || f <= 0.0F || f > 1000.0F) return Status::Invalid;
    const bool peck = has(r, opt_q), dwell = has(r, opt_p);
    if (peck && dwell) return Status::Invalid;  // G83 or G82, not both
    if (peck && (r.values[opt_q] <= 0.0F || r.values[opt_q] > rp - z)) return Status::Invalid;
    if (dwell && (r.values[opt_p] < 0.0F || r.values[opt_p] > 60.0F)) return Status::Invalid;
    const uint32_t timeout = r.timeout_ms == 0 ? default_timeout_ms : r.timeout_ms;
    if (timeout < min_timeout_ms || timeout > max_timeout_ms) return Status::Invalid;
    if (!hw_.homed_xyz()) return Status::PositionUnknown;
    if (running_ != 0 || !hw_.idle()) return Status::Busy;
    std::strcpy(line_, peck ? "G83" : dwell ? "G82" : "G81");
    if (has(r, opt_x)) put(line_, sizeof line_, 'X', r.values[opt_x]);
    if (has(r, opt_y)) put(line_, sizeof line_, 'Y', r.values[opt_y]);
    put(line_, sizeof line_, 'Z', z);
    put(line_, sizeof line_, 'R', rp);
    put(line_, sizeof line_, 'F', f * 60.0F);  // mm/s to mm/min
    if (peck) put(line_, sizeof line_, 'Q', r.values[opt_q]);
    if (dwell) put(line_, sizeof line_, 'P', hw_.dwell_in_seconds() ? r.values[opt_p] : r.values[opt_p] * 1000.0F);
    if (!hw_.dispatch(line_)) return Status::Busy;
    // G80 leaves the modal cycle at once: one hole per request.
    (void)hw_.dispatch("G80");
    retract_target_ = -1;
    return start(MotionCore::Family::Cycle, next_op, now_ms, timeout, op_id);
}

Status Core::start(MotionCore::Family f, uint64_t &next_op, uint64_t now_ms, uint32_t timeout_ms, uint64_t &op_id)
{
    unsigned at = next_slot_;
    for (unsigned n = 0; n < op_capacity; ++n, at = (at + 1) % op_capacity)
        if (ops_[at].id == 0 || OperationState::terminal(ops_[at].state)) break;
    next_slot_ = (at + 1) % op_capacity;
    Op &op = ops_[at];
    op = Op{};
    op.id = next_op++;
    op.family = f;
    op.state = OperationState::State::Accepted;
    op.result = Status::Pending;
    op.started_ms = now_ms;
    (void)OperationState::apply(op.state, Event::Start);
    running_ = op.id;
    deadline_ms_ = now_ms + timeout_ms;
    op_id = op.id;
    return Status::Ok;
}

void Core::step(uint64_t now_ms)
{
    Op *op = slot(running_);
    if (op == nullptr) return;
    if (hw_.halted()) {
        stopping_ = 0;
        end(*op, Event::SafetyAbort, Status::Aborted, detail_halted, now_ms);
        return;
    }
    if (stopping_ != 0) {
        finish_stop(now_ms);
    } else if (hw_.idle()) {
        if (retract_target_ >= 0) retracted_[retract_target_] = retract_value_;
        end(*op, Event::Completed, Status::Ok, detail_done, now_ms);
    } else if (now_ms > deadline_ms_) {
        stopping_ = 2;
        hw_.hold(true);
        finish_stop(now_ms);
    }
}

// Drops the remaining motion once the feed hold has stopped the steppers.
void Core::finish_stop(uint64_t now_ms)
{
    Op *op = slot(running_);
    if (op == nullptr || stopping_ == 0 || (!hw_.holding() && !hw_.idle())) return;
    hw_.discard();  // retract state stays as it was: the move may be partial
    hw_.hold(false);
    const uint8_t why = stopping_;
    stopping_ = 0;
    if (why == 1) end(*op, Event::CancelDone, Status::Cancelled, detail_cancelled, now_ms);
    else end(*op, Event::Failed, Status::Timeout, detail_timeout, now_ms);
}

Status Core::cancel(uint64_t op_id, uint64_t now_ms)
{
    Op *op = slot(op_id);
    if (op == nullptr) return Status::HistoryExpired;
    if (OperationState::terminal(op->state)) return Status::Conflict;
    if (stopping_ == 0) {
        (void)OperationState::apply(op->state, Event::CancelRequested);
        stopping_ = 1;
        hw_.hold(true);
    }
    finish_stop(now_ms);
    return Status::Ok;
}

const Op *Core::find(uint64_t op_id) const { return const_cast<Core *>(this)->slot(op_id); }

bool Core::active() const { return running_ != 0; }

Op *Core::slot(uint64_t op_id)
{
    if (op_id == 0) return nullptr;
    for (Op &op : ops_)
        if (op.id == op_id) return &op;
    return nullptr;
}

void Core::end(Op &op, Event e, Status result, uint8_t detail, uint64_t now_ms)
{
    if (e == Event::CancelDone) (void)OperationState::apply(op.state, Event::CancelRequested);
    if (!OperationState::apply(op.state, e)) return;
    op.result = result;
    op.detail = detail;
    op.ended_ms = now_ms;
    if (op.id == running_) {
        running_ = 0;
        retract_target_ = -1;
    }
}
}  // namespace ToolCore
