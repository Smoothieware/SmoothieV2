#include "StateCore.h"

namespace StateCore {

uint8_t machine_state(const Inputs &in)
{
    if (!in.config_ok) return config_error;
    if (in.halted || in.fault_latched) return fault;
    if (in.lease_live && in.deactivated) return inactive;
    if (in.stopping) return stopping;
    if (in.held) return held;
    if (in.holding) return holding;
    if (in.ros_busy || in.local_job || in.machine_active) return running;
    return ready;
}

uint8_t session_state(const Inputs &in)
{
    return in.lease_live && !in.deactivated ? connected_active : connected_inactive;
}

uint8_t owner_class(const Inputs &in)
{
    if (in.lease_live) return owner_ros;
    if (in.local_job) return owner_local;
    return owner_none;
}

double to_si(float native, bool rotary)
{
    return rotary ? static_cast<double>(native) * 3.14159265358979323846 / 180.0 : static_cast<double>(native) / 1000.0;
}

unsigned EventLog::scan(const MotionCore::Op *ops, unsigned count, unsigned *out, unsigned max_out)
{
    if (count > capacity) count = capacity;
    unsigned n = 0;
    for (unsigned i = 0; i < count; ++i) {
        const MotionCore::Op &op = ops[i];
        if (op.id == 0) continue;
        Seen &seen = seen_[i];
        if (seen.id != op.id) {
            // The record this slot held is gone; lost if its end was never published.
            if (seen.id != 0 && (seen.state == 0xff || !OperationState::terminal(static_cast<OperationState::State>(seen.state))))
                ++overflow_;
            seen = Seen{op.id, 0xff};
        }
        if (seen.state != static_cast<uint8_t>(op.state) && n < max_out) out[n++] = i;
    }
    return n;
}

uint64_t EventLog::emitted(const MotionCore::Op *ops, unsigned slot)
{
    if (slot < capacity) seen_[slot] = Seen{ops[slot].id, static_cast<uint8_t>(ops[slot].state)};
    return ++sequence_;
}
}  // namespace StateCore
