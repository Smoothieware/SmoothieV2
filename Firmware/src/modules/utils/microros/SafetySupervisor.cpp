#include "SafetySupervisor.h"

using SmoothieCommand::Status;

constexpr uint32_t SafetySupervisor::tick_ms;  // C++14: odr-used constant needs a definition

SafetySupervisor::SafetySupervisor(Sink sink, void *context) : sink_(sink), context_(context)
{
}

void SafetySupervisor::publish_lease(uint32_t lease, uint64_t expiry_ms)
{
    // Deadline before id: a reader that sees the id sees this deadline or a later one.
    deadline_.store(static_cast<uint32_t>(expiry_ms));
    lease_.store(lease);
}

void SafetySupervisor::clear_lease()
{
    lease_.store(0);
}

bool SafetySupervisor::revoked(uint32_t lease) const
{
    return lease != 0 && revoked_.load() == lease;
}

void SafetySupervisor::arm()
{
    armed_.store(1);
}

void SafetySupervisor::disarm()
{
    armed_.store(0);
}

bool SafetySupervisor::armed() const
{
    return armed_.load() != 0;
}

void SafetySupervisor::request(Reason reason)
{
    if (reason == Reason::Takeover) pending_.fetch_or(pending_takeover);
    if (reason == Reason::FaultHalt) pending_.fetch_or(pending_fault_halt);
}

SafetySupervisor::Reason SafetySupervisor::tick(uint64_t now_ms)
{
    Reason reason = Reason::None;
    const uint32_t pending = pending_.exchange(0);
    // Consistent (lease, deadline) pair: retry-free, a changing lease skips this tick.
    const uint32_t lease = lease_.load();
    const uint32_t deadline = deadline_.load();
    if (lease != 0 && lease == lease_.load() && revoked_.load() != lease &&
        static_cast<int32_t>(static_cast<uint32_t>(now_ms) - deadline) >= 0) {
        revoked_.store(lease);  // the authority treats this lease as gone from now on
        reason = Reason::LeaseExpired;
    }
    if (pending & pending_takeover) {
        if (lease != 0) revoked_.store(lease);
        reason = Reason::Takeover;
    }
    const bool fault_halt = (pending & pending_fault_halt) != 0;
    if (fault_halt) reason = Reason::FaultHalt;
    // Level check: armed work with no live lease halts even when the lease
    // ended earlier while nothing was armed, or was released or expired
    // through the authority (which clears the published lease).
    if (reason == Reason::None && armed_.load() != 0) {
        if (lease == 0) reason = Reason::Released;
        else if (revoked_.load() == lease) reason = Reason::LeaseExpired;
    }
    if (reason == Reason::None) return Reason::None;
    // Losing authority halts only when ROS-owned work or outputs are armed;
    // a priority fault halt always does.
    if (!fault_halt && armed_.load() == 0) return Reason::None;
    armed_.store(0);
    sink_(context_, reason);
    fault_reason_.store(static_cast<uint32_t>(reason));
    fault_id_.fetch_add(1);
    fault_latched_.store(1);
    reconcile_.store(1);
    return reason;
}

bool SafetySupervisor::take_reconcile()
{
    return reconcile_.exchange(0) != 0;
}

SafetySupervisor::Fault SafetySupervisor::fault() const
{
    return Fault{fault_id_.load(), static_cast<Reason>(fault_reason_.load()), fault_latched_.load() != 0};
}

Status SafetySupervisor::clear(uint32_t fault_id, bool cause_present)
{
    if (fault_latched_.load() == 0 || fault_id != fault_id_.load()) return Status::Invalid;
    if (cause_present) return Status::LocalResetRequired;
    fault_latched_.store(0);
    return Status::Ok;
}
