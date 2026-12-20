#include "ControlAuthority.h"

using SmoothieCommand::Status;
using SmoothieCommand::LeaseRef;

ControlAuthority::ControlAuthority(const uint8_t *boot_id, uint32_t max_lease_ms)
    : max_lease_ms_(max_lease_ms < min_lease_ms ? min_lease_ms
                    : max_lease_ms > contract_max_lease_ms ? contract_max_lease_ms : max_lease_ms)
{
    std::memcpy(boot_id_, boot_id, sizeof boot_id_);
}

LeaseRef ControlAuthority::reference() const
{
    LeaseRef ref{};
    std::memcpy(ref.boot_id, boot_id_, sizeof ref.boot_id);
    if (live()) {
        ref.lease_id = lease_.id;
        ref.epoch = lease_.epoch;
    }
    return ref;
}

bool ControlAuthority::matches(uint8_t session, const LeaseRef &lease) const
{
    return live() && lease_.session == session && lease.lease_id == lease_.id && lease.epoch == lease_.epoch &&
           SmoothieCommand::same_id(lease.boot_id, boot_id_);
}

Status ControlAuthority::acquire(uint8_t session, uint32_t duration_ms, const Local &local, uint64_t now_ms)
{
    expire(now_ms);
    if (duration_ms < min_lease_ms || duration_ms > max_lease_ms_) return Status::Invalid;
    if (!local.allow_control) return Status::Disabled;
    if (!local.registry_ok) return Status::NotReady;
    if (local.fault || (supervisor_ && supervisor_->fault().latched)) return Status::Faulted;
    if (live()) return Status::Busy;  // never a silent steal, even by the same session
    if (local.local_job || local.machine_active) return Status::Busy;
    lease_ = Lease{next_lease_id_++, epoch_, session, now_ms + duration_ms};
    active_ = true;
    publish();
    return Status::Ok;
}

Status ControlAuthority::renew(uint8_t session, const LeaseRef &lease, uint32_t duration_ms, uint64_t now_ms)
{
    expire(now_ms);
    if (!matches(session, lease)) return active_ ? Status::NotOwner : Status::Expired;
    if (duration_ms < min_lease_ms || duration_ms > max_lease_ms_) return Status::Invalid;
    lease_.expiry_ms = now_ms + duration_ms;
    publish();
    // The supervisor may have ended the lease on the old deadline meanwhile.
    if (!live()) {
        end();
        return Status::Expired;
    }
    return Status::Ok;
}

Status ControlAuthority::release(uint8_t session, const LeaseRef &lease, uint64_t now_ms)
{
    expire(now_ms);
    if (!matches(session, lease)) return active_ ? Status::NotOwner : Status::Expired;
    end();
    return Status::Ok;
}

Status ControlAuthority::admit(uint8_t session, const LeaseRef &lease, uint64_t now_ms) const
{
    if (!SmoothieCommand::same_id(lease.boot_id, boot_id_)) return Status::NotOwner;
    if (!live() || now_ms >= lease_.expiry_ms) return lease.lease_id == 0 ? Status::NotOwner : Status::Expired;
    return matches(session, lease) ? Status::Ok : Status::NotOwner;
}

Status ControlAuthority::admit_legacy(uint64_t now_ms) const
{
    return held(now_ms) ? Status::Busy : Status::Ok;
}

bool ControlAuthority::expire(uint64_t now_ms)
{
    if (!active_ || (live() && now_ms < lease_.expiry_ms)) return false;
    end();
    return true;
}

void ControlAuthority::revoke()
{
    end();
}

void ControlAuthority::end()
{
    active_ = false;
    ++epoch_;
    if (supervisor_) supervisor_->clear_lease();
}

void ControlAuthority::publish()
{
    if (supervisor_) supervisor_->publish_lease(static_cast<uint32_t>(lease_.id), lease_.expiry_ms);
}
