#include "CommandInbox.h"

using SmoothieCommand::Admission;
using SmoothieCommand::Ingress;
using SmoothieCommand::Status;
using Kind = OperationTracker::Ingress::Kind;

CommandInbox::CommandInbox(OperationTracker &tracker, ControlAuthority &authority, Lock lock)
    : tracker_(tracker), authority_(authority), lock_(lock)
{
}

int CommandInbox::free_slot(bool reserved) const
{
    const unsigned first = reserved ? ordinary_slots : 0;
    const unsigned end = reserved ? slot_count : ordinary_slots;
    for (unsigned i = first; i < end; ++i)
        if (slots_[i].state == SlotState::Free) return static_cast<int>(i);
    return -1;
}

bool CommandInbox::renewal_by_owner(const Envelope &envelope, int session, uint64_t now_ms) const
{
    // An owner's renewal, or an owner's priority request (hold, stop, cancel,
    // fault halt) that must not wait behind running ordinary work.
    const bool reserved = (envelope.control && envelope.control_operation == SmoothieCommand::control_renew) ||
                          (!envelope.control && envelope.priority);
    return reserved && session >= 0 &&
           authority_.admit(static_cast<uint8_t>(session), envelope.lease, now_ms) == Status::Ok;
}

CommandInbox::Receipt CommandInbox::try_submit(const Envelope &envelope, uint64_t now_ms)
{
    Receipt receipt{Ingress::Rejected, Status::Invalid, no_slot};
    if (!SmoothieCommand::same_id(envelope.expected_boot_id, authority_.boot_id())) {
        receipt.status = Status::BootChanged;
        return receipt;
    }
    if (envelope.valid_for_ms == 0 || envelope.valid_for_ms > ControlAuthority::contract_max_lease_ms)
        return receipt;
    take();
    const int known = tracker_.find_session(envelope.key.session);
    // Only a validated current-owner RENEW may use the reserved slots and
    // the renewal history; anything else competes as ordinary work.
    const bool renewal = renewal_by_owner(envelope, known, now_ms);
    // Priority requests keep the ordinary history (their opcode is reported).
    const OperationTracker::Lane lane = renewal && envelope.control ? OperationTracker::Lane::Renewal
                                                                    : OperationTracker::Lane::Ordinary;
    const int slot = free_slot(renewal);
    const bool may_register = envelope.control && envelope.control_operation == SmoothieCommand::control_acquire;
    const OperationTracker::Ingress in =
        tracker_.ingress(envelope.key, envelope.hash, envelope.opcode, lane, may_register, slot >= 0, now_ms);
    switch (in.kind) {
    case Kind::New: {
        Slot &s = slots_[slot];
        s.state = SlotState::Reserved;
        s.handle = {in.lane, in.record};
        s.envelope = envelope;
        s.expiry_ms = now_ms + envelope.valid_for_ms;
        receipt = {Ingress::Queued, Status::Pending, static_cast<uint8_t>(slot)};
        break;
    }
    case Kind::Duplicate:
        receipt = {Ingress::Duplicate, tracker_.outcome({in.lane, in.record}).status, no_slot};
        break;
    case Kind::Conflict: receipt.status = Status::Conflict; break;
    case Kind::HistoryExpired: receipt.status = Status::HistoryExpired; break;
    case Kind::Capacity: receipt.status = Status::Capacity; break;
    case Kind::UnknownSession: receipt.status = Status::NotOwner; break;
    case Kind::Invalid: receipt.status = Status::Invalid; break;
    }
    give();
    return receipt;
}

void CommandInbox::commit(uint8_t slot)
{
    if (slot >= slot_count) return;
    take();
    if (slots_[slot].state == SlotState::Reserved) {
        slots_[slot].state = SlotState::Queued;
        slots_[slot].order = next_order_++;
    }
    give();
}

void CommandInbox::abandon(uint8_t slot, uint64_t now_ms)
{
    if (slot >= slot_count) return;
    take();
    if (slots_[slot].state == SlotState::Reserved) {
        tracker_.complete(slots_[slot].handle, Admission::Rejected, Status::Invalid, 0, now_ms);
        slots_[slot].state = SlotState::Free;
    }
    give();
}

unsigned CommandInbox::queued() const
{
    take();
    unsigned count = 0;
    for (const Slot &s : slots_) count += s.state == SlotState::Queued;
    give();
    return count;
}

Status CommandInbox::lookup(const SmoothieCommand::RequestKey &key, OperationTracker::Outcome &out, uint64_t now_ms) const
{
    take();
    const Status status = tracker_.lookup(key, out, now_ms);
    give();
    return status;
}

Status CommandInbox::admit_legacy(uint64_t now_ms) const
{
    take();
    const Status status = authority_.admit_legacy(now_ms);
    give();
    return status;
}

void CommandInbox::takeover()
{
    take();
    authority_.revoke();
    give();
}

bool CommandInbox::lease_held(uint64_t now_ms) const
{
    take();
    const bool held = authority_.held(now_ms);
    give();
    return held;
}

unsigned CommandInbox::pump_pass(Adapter adapter, void *adapter_context, LocalProbe probe, void *probe_context,
                                 uint64_t now_ms, bool renewals_only)
{
    unsigned ran = 0;
    // Bounded: at most the reserved slots, each freed as it runs.
    while (ran < slot_count - ordinary_slots && pump(adapter, adapter_context, probe, probe_context, now_ms, true)) ++ran;
    if (!renewals_only && pump(adapter, adapter_context, probe, probe_context, now_ms, false)) ++ran;
    return ran;
}

bool CommandInbox::pump(Adapter adapter, void *adapter_context, LocalProbe probe, void *probe_context, uint64_t now_ms,
                        bool reserved_only)
{
    take();
    // Reserved (renewal) slots first, then ordinary slots in arrival order.
    int chosen = -1;
    for (unsigned i = ordinary_slots; i < slot_count && chosen < 0; ++i)
        if (slots_[i].state == SlotState::Queued) chosen = static_cast<int>(i);
    for (unsigned i = 0; i < ordinary_slots && chosen < 0 && !reserved_only; ++i) {
        if (slots_[i].state != SlotState::Queued) continue;
        int oldest = static_cast<int>(i);
        for (unsigned j = i + 1; j < ordinary_slots; ++j)
            if (slots_[j].state == SlotState::Queued && slots_[j].order - slots_[oldest].order > 0x80000000u)
                oldest = static_cast<int>(j);
        chosen = oldest;
    }
    if (chosen < 0) {
        give();
        return false;
    }
    Slot &slot = slots_[chosen];
    slot.state = SlotState::Executing;
    const Envelope e = slot.envelope;
    const OperationTracker::Handle handle = slot.handle;
    const uint8_t session = tracker_.outcome(handle).session;
    authority_.expire(now_ms);

    Status status = Status::Ok;
    uint64_t operation = 0;
    bool run_adapter = false;
    if (now_ms >= slot.expiry_ms) {
        status = Status::Expired;
    } else if (e.control) {
        switch (e.control_operation) {
        case SmoothieCommand::control_acquire: {
            give();  // the probe reads module state; never under this lock
            const ControlAuthority::Local local = probe(probe_context);
            take();
            status = authority_.acquire(session, e.lease_duration_ms, local, now_ms);
            break;
        }
        case SmoothieCommand::control_renew:
            status = authority_.renew(session, e.lease, e.lease_duration_ms, now_ms);
            break;
        case SmoothieCommand::control_release:
            status = authority_.release(session, e.lease, now_ms);
            break;
        default: status = Status::Invalid; break;
        }
        if (status == Status::Ok && e.control_operation != SmoothieCommand::control_release) {
            const ControlAuthority::Lease &lease = authority_.lease();
            tracker_.set_lease(handle, lease.id, lease.epoch, lease.expiry_ms);
        }
    } else {
        status = authority_.admit(session, e.lease, now_ms);
        run_adapter = status == Status::Ok;
    }
    if (run_adapter) {
        give();
        // The adapter recheck of local faults and resource generation is
        // authoritative; it runs without the inbox lock.
        const Applied applied = adapter(adapter_context, e.opcode, static_cast<uint8_t>(chosen), now_ms);
        take();
        ++applications_;
        status = applied.status;
        operation = applied.operation;
    }
    const bool accepted = status == Status::Ok || status == Status::Pending;
    tracker_.complete(handle, accepted ? Admission::Accepted : Admission::Rejected, status, operation, now_ms);
    slot.state = SlotState::Free;  // only after the outcome is recorded
    give();
    return true;
}
