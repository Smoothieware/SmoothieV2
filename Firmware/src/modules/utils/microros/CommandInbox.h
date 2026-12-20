#pragma once

#include "CommandContracts.h"
#include "ControlAuthority.h"
#include "OperationTracker.h"

// Fixed-slot command ingress between the ROS task and the command thread
// (architecture-and-lifecycle.md "Command path and lifetimes").
//
// ROS task:  try_submit() decides ingress and reserves a slot; the caller
//            copies the payload into that slot's storage, then commit().
//            The Receipt is answered at once; the outcome comes from lookup().
// Command:   pump() takes at most one committed slot, rechecks expiry and
//            authority, applies it through the adapter, records the outcome
//            in the tracker and only then frees the slot.
//
// Eight ordinary slots plus two reserved for a validated current-owner
// RENEW. One lock (injected; none in tests) guards every member; it is
// never held while the adapter runs or while the caller copies a payload.
class CommandInbox {
public:
    static constexpr unsigned ordinary_slots = 8, reserved_slots = 2;
    static constexpr unsigned slot_count = ordinary_slots + reserved_slots;
    static constexpr uint8_t no_slot = 0xff;
    static constexpr size_t payload_bytes = 136;  // 10 slots; the Move request with an arc is 136 B

    struct Lock {
        void (*take)(void *);
        void (*give)(void *);
        void *context;
    };

    struct Envelope {
        SmoothieCommand::RequestKey key;
        uint8_t expected_boot_id[SmoothieCommand::id_bytes];
        SmoothieCommand::LeaseRef lease;
        uint64_t hash;              // canonical payload hash (PayloadHash)
        uint16_t opcode;
        uint32_t valid_for_ms;      // 1..2000, from ingress
        bool control;               // Control service (lease operations)
        uint8_t control_operation;  // ACQUIRE/RENEW/RELEASE when control
        uint32_t lease_duration_ms; // requested, when control
        bool priority;              // hold/stop/cancel/fault: an owner's request may use the reserved slots
    };

    struct Receipt {
        SmoothieCommand::Ingress ingress;
        SmoothieCommand::Status status;
        uint8_t slot;               // reserved slot on Queued, else no_slot
    };

    // What an adapter did with one request.
    struct Applied {
        SmoothieCommand::Status status;
        uint64_t operation;         // started operation, 0 = none
    };
    // Applies the payload in a slot; runs in the command context only after
    // expiry and authority passed. Must not keep pointers into the slot.
    using Adapter = Applied (*)(void *context, uint16_t opcode, uint8_t slot, uint64_t now_ms);
    // Samples local conditions for a lease acquisition.
    using LocalProbe = ControlAuthority::Local (*)(void *context);

    CommandInbox(OperationTracker &tracker, ControlAuthority &authority, Lock lock = {nullptr, nullptr, nullptr});

    Receipt try_submit(const Envelope &envelope, uint64_t now_ms);
    void commit(uint8_t slot);
    // Gives a reserved slot back when the payload copy failed; the request
    // is recorded as rejected (Invalid) and can never run.
    void abandon(uint8_t slot, uint64_t now_ms);

    // Processes at most one committed request. Returns true if one ran.
    // reserved_only: only the reserved (owner renewal) slots, for the
    // cooperative points inside a running command (no nested ordinary work).
    bool pump(Adapter adapter, void *adapter_context, LocalProbe probe, void *probe_context, uint64_t now_ms,
              bool reserved_only = false);

    // One command-thread pass: every queued owner renewal, then (unless
    // renewals_only) at most one ordinary request. Returns requests run.
    unsigned pump_pass(Adapter adapter, void *adapter_context, LocalProbe probe, void *probe_context, uint64_t now_ms,
                       bool renewals_only);

    // Legacy (console, Player, button) mutation check and local takeover;
    // both under the inbox lock.
    SmoothieCommand::Status admit_legacy(uint64_t now_ms) const;
    void takeover();
    bool lease_held(uint64_t now_ms) const;

    SmoothieCommand::Status lookup(const SmoothieCommand::RequestKey &key, OperationTracker::Outcome &out,
                                   uint64_t now_ms) const;

    unsigned queued() const;
    // Typed request data of a slot: written by the ROS task between a Queued
    // try_submit and commit, read by the adapter while the slot executes.
    void *payload(uint8_t slot) { return slot < slot_count ? payload_[slot] : nullptr; }
    uint32_t physical_applications() const { return applications_; }

private:
    enum class SlotState : uint8_t { Free, Reserved, Queued, Executing };
    struct Slot {
        SlotState state;
        OperationTracker::Handle handle;
        Envelope envelope;
        uint64_t expiry_ms;
        uint32_t order;             // FIFO among queued slots
    };

    void take() const { if (lock_.take) lock_.take(lock_.context); }
    void give() const { if (lock_.give) lock_.give(lock_.context); }
    int free_slot(bool reserved) const;
    bool renewal_by_owner(const Envelope &envelope, int session, uint64_t now_ms) const;

    OperationTracker &tracker_;
    ControlAuthority &authority_;
    Lock lock_;
    Slot slots_[slot_count]{};
    alignas(8) unsigned char payload_[slot_count][payload_bytes]{};
    uint32_t next_order_{0};
    uint32_t applications_{0};
};
