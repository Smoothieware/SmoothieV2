#pragma once

#include <atomic>
#include <cstdint>

#include "CommandContracts.h"

// Local safety supervisor (T06). Pure core: no FreeRTOS, ROS, heap or I/O.
//
// Contexts:
//  - publish_lease / clear_lease / revoked: authority side, under the inbox lock.
//  - request / arm / disarm: any task.
//  - tick: only the supervisor task, every tick_ms, independent of the command
//    thread and the ROS task. It never waits for a ROS acknowledgement.
//  - take_reconcile / clear: command context.
// Shared state is 32-bit atomics only (no 64-bit atomics on Cortex-M7).
class SafetySupervisor {
public:
    static constexpr uint32_t tick_ms = 10;

    enum class Reason : uint8_t { None = 0, LeaseExpired = 1, Takeover = 2, FaultHalt = 3, Released = 4 };

    // Immediate local safety sink: inhibit steps and apply safe outputs. Must be
    // bounded: no heap, sockets, formatted logs or unbounded lock waits.
    using Sink = void (*)(void *context, Reason reason);

    struct Fault {
        uint32_t id;     // 0 when no fault was ever latched
        Reason reason;
        bool latched;
    };

    SafetySupervisor(Sink sink, void *context);

    // Authority side. A lease is identified by the low 32 bits of its id.
    void publish_lease(uint32_t lease, uint64_t expiry_ms);
    void clear_lease();
    // True when the supervisor already ended this lease; the authority must
    // then treat it as gone, even if a renewal raced the expiry.
    bool revoked(uint32_t lease) const;

    // ROS-owned motion, heat or outputs are active: losing the lease must halt.
    void arm();
    void disarm();
    bool armed() const;

    // Takeover (local `ros takeover`) or a priority FAULT_HALT request. The
    // caller has already revoked admission; the sink runs on the next tick.
    void request(Reason reason);

    // Supervisor task. Returns the reason the sink was applied for, or None.
    Reason tick(uint64_t now_ms);

    // Command context: true once after each applied halt, to run the deferred
    // reconciliation (full halt broadcast, position resync, reports).
    bool take_reconcile();

    Fault fault() const;
    // Clears only the supervisor's own latch. Never re-energizes anything; a
    // local halt that is still present makes it LocalResetRequired.
    SmoothieCommand::Status clear(uint32_t fault_id, bool cause_present);

private:
    static constexpr uint32_t pending_takeover = 1u << 0, pending_fault_halt = 1u << 1;

    Sink sink_;
    void *context_;
    std::atomic<uint32_t> lease_{0};
    std::atomic<uint32_t> deadline_{0};
    std::atomic<uint32_t> revoked_{0};
    std::atomic<uint32_t> pending_{0};
    std::atomic<uint32_t> armed_{0};
    std::atomic<uint32_t> reconcile_{0};
    std::atomic<uint32_t> fault_id_{0};
    std::atomic<uint32_t> fault_reason_{0};
    std::atomic<uint32_t> fault_latched_{0};
};
