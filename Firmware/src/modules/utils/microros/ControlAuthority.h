#pragma once

#include "CommandContracts.h"
#include "SafetySupervisor.h"

// The single machine-write lease (ros-contract.md "Authority"). Not thread
// safe: CommandInbox calls it under its lock. All times are monotonic ms.
class ControlAuthority {
public:
    static constexpr uint32_t min_lease_ms = 250, contract_max_lease_ms = 2000;

    // Local conditions sampled in the command context at acquisition.
    struct Local {
        bool allow_control;     // [micro-ros] mode = control
        bool local_job;         // a local job (Player, shell stream) owns the machine
        bool fault;             // halted or faulted
        bool registry_ok;       // resource registry built
        bool machine_active;    // motion or heaters armed by a local source
    };

    struct Lease {
        uint64_t id;
        uint32_t epoch;
        uint8_t session;         // OperationTracker session index
        uint64_t expiry_ms;
    };

    // boot_id: this boot's identity; max_lease_ms: local policy, at most 2000.
    ControlAuthority(const uint8_t *boot_id, uint32_t max_lease_ms);

    const uint8_t *boot_id() const { return boot_id_; }

    SmoothieCommand::Status acquire(uint8_t session, uint32_t duration_ms, const Local &local, uint64_t now_ms);
    SmoothieCommand::Status renew(uint8_t session, const SmoothieCommand::LeaseRef &lease, uint32_t duration_ms, uint64_t now_ms);
    SmoothieCommand::Status release(uint8_t session, const SmoothieCommand::LeaseRef &lease, uint64_t now_ms);

    // Authority for one mutation by this session with this lease.
    SmoothieCommand::Status admit(uint8_t session, const SmoothieCommand::LeaseRef &lease, uint64_t now_ms) const;

    // A mutation from a legacy source (console, HTTP, Player, button).
    // Busy while a ROS lease is held; the local takeover command is separate.
    SmoothieCommand::Status admit_legacy(uint64_t now_ms) const;

    // Ends the lease at expiry; returns true once, when it lapses.
    bool expire(uint64_t now_ms);
    // Local safety (halt, limit, thermal) ends any lease and bumps the epoch.
    void revoke();

    bool held(uint64_t now_ms) const { return live() && now_ms < lease_.expiry_ms; }
    // Optional: publishes the lease deadline to the local safety supervisor and
    // honors its one-way revocation (T06).
    void set_supervisor(SafetySupervisor *supervisor) { supervisor_ = supervisor; }
    const Lease &lease() const { return lease_; }
    // Current lease reference (zero id when none).
    SmoothieCommand::LeaseRef reference() const;

private:
    bool matches(uint8_t session, const SmoothieCommand::LeaseRef &lease) const;
    // Active and not ended by the supervisor.
    bool live() const { return active_ && !(supervisor_ && supervisor_->revoked(static_cast<uint32_t>(lease_.id))); }
    void end();
    void publish();

    uint8_t boot_id_[SmoothieCommand::id_bytes];
    uint32_t max_lease_ms_;
    Lease lease_{};
    bool active_{false};
    uint64_t next_lease_id_{1};
    uint32_t epoch_{1};
    SafetySupervisor *supervisor_{nullptr};
};
