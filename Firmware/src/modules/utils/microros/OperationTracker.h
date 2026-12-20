#pragma once

#include "CommandContracts.h"

// Request deduplication and retained outcomes (architecture-and-lifecycle.md
// "Authority, arbitration and idempotency"). Not thread safe: CommandInbox
// calls it under its lock.
//
// - 16 client sessions, each with a sequence high-water mark kept for the
//   whole boot; never evicted. A seventeenth session is refused (Capacity).
// - Ordinary lane: 128 records, 2 new requests/s with burst 8.
// - Renewal lane: two compact records per session (its two latest renewals,
//   matching the inbox's two reserved renewal slots), 16 new requests/s with
//   burst 4. A newer renewal replaces the older completed record, which then
//   reports HistoryExpired; with both records pending it is Capacity.
// - A record is retained 60 s after its outcome; a pending record is never
//   evicted. A full history refuses new requests instead of evicting.
// - Ingress order: exact retained key first (same hash: duplicate, else
//   conflict), then sequence <= high-water (HistoryExpired), then the
//   high-water advances before any capacity check, so a refused sequence
//   can never run later.
// Admission rates; the defaults are the contract. Tests may raise them to
// reach history capacity quickly.
struct TrackerLimits {
    uint32_t ordinary_per_second = 2, ordinary_burst = 8;
    uint32_t renewal_per_second = 16, renewal_burst = 4;
};

class OperationTracker {
public:
    static constexpr unsigned session_count = 16;
    static constexpr unsigned ordinary_count = 128;
    static constexpr unsigned renewal_per_session = 2;
    static constexpr unsigned renewal_count = session_count * renewal_per_session;  // by session
    static constexpr uint64_t retention_ms = 60000;

    enum class Lane : uint8_t { Ordinary, Renewal };

    struct Bucket {
        uint32_t per_second, burst;
        uint64_t milli_tokens, last_ms;
    };

    // One outcome as reported by GetRequest.
    struct Outcome {
        uint64_t sequence;
        uint64_t hash;
        uint64_t operation;         // operation sequence, 0 = none
        uint64_t lease_id;
        uint64_t lease_expiry_ms;
        uint64_t retention_deadline_ms;  // 0 while pending
        uint32_t lease_epoch;
        uint16_t opcode;
        // Internal storage only. The wire fields keep their full widths.
        SmoothieCommand::Status status : 8;
        uint8_t session : 4;
        SmoothieCommand::Admission admission : 4;
    };
    static_assert(session_count <= 16, "session index must fit the outcome");
    static_assert(sizeof(Outcome) <= 56, "ordinary history exceeds its RAM budget");

    struct Ingress {
        enum class Kind : uint8_t { New, Duplicate, Conflict, HistoryExpired, Capacity, UnknownSession, Invalid };
        Kind kind;
        uint8_t session;
        Lane lane;
        uint16_t record;            // New and Duplicate
    };

    struct Handle {
        Lane lane;
        uint16_t record;
    };

    using Limits = TrackerLimits;

    explicit OperationTracker(const Limits &limits = Limits());

    // may_register: this request may create a session (Control ACQUIRE).
    // queue_space: the inbox has a slot for this lane (checked before any
    // token or record is used; the high-water still advances).
    Ingress ingress(const SmoothieCommand::RequestKey &key, uint64_t hash, uint16_t opcode, Lane lane,
                    bool may_register, bool queue_space, uint64_t now_ms);

    // Records the outcome of a New record and starts its retention window.
    void complete(Handle handle, SmoothieCommand::Admission admission, SmoothieCommand::Status status,
                  uint64_t operation, uint64_t now_ms);
    // Lease fields of a Control outcome.
    void set_lease(Handle handle, uint64_t lease_id, uint32_t epoch, uint64_t expiry_ms);

    Outcome outcome(Handle handle) const;

    // GetRequest: copies a retained outcome. Otherwise HistoryExpired if the
    // sequence is at or below the session's high-water mark, else Invalid
    // (never received; resubmit with the same key).
    // A record past its retention deadline counts as gone here and at ingress.
    SmoothieCommand::Status lookup(const SmoothieCommand::RequestKey &key, Outcome &out, uint64_t now_ms) const;

    // Session index of a known client session, or -1.
    int find_session(const uint8_t *session) const;
    unsigned sessions_used() const { return sessions_used_; }
    unsigned live_records(Lane lane) const;

private:
    struct Session {
        uint8_t id[SmoothieCommand::id_bytes];
        uint64_t high_water;
    };

    // Renewal records drop operation and opcode (always Control RENEW).
    struct Renewal {
        uint64_t sequence, hash, lease_id, lease_expiry_ms, retention_deadline_ms;
        uint32_t lease_epoch;
        SmoothieCommand::Status status;
        uint8_t session;
        SmoothieCommand::Admission admission;
    };

    template <typename Record> static bool used(const Record &r) { return r.sequence != 0; }
    template <typename Record> static bool evictable(const Record &r, uint64_t now_ms)
    {
        return r.sequence == 0 || (r.retention_deadline_ms != 0 && now_ms >= r.retention_deadline_ms);
    }
    bool find(uint8_t session, uint64_t sequence, uint64_t now_ms, Handle &handle) const;
    int free_record(Lane lane, uint8_t session, uint64_t now_ms) const;
    static bool take_token(Bucket &bucket, uint64_t now_ms);

    Session sessions_[session_count];
    unsigned sessions_used_{0};
    Outcome ordinary_[ordinary_count];
    Renewal renewal_[renewal_count];
    uint16_t renewal_opcode_{0};
    Bucket ordinary_bucket_;
    Bucket renewal_bucket_;
};
