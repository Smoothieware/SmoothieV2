#include "OperationTracker.h"

using SmoothieCommand::Admission;
using SmoothieCommand::Status;

OperationTracker::OperationTracker(const Limits &limits)
    : sessions_{}, ordinary_{}, renewal_{},
      ordinary_bucket_{limits.ordinary_per_second, limits.ordinary_burst, limits.ordinary_burst * 1000ULL, 0},
      renewal_bucket_{limits.renewal_per_second, limits.renewal_burst, limits.renewal_burst * 1000ULL, 0}
{
}

int OperationTracker::find_session(const uint8_t *session) const
{
    for (unsigned i = 0; i < sessions_used_; ++i)
        if (SmoothieCommand::same_id(sessions_[i].id, session)) return static_cast<int>(i);
    return -1;
}

bool OperationTracker::find(uint8_t session, uint64_t sequence, uint64_t now_ms, Handle &handle) const
{
    for (unsigned i = 0; i < ordinary_count; ++i) {
        const Outcome &r = ordinary_[i];
        if (r.sequence == sequence && r.session == session && !evictable(r, now_ms)) {
            handle = {Lane::Ordinary, static_cast<uint16_t>(i)};
            return true;
        }
    }
    const unsigned first = session * renewal_per_session;
    for (unsigned i = first; i < first + renewal_per_session; ++i) {
        const Renewal &r = renewal_[i];
        if (r.sequence == sequence && !evictable(r, now_ms)) {
            handle = {Lane::Renewal, static_cast<uint16_t>(i)};
            return true;
        }
    }
    return false;
}

int OperationTracker::free_record(Lane lane, uint8_t session, uint64_t now_ms) const
{
    if (lane == Lane::Renewal) {
        // Two records per session: a free one, else the older completed one
        // (its sequence is below the high-water). Pending ones are kept.
        int best = -1;
        for (unsigned k = 0; k < renewal_per_session; ++k) {
            const unsigned i = session * renewal_per_session + k;
            const Renewal &r = renewal_[i];
            if (evictable(r, now_ms)) return static_cast<int>(i);
            if (r.retention_deadline_ms != 0 && (best < 0 || r.sequence < renewal_[best].sequence))
                best = static_cast<int>(i);
        }
        return best;
    }
    for (unsigned i = 0; i < ordinary_count; ++i)
        if (evictable(ordinary_[i], now_ms)) return static_cast<int>(i);
    return -1;
}

bool OperationTracker::take_token(Bucket &bucket, uint64_t now_ms)
{
    if (now_ms > bucket.last_ms) {
        const uint64_t limit = bucket.burst * 1000ULL;
        const uint64_t refill = (now_ms - bucket.last_ms) * bucket.per_second;
        bucket.milli_tokens = bucket.milli_tokens + refill > limit ? limit : bucket.milli_tokens + refill;
        bucket.last_ms = now_ms;
    }
    if (bucket.milli_tokens < 1000) return false;
    bucket.milli_tokens -= 1000;
    return true;
}

OperationTracker::Ingress OperationTracker::ingress(const SmoothieCommand::RequestKey &key, uint64_t hash,
                                                    uint16_t opcode, Lane lane, bool may_register,
                                                    bool queue_space, uint64_t now_ms)
{
    Ingress result{Ingress::Kind::Invalid, 0, lane, 0};
    if (key.sequence == 0 || SmoothieCommand::zero_id(key.session)) return result;
    int session = find_session(key.session);
    if (session < 0) {
        if (!may_register) {
            result.kind = Ingress::Kind::UnknownSession;
            return result;
        }
        if (sessions_used_ == session_count) {
            result.kind = Ingress::Kind::Capacity;
            return result;
        }
        session = static_cast<int>(sessions_used_++);
        std::memcpy(sessions_[session].id, key.session, SmoothieCommand::id_bytes);
        sessions_[session].high_water = 0;
    }
    result.session = static_cast<uint8_t>(session);
    Session &s = sessions_[session];
    // Every retained record is at or below high_water. Only retries and
    // out-of-order requests need a history search under the inbox lock.
    if (key.sequence <= s.high_water) {
        Handle found;
        if (!find(result.session, key.sequence, now_ms, found)) {
            result.kind = Ingress::Kind::HistoryExpired;
            return result;
        }
        result.lane = found.lane;
        result.record = found.record;
        result.kind = outcome(found).hash == hash ? Ingress::Kind::Duplicate : Ingress::Kind::Conflict;
        return result;
    }
    // Tombstone first: whatever happens next, this sequence never runs later.
    s.high_water = key.sequence;
    result.kind = Ingress::Kind::Capacity;
    if (!queue_space) return result;
    const int record = free_record(lane, result.session, now_ms);
    if (record < 0) return result;
    if (!take_token(lane == Lane::Ordinary ? ordinary_bucket_ : renewal_bucket_, now_ms)) return result;
    if (lane == Lane::Ordinary) {
        ordinary_[record] = Outcome{key.sequence, hash, 0, 0, 0, 0, 0, opcode, Status::Pending, result.session,
                                    Admission::Pending};
    } else {
        renewal_[record] = Renewal{key.sequence, hash, 0, 0, 0, 0, Status::Pending, result.session, Admission::Pending};
        renewal_opcode_ = opcode;  // one Control RENEW opcode for the whole lane
    }
    result.kind = Ingress::Kind::New;
    result.record = static_cast<uint16_t>(record);
    return result;
}

void OperationTracker::complete(Handle handle, Admission admission, Status status, uint64_t operation, uint64_t now_ms)
{
    const uint64_t deadline = now_ms + retention_ms == 0 ? 1 : now_ms + retention_ms;
    if (handle.lane == Lane::Ordinary) {
        Outcome &r = ordinary_[handle.record];
        r.admission = admission;
        r.status = status;
        r.operation = operation;
        r.retention_deadline_ms = deadline;
    } else {
        Renewal &r = renewal_[handle.record];
        r.admission = admission;
        r.status = status;
        r.retention_deadline_ms = deadline;
    }
}

void OperationTracker::set_lease(Handle handle, uint64_t lease_id, uint32_t epoch, uint64_t expiry_ms)
{
    if (handle.lane == Lane::Ordinary) {
        Outcome &r = ordinary_[handle.record];
        r.lease_id = lease_id;
        r.lease_epoch = epoch;
        r.lease_expiry_ms = expiry_ms;
    } else {
        Renewal &r = renewal_[handle.record];
        r.lease_id = lease_id;
        r.lease_epoch = epoch;
        r.lease_expiry_ms = expiry_ms;
    }
}

OperationTracker::Outcome OperationTracker::outcome(Handle handle) const
{
    if (handle.lane == Lane::Ordinary) return ordinary_[handle.record];
    const Renewal &r = renewal_[handle.record];
    return Outcome{r.sequence, r.hash, 0, r.lease_id, r.lease_expiry_ms, r.retention_deadline_ms, r.lease_epoch,
                   renewal_opcode_, r.status, r.session, r.admission};
}

Status OperationTracker::lookup(const SmoothieCommand::RequestKey &key, Outcome &out, uint64_t now_ms) const
{
    const int session = find_session(key.session);
    if (session < 0 || key.sequence == 0 || key.sequence > sessions_[session].high_water) return Status::Invalid;
    Handle handle;
    if (find(static_cast<uint8_t>(session), key.sequence, now_ms, handle)) {
        out = outcome(handle);
        return Status::Ok;
    }
    return Status::HistoryExpired;
}

unsigned OperationTracker::live_records(Lane lane) const
{
    unsigned live = 0;
    if (lane == Lane::Ordinary) {
        for (const Outcome &r : ordinary_) live += used(r);
    } else {
        for (const Renewal &r : renewal_) live += used(r);
    }
    return live;
}
