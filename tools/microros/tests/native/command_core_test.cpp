// T05 command admission core: CommandInbox, OperationTracker, ControlAuthority.
#include "CommandInbox.h"

#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <new>

using namespace SmoothieCommand;

namespace {
uint8_t boot[id_bytes] = {0x11, 0x22, 0x33, 0x44, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
ControlAuthority::Local local{true, false, false, true, false};
unsigned applied = 0;

CommandInbox::Applied count_adapter(void *, uint16_t, uint8_t, uint64_t)
{
    ++applied;
    return {Status::Ok, 0};
}

ControlAuthority::Local probe(void *) { return local; }

struct Core {
    OperationTracker tracker;
    ControlAuthority authority;
    CommandInbox inbox;
    explicit Core(const OperationTracker::Limits &limits = OperationTracker::Limits(), uint32_t max_lease = 2000)
        : tracker(limits), authority(boot, max_lease), inbox(tracker, authority) {}
};

alignas(Core) unsigned char core_storage[sizeof(Core)];

Core &make(const OperationTracker::Limits &limits = OperationTracker::Limits())
{
    return *new (core_storage) Core(limits);
}

RequestKey key(uint8_t session, uint64_t sequence)
{
    RequestKey k{};
    k.session[0] = session;
    k.session[15] = 0xA5;
    k.sequence = sequence;
    return k;
}

CommandInbox::Envelope envelope(Core &core, uint8_t session, uint64_t sequence, uint64_t hash = 7)
{
    CommandInbox::Envelope e{};
    e.key = key(session, sequence);
    std::memcpy(e.expected_boot_id, boot, id_bytes);
    e.lease = core.authority.reference();
    e.hash = hash;
    e.opcode = opcode(3, 1);
    e.valid_for_ms = 500;
    return e;
}

CommandInbox::Envelope control(Core &core, uint8_t session, uint64_t sequence, uint8_t operation,
                               uint32_t duration = 1000)
{
    CommandInbox::Envelope e = envelope(core, session, sequence, 1000 + sequence);
    e.control = true;
    e.control_operation = operation;
    e.lease_duration_ms = duration;
    e.opcode = opcode(5, operation);  // Control is service 5 in the entity table
    if (operation == control_acquire) e.lease = LeaseRef{};
    return e;
}

// Submits, commits and pumps one request; returns the receipt.
CommandInbox::Receipt run(Core &core, const CommandInbox::Envelope &e, uint64_t now)
{
    CommandInbox::Receipt r = core.inbox.try_submit(e, now);
    if (r.ingress == Ingress::Queued) {
        core.inbox.commit(r.slot);
        core.inbox.pump(count_adapter, nullptr, probe, nullptr, now);
    }
    return r;
}

Status outcome(Core &core, uint8_t session, uint64_t sequence, OperationTracker::Outcome *out = nullptr,
               uint64_t now = 0)
{
    OperationTracker::Outcome o{};
    Status s = core.inbox.lookup(key(session, sequence), o, now);
    if (out) *out = o;
    return s == Status::Ok ? o.status : s;
}

int fail(int code, const char *what)
{
    std::fprintf(stderr, "check %d: %s\n", code, what);
    return code;
}

bool acquired(Core &core, uint8_t session, uint64_t sequence, uint64_t now, uint32_t duration = 1000)
{
    run(core, control(core, session, sequence, control_acquire, duration), now);
    return outcome(core, session, sequence) == Status::Ok && core.authority.held(now);
}
}  // namespace

static int queue_full_immediate_capacity()
{
    Core &core = make();
    uint64_t now = 1000;
    if (!acquired(core, 1, 1, now)) return fail(1, "acquire");
    for (uint64_t seq = 2; seq < 2 + CommandInbox::ordinary_slots; ++seq) {
        now += 500;  // one ordinary token per 500 ms
        CommandInbox::Envelope e = envelope(core, 1, seq);
        CommandInbox::Receipt r = core.inbox.try_submit(e, now);
        if (r.ingress != Ingress::Queued) return fail(2, "slot refused before full");
        core.inbox.commit(r.slot);
    }
    now += 500;
    CommandInbox::Receipt full = core.inbox.try_submit(envelope(core, 1, 20), now);
    if (full.ingress != Ingress::Rejected || full.status != Status::Capacity) return fail(3, "ninth not Capacity");
    if (core.inbox.queued() != CommandInbox::ordinary_slots) return fail(4, "queue count");
    // The refused sequence can never run later (high-water tombstone).
    CommandInbox::Receipt retry = core.inbox.try_submit(envelope(core, 1, 20), now + 5000);
    if (retry.ingress != Ingress::Rejected || retry.status != Status::HistoryExpired) return fail(5, "refused key ran later");
    return applied == 0 ? 0 : fail(6, "applied without pump");
}

static int expired_before_apply()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    CommandInbox::Envelope e = envelope(core, 1, 2);
    CommandInbox::Receipt r = core.inbox.try_submit(e, 100);
    core.inbox.commit(r.slot);
    core.inbox.pump(count_adapter, nullptr, probe, nullptr, 100 + e.valid_for_ms);
    OperationTracker::Outcome o{};
    if (outcome(core, 1, 2, &o) != Status::Expired || o.admission != Admission::Rejected) return fail(2, "not Expired");
    return applied == 0 ? 0 : fail(3, "expired request applied");
}

static int same_key_same_result_once()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    run(core, envelope(core, 1, 2), 10);
    CommandInbox::Receipt again = run(core, envelope(core, 1, 2), 20);
    if (again.ingress != Ingress::Duplicate || again.status != Status::Ok) return fail(2, "not duplicate");
    if (core.inbox.pump(count_adapter, nullptr, probe, nullptr, 30)) return fail(3, "duplicate queued");
    return applied == 1 ? 0 : fail(4, "applied twice");
}

static int same_key_other_payload_conflict()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    run(core, envelope(core, 1, 2, 7), 10);
    CommandInbox::Receipt other = run(core, envelope(core, 1, 2, 8), 20);
    if (other.ingress != Ingress::Rejected || other.status != Status::Conflict) return fail(2, "not Conflict");
    return applied == 1 ? 0 : fail(3, "conflicting payload applied");
}

static int retention_full_reject_no_evict()
{
    OperationTracker::Limits fast;
    fast.ordinary_per_second = 1000;
    fast.ordinary_burst = 1000;
    Core &core = make(fast);
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    uint64_t now = 0;
    for (uint64_t seq = 2; seq <= OperationTracker::ordinary_count; ++seq) {
        now += 10;
        CommandInbox::Receipt r = run(core, envelope(core, 1, seq), now);
        if (r.ingress != Ingress::Queued) return fail(2, "refused before history full");
    }
    CommandInbox::Receipt full = run(core, envelope(core, 1, 500), now + 10);
    if (full.status != Status::Capacity) return fail(3, "full history accepted");
    if (outcome(core, 1, 1) != Status::Ok || outcome(core, 1, 2) != Status::Ok) return fail(4, "promised record evicted");
    // Once the oldest record's window has passed it may be reused.
    CommandInbox::Receipt later = run(core, envelope(core, 1, 501), 5 + OperationTracker::retention_ms);
    if (later.ingress != Ingress::Queued) return fail(5, "expired record not reused");
    if (outcome(core, 1, 2, nullptr, 5 + OperationTracker::retention_ms) != Status::Ok)
        return fail(6, "evicted a record still in its window");
    return 0;
}

static int expired_record_retry_rejected_by_high_water()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0, 2000)) return fail(1, "acquire");
    run(core, envelope(core, 1, 5), 10);
    const uint64_t later = 10 + OperationTracker::retention_ms;
    if (outcome(core, 1, 5) != Status::Ok) return fail(2, "outcome missing in window");
    OperationTracker::Outcome o{};
    if (core.inbox.lookup(key(1, 5), o, later - 1) != Status::Ok) return fail(3, "lookup at end of window");
    if (core.inbox.lookup(key(1, 5), o, later) != Status::HistoryExpired) return fail(4, "lookup after window");
    // After the window the outcome is gone, and the key still cannot run.
    CommandInbox::Receipt retry = core.inbox.try_submit(envelope(core, 1, 5), later + 1);
    if (retry.ingress != Ingress::Rejected || retry.status != Status::HistoryExpired) return fail(5, "retry after expiry");
    return applied == 1 ? 0 : fail(6, "expired key applied twice");
}

static int out_of_order_old_sequence_denied()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    run(core, envelope(core, 1, 10), 10);
    CommandInbox::Receipt old = run(core, envelope(core, 1, 9), 20);
    if (old.ingress != Ingress::Rejected || old.status != Status::HistoryExpired) return fail(2, "older sequence admitted");
    if (outcome(core, 1, 9) != Status::HistoryExpired) return fail(3, "lookup of skipped sequence");
    return applied == 1 ? 0 : fail(4, "older sequence applied");
}

static int session_pool_full_no_tombstone_eviction()
{
    Core &core = make();
    uint64_t now = 0;
    if (!acquired(core, 1, 1, now)) return fail(1, "acquire");
    run(core, envelope(core, 1, 2), 10);
    // Other sessions register by asking for the lease (refused: Busy while a
    // local job runs).
    local.local_job = true;
    for (uint8_t s = 2; s <= OperationTracker::session_count; ++s) {
        now += 600;
        run(core, control(core, s, 1, control_acquire), now);
        if (outcome(core, s, 1) != Status::Busy) return fail(2, "second owner");
    }
    if (core.tracker.sessions_used() != OperationTracker::session_count) return fail(3, "sessions");
    now += 600;
    CommandInbox::Receipt extra = run(core, control(core, 17, 1, control_acquire), now);
    if (extra.status != Status::Capacity) return fail(4, "seventeenth session admitted");
    // Session 1's mark survives: its old key stays refused after expiry.
    now += OperationTracker::retention_ms + 1;
    CommandInbox::Receipt old = core.inbox.try_submit(envelope(core, 1, 2), now);
    if (old.status != Status::HistoryExpired) return fail(5, "tombstone evicted");
    // An unknown session cannot send mutations at all.
    CommandInbox::Receipt stranger = core.inbox.try_submit(envelope(core, 40, 1), now);
    if (stranger.ingress != Ingress::Rejected || stranger.status == Status::Ok) return fail(6, "unknown session admitted");
    return 0;
}

static int old_boot_never_replay()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    CommandInbox::Envelope e = envelope(core, 1, 2);
    e.expected_boot_id[0] ^= 0xff;
    CommandInbox::Receipt r = run(core, e, 10);
    if (r.ingress != Ingress::Rejected || r.status != Status::BootChanged) return fail(2, "old boot admitted");
    CommandInbox::Envelope zero = envelope(core, 1, 3);
    std::memset(zero.expected_boot_id, 0, id_bytes);
    if (run(core, zero, 20).status != Status::BootChanged) return fail(3, "zero boot admitted");
    // A lease from another boot is not this boot's lease.
    CommandInbox::Envelope lease = envelope(core, 1, 4);
    lease.lease.boot_id[0] ^= 0xff;
    run(core, lease, 30);
    if (outcome(core, 1, 4) != Status::NotOwner) return fail(4, "old-boot lease accepted");
    return applied == 0 ? 0 : fail(5, "old boot applied");
}

static int local_job_blocks_acquire()
{
    Core &core = make();
    local.local_job = true;
    run(core, control(core, 1, 1, control_acquire), 0);
    if (outcome(core, 1, 1) != Status::Busy || core.authority.held(0)) return fail(1, "acquired over a local job");
    local.local_job = false;
    local.allow_control = false;
    run(core, control(core, 1, 2, control_acquire), 600);
    if (outcome(core, 1, 2) != Status::Disabled) return fail(2, "acquired in read-only mode");
    local.allow_control = true;
    local.fault = true;
    run(core, control(core, 1, 3, control_acquire), 1200);
    if (outcome(core, 1, 3) != Status::Faulted) return fail(3, "acquired while faulted");
    local.fault = false;
    if (!acquired(core, 1, 4, 1800)) return fail(4, "acquire after local job ended");
    return 0;
}

static int legacy_mutation_busy_under_ros()
{
    Core &core = make();
    if (core.authority.admit_legacy(0) != Status::Ok) return fail(1, "legacy refused without lease");
    if (!acquired(core, 1, 1, 0, 1000)) return fail(2, "acquire");
    if (core.authority.admit_legacy(500) != Status::Busy) return fail(3, "legacy mutation under ROS lease");
    run(core, control(core, 1, 2, control_release), 600);
    if (outcome(core, 1, 2) != Status::Ok || core.authority.admit_legacy(700) != Status::Ok) return fail(4, "release");
    if (!acquired(core, 1, 3, 1200, 250)) return fail(5, "reacquire");
    if (core.authority.admit_legacy(1200 + 250) != Status::Ok) return fail(6, "lapsed lease still blocks");
    return 0;
}

static int response_loss_get_request()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    CommandInbox::Envelope e = envelope(core, 1, 2);
    run(core, e, 10);  // the Receipt is lost; the client asks GetRequest
    OperationTracker::Outcome o{};
    if (outcome(core, 1, 2, &o) != Status::Ok || o.admission != Admission::Accepted || o.opcode != e.opcode)
        return fail(2, "GetRequest outcome");
    if (outcome(core, 1, 3) != Status::Invalid) return fail(3, "never-received key");
    CommandInbox::Receipt again = run(core, e, 20);
    if (again.ingress != Ingress::Duplicate) return fail(4, "resubmission");
    OperationTracker::Outcome lease{};
    outcome(core, 1, 1, &lease);
    if (lease.lease_id != core.authority.lease().id || lease.lease_expiry_ms != core.authority.lease().expiry_ms)
        return fail(5, "acquire outcome lacks the lease");
    return applied == 1 ? 0 : fail(6, "applied twice");
}

// Owner renewal keeps a minimum-duration lease alive for 70 s while the
// ordinary queue is full and a stranger floods renewals with a stale lease.
static int renewal_reserved_under_ordinary_exhaustion()
{
    for (uint32_t duration : {250u, 1000u}) {
        Core &core = make();
        applied = 0;
        uint64_t now = 0;
        if (!acquired(core, 1, 1, now, duration)) return fail(1, "acquire");
        run(core, control(core, 2, 1, control_acquire), now);  // registers session 2 (Busy)
        uint64_t seq = 2, next_fill = now;
        const uint64_t period = (duration + 3) / 4 + 1;
        uint64_t stranger = 2, last_renew = 0, previous_renew = 0, older_renew = 0;
        for (const uint64_t end = now + 70000; now < end; now += period) {
            // The ordinary queue fills during the first seconds (rate 2/s).
            if (core.inbox.queued() < CommandInbox::ordinary_slots && now >= next_fill) {
                // The stranger competes for the same ordinary tokens, so a
                // fill may be refused for rate; the queue still fills.
                CommandInbox::Receipt r = core.inbox.try_submit(envelope(core, 1, seq++), now);
                if (r.ingress == Ingress::Queued) core.inbox.commit(r.slot);
                next_fill = now + 500;
            }
            CommandInbox::Envelope bad = control(core, 2, stranger++, control_renew, duration);
            bad.lease = core.authority.reference();
            bad.lease.epoch += 1;
            // A stale-lease renewal is ordinary work: never a reserved slot.
            CommandInbox::Receipt refused = core.inbox.try_submit(bad, now);
            if (refused.ingress == Ingress::Queued) {
                if (refused.slot >= CommandInbox::ordinary_slots) return fail(3, "stranger took a reserved slot");
                core.inbox.commit(refused.slot);
            }
            older_renew = previous_renew;
            previous_renew = last_renew;
            last_renew = seq;
            CommandInbox::Envelope renew = control(core, 1, seq++, control_renew, duration);
            renew.lease = core.authority.reference();
            CommandInbox::Receipt r = core.inbox.try_submit(renew, now);
            if (r.ingress != Ingress::Queued) return fail(4, "owner renewal refused");
            core.inbox.commit(r.slot);
            core.inbox.pump(count_adapter, nullptr, probe, nullptr, now);
            OperationTracker::Outcome o{};
            if (outcome(core, 1, seq - 1, &o) != Status::Ok || o.opcode != renew.opcode) return fail(5, "renewal outcome");
            if (!core.authority.held(now + period)) return fail(6, "lease would lapse");
        }
        if (applied != 0 || core.inbox.queued() != CommandInbox::ordinary_slots) return fail(7, "ordinary work ran or dropped");
        // Only a session's two latest renewals are retained: an older one is
        // below the session high-water and reports HISTORY_EXPIRED.
        if (outcome(core, 1, last_renew) != Status::Ok || outcome(core, 1, previous_renew) != Status::Ok)
            return fail(8, "latest renewals not retained");
        if (outcome(core, 1, older_renew) != Status::HistoryExpired) return fail(9, "superseded renewal retained");
    }
    return 0;
}

// An owner's hold/stop/cancel (priority) must not wait behind running
// ordinary work: it takes a reserved slot and runs in the renewals pass, and
// keeps its opcode in the ordinary history. A non-owner's never does.
static int priority_owner_request_reserved()
{
    Core &core = make();
    applied = 0;
    uint64_t now = 0;
    if (!acquired(core, 1, 1, now)) return fail(1, "acquire");
    run(core, control(core, 2, 1, control_acquire), now);  // registers session 2 (Busy)
    uint64_t seq = 2;
    for (int guard = 0; core.inbox.queued() < CommandInbox::ordinary_slots && guard < 100; ++guard, now += 500) {
        CommandInbox::Receipt r = core.inbox.try_submit(envelope(core, 1, seq++), now);
        if (r.ingress == Ingress::Queued) core.inbox.commit(r.slot);
        CommandInbox::Envelope renew = control(core, 1, seq++, control_renew);
        renew.lease = core.authority.reference();
        run(core, renew, now);
    }
    if (core.inbox.queued() != CommandInbox::ordinary_slots) return fail(2, "fill");
    CommandInbox::Envelope stranger = envelope(core, 2, 2, 99);
    stranger.priority = true;
    CommandInbox::Receipt s = core.inbox.try_submit(stranger, now);
    if (s.ingress == Ingress::Queued && s.slot >= CommandInbox::ordinary_slots) return fail(3, "stranger reserved");
    CommandInbox::Envelope stop = envelope(core, 1, seq, 77);
    stop.priority = true;
    stop.opcode = opcode(11, 3);
    CommandInbox::Receipt r = core.inbox.try_submit(stop, now);
    if (r.ingress != Ingress::Queued || r.slot < CommandInbox::ordinary_slots) return fail(4, "owner priority not reserved");
    core.inbox.commit(r.slot);
    core.inbox.pump_pass(count_adapter, nullptr, probe, nullptr, now, true);
    if (applied != 1) return fail(5, "priority did not run in the renewals pass");
    OperationTracker::Outcome o{};
    if (outcome(core, 1, seq, &o) != Status::Ok || o.opcode != stop.opcode) return fail(6, "priority outcome/opcode");
    return 0;
}

// The command thread pumps at most every 100 ms when idle (in_command_ctx
// timeout); a 250 ms lease renewed every 64 ms must survive on that cadence.
static int renewal_survives_100ms_pump_cadence()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0, 250)) return fail(1, "acquire");
    uint64_t seq = 2, next_renew = 0, next_pump = 100;
    const uint64_t period = (250 + 3) / 4 + 1;
    for (uint64_t now = 0; now < 70000; ++now) {
        if (now == next_renew) {
            CommandInbox::Envelope renew = control(core, 1, seq++, control_renew, 250);
            renew.lease = core.authority.reference();
            CommandInbox::Receipt r = core.inbox.try_submit(renew, now);
            if (r.ingress != Ingress::Queued) return fail(2, "owner renewal refused");
            core.inbox.commit(r.slot);
            next_renew += period;
        }
        if (now == next_pump) {
            core.inbox.pump_pass(count_adapter, nullptr, probe, nullptr, now, false);
            next_pump += 100;
        }
        if (!core.authority.held(now)) return fail(3, "lease lapsed between pumps");
    }
    return 0;
}

// The slot keeps its own copy of the envelope: the caller's buffer is reused
// for the next request before the command thread runs.
static uint16_t seen_opcode;
static CommandInbox::Applied record_opcode(void *, uint16_t op, uint8_t, uint64_t)
{
    seen_opcode = op;
    return {Status::Ok, 0};
}

static int queue_copies_payload()
{
    Core &core = make();
    if (!acquired(core, 1, 1, 0)) return fail(1, "acquire");
    CommandInbox::Envelope e = envelope(core, 1, 2);
    e.opcode = 0x0305;
    CommandInbox::Receipt r = core.inbox.try_submit(e, 10);
    core.inbox.commit(r.slot);
    std::memset(&e, 0xEE, sizeof e);  // caller storage reused
    core.inbox.pump(record_opcode, nullptr, probe, nullptr, 20);
    if (seen_opcode != 0x0305 || outcome(core, 1, 2) != Status::Ok) return fail(2, "slot borrowed caller memory");
    return 0;
}

// RAM budget: one retained renewal per session, not a 60 s renewal ring.
static int session_history_isolation()
{
    using Lane = OperationTracker::Lane;
    using Kind = OperationTracker::Ingress::Kind;
    OperationTracker tracker({100, 100, 100, 100});
    for (unsigned i = 1; i <= OperationTracker::session_count; ++i) {
        for (unsigned seq = 1; seq <= 3; ++seq) {
            const auto lane = seq == 1 ? Lane::Ordinary : Lane::Renewal;
            const auto in = tracker.ingress(key(i, seq), i, 0xffff, lane, true, true, 0);
            if (in.kind != Kind::New) return fail(1, "register");
            tracker.complete({in.lane, in.record}, Admission::Rejected, Status::NotReady, 0, 1);
        }
    }
    for (unsigned i = 1; i <= OperationTracker::session_count; ++i) {
        for (unsigned seq = 1; seq <= 3; ++seq) {
            OperationTracker::Outcome out{};
            if (tracker.lookup(key(i, seq), out, 2) != Status::Ok || out.hash != i ||
                out.session != i - 1 || out.status != Status::NotReady || out.opcode != 0xffff ||
                out.admission != Admission::Rejected) return fail(2, "wrong retained result");
            // Owner may have changed, so the retry can arrive on the other lane.
            const auto lane = seq == 1 ? Lane::Renewal : Lane::Ordinary;
            if (tracker.ingress(key(i, seq), i, 0xffff, lane, false, false, 2).kind != Kind::Duplicate)
                return fail(3, "cross-lane retry");
        }
    }
    return 0;
}

static int tracker_fits_budget()
{
    return sizeof(OperationTracker) <= 9216 ? 0 : fail(1, "operation tracker over 9 KiB");
}

int main(int argc, char **argv)
{
    struct Case { const char *name; int (*run)(); };
    const Case cases[] = {
        {"queue_full_immediate_capacity", queue_full_immediate_capacity},
        {"expired_before_apply", expired_before_apply},
        {"same_key_same_result_once", same_key_same_result_once},
        {"same_key_other_payload_conflict", same_key_other_payload_conflict},
        {"retention_full_reject_no_evict", retention_full_reject_no_evict},
        {"expired_record_retry_rejected_by_high_water", expired_record_retry_rejected_by_high_water},
        {"out_of_order_old_sequence_denied", out_of_order_old_sequence_denied},
        {"session_pool_full_no_tombstone_eviction", session_pool_full_no_tombstone_eviction},
        {"old_boot_never_replay", old_boot_never_replay},
        {"local_job_blocks_acquire", local_job_blocks_acquire},
        {"legacy_mutation_busy_under_ros", legacy_mutation_busy_under_ros},
        {"response_loss_get_request", response_loss_get_request},
        {"renewal_reserved_under_ordinary_exhaustion", renewal_reserved_under_ordinary_exhaustion},
        {"queue_copies_payload", queue_copies_payload},
        {"renewal_survives_100ms_pump_cadence", renewal_survives_100ms_pump_cadence},
        {"priority_owner_request_reserved", priority_owner_request_reserved},
        {"session_history_isolation", session_history_isolation},
        {"tracker_fits_budget", tracker_fits_budget},
    };
    if (argc != 2) return 2;
    for (const Case &c : cases)
        if (std::strcmp(argv[1], c.name) == 0) return c.run();
    return 3;
}
