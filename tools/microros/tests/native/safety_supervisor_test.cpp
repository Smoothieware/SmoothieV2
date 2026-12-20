// T06 safety core: supervisor latch, sink policy, authority interaction,
// fault clearing and operation states. Usage: safety-supervisor <case>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include "ControlAuthority.h"
#include "OperationState.h"
#include "SafetySupervisor.h"

using SmoothieCommand::Status;
using Reason = SafetySupervisor::Reason;

namespace {
int failures = 0;
#define CHECK(x)                                                        \
    do {                                                                \
        if (!(x)) {                                                     \
            std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

struct SinkLog {
    std::atomic<int> calls{0};
    std::atomic<int> reason{0};
    std::atomic<uint64_t> at_ms{0};
};

uint64_t steady_ms()
{
    using namespace std::chrono;
    return static_cast<uint64_t>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

void record(void *context, Reason reason)
{
    auto *log = static_cast<SinkLog *>(context);
    log->at_ms = steady_ms();
    log->reason = static_cast<int>(reason);
    ++log->calls;
}

const uint8_t boot[SmoothieCommand::id_bytes] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};

ControlAuthority::Local ready()
{
    ControlAuthority::Local l{};
    l.allow_control = true;
    l.registry_ok = true;
    return l;
}

SmoothieCommand::LeaseRef ref_of(const ControlAuthority &a)
{
    return a.reference();
}

// The command thread is blocked (sleeping, then CPU-bound) while the
// supervisor runs on its own thread; the armed lease must still end within
// the declared bound.
void expires_while_blocked(bool spin)
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    std::atomic<bool> stop{false};
    std::thread supervisor([&] {
        while (!stop) {
            sup.tick(steady_ms());
            std::this_thread::sleep_for(std::chrono::milliseconds(SafetySupervisor::tick_ms));
        }
    });
    const uint64_t start = steady_ms();
    CHECK(a.acquire(0, 250, ready(), start) == Status::Ok);
    const uint64_t expiry = a.lease().expiry_ms;
    sup.arm();
    // Blocked command thread: no renewals, no pumps.
    if (spin) {
        while (steady_ms() < start + 450) {
        }
    } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(450));
    }
    stop = true;
    supervisor.join();
    CHECK(log.calls == 1);
    CHECK(log.reason == static_cast<int>(Reason::LeaseExpired));
    const uint64_t delay = log.at_ms >= expiry ? log.at_ms - expiry : 0;
    std::printf("initiation delay after expiry: %llu ms (%s)\n", static_cast<unsigned long long>(delay),
                spin ? "cpu-bound" : "sleeping");
    CHECK(log.at_ms >= expiry);
    CHECK(delay <= SafetySupervisor::tick_ms + 40);  // one tick plus host scheduling slack
    CHECK(a.admit(0, ref_of(a), steady_ms()) != Status::Ok);
    CHECK(sup.take_reconcile());
    CHECK(!sup.take_reconcile());
}

void lease_expires_while_command_thread_blocked()
{
    expires_while_blocked(false);
    expires_while_blocked(true);
}

void halt_during_partial_move()
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    CHECK(a.acquire(0, 1000, ready(), 0) == Status::Ok);
    const SmoothieCommand::LeaseRef lease = ref_of(a);
    sup.arm();  // a move is part-way through its blocks
    // Priority fault halt: the requester revokes admission, the sink runs on the next tick.
    a.revoke();
    sup.request(Reason::FaultHalt);
    CHECK(a.admit(0, lease, 10) != Status::Ok);
    CHECK(sup.tick(10) == Reason::FaultHalt);
    CHECK(log.calls == 1);
    CHECK(!sup.armed());
    CHECK(sup.fault().latched);
    CHECK(sup.take_reconcile());
    CHECK(sup.tick(20) == Reason::None);  // applied once
    CHECK(log.calls == 1);
    // A fault halt with nothing armed still applies the sink.
    sup.request(Reason::FaultHalt);
    CHECK(sup.tick(30) == Reason::FaultHalt);
    CHECK(log.calls == 2);
}

void fault_overrides_renew_race()
{
    // Deterministic interleaving: the supervisor sees the deadline pass and
    // latches; a renewal computed just before the deadline then lands.
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    CHECK(a.acquire(0, 250, ready(), 0) == Status::Ok);
    const SmoothieCommand::LeaseRef lease = ref_of(a);
    sup.arm();
    CHECK(sup.tick(250) == Reason::LeaseExpired);
    CHECK(a.renew(0, lease, 250, 249) != Status::Ok);
    CHECK(a.admit(0, lease, 249) != Status::Ok);
    CHECK(!a.held(249));

    // Threaded: renewals race the supervisor around each deadline. Whenever the
    // sink fired for a lease, that lease never admits work afterwards.
    for (int round = 0; round < 200; ++round) {
        SinkLog l2;
        SafetySupervisor s2(record, &l2);
        ControlAuthority a2(boot, 2000);
        a2.set_supervisor(&s2);
        CHECK(a2.acquire(0, 250, ready(), 1000) == Status::Ok);
        const SmoothieCommand::LeaseRef r2 = ref_of(a2);
        s2.arm();
        std::atomic<bool> go{false};
        std::thread t([&] {
            while (!go) {
            }
            s2.tick(1250);
        });
        go = true;
        const Status renewed = a2.renew(0, r2, 250, 1249);
        t.join();
        if (l2.calls) {
            CHECK(a2.admit(0, r2, 1249) != Status::Ok);
            CHECK(!a2.held(1249));
        } else {
            CHECK(renewed == Status::Ok);
        }
    }
}

void observer_disconnect_preserves_local_job()
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    ControlAuthority::Local busy = ready();
    busy.local_job = true;
    CHECK(a.acquire(0, 1000, busy, 0) == Status::Busy);  // an observer cannot take a running job
    for (uint64_t t = 0; t < 5000; t += SafetySupervisor::tick_ms) CHECK(sup.tick(t) == Reason::None);
    CHECK(log.calls == 0);  // the observer's Agent loss leaves the local job and its heaters alone
    CHECK(a.admit_legacy(5000) == Status::Ok);
}

void owned_heater_off_on_loss()
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    // Nothing armed: the lease simply ends, no halt.
    CHECK(a.acquire(0, 250, ready(), 0) == Status::Ok);
    CHECK(sup.tick(260) == Reason::None);
    CHECK(log.calls == 0);
    CHECK(!a.held(260));
    // A ROS-owned heater target is armed: lease loss applies the sink.
    CHECK(a.acquire(0, 250, ready(), 300) == Status::Ok);
    sup.arm();
    CHECK(sup.tick(540) == Reason::None);
    CHECK(sup.tick(550) == Reason::LeaseExpired);
    CHECK(log.calls == 1);
    CHECK(sup.fault().latched && sup.fault().reason == Reason::LeaseExpired);
}

void armed_without_live_lease_halts()
{
    // The lease ends while nothing is armed (revoked, no halt); work armed
    // afterwards must still halt on the next tick, not run on a dead lease.
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    CHECK(a.acquire(0, 250, ready(), 0) == Status::Ok);
    CHECK(sup.tick(260) == Reason::None);
    sup.arm();
    CHECK(sup.tick(270) == Reason::LeaseExpired);
    CHECK(log.calls == 1);
    // A client releasing control while its work is armed also halts.
    SinkLog log2;
    SafetySupervisor sup2(record, &log2);
    ControlAuthority b(boot, 2000);
    b.set_supervisor(&sup2);
    CHECK(b.acquire(0, 1000, ready(), 0) == Status::Ok);
    sup2.arm();
    CHECK(sup2.tick(10) == Reason::None);
    b.revoke();
    CHECK(sup2.tick(20) == Reason::Released);
    CHECK(log2.calls == 1 && log2.reason == static_cast<int>(Reason::Released));
    // Unarmed with no lease: nothing happens.
    CHECK(sup2.tick(30) == Reason::None);
    CHECK(log2.calls == 1);
}

void cooling_fan_safe_on()
{
    // The sink is called with the reason only; it never receives a request to
    // energize, and clearing a fault never calls it again.
    SinkLog log;
    SafetySupervisor sup(record, &log);
    sup.arm();
    sup.request(Reason::Takeover);
    CHECK(sup.tick(0) == Reason::Takeover);
    CHECK(log.calls == 1);
    CHECK(sup.clear(sup.fault().id, false) == Status::Ok);
    CHECK(log.calls == 1);
    CHECK(sup.tick(10) == Reason::None);
    CHECK(!sup.armed());
}

void reconnect_no_auto_rearm()
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    ControlAuthority a(boot, 2000);
    a.set_supervisor(&sup);
    CHECK(a.acquire(0, 250, ready(), 0) == Status::Ok);
    const SmoothieCommand::LeaseRef old = ref_of(a);
    sup.arm();
    CHECK(sup.tick(250) == Reason::LeaseExpired);
    // Agent reconnects and the client retries with the old lease.
    CHECK(a.renew(0, old, 250, 300) != Status::Ok);
    CHECK(a.admit(0, old, 300) != Status::Ok);
    // The supervisor fault stays latched: a new ACQUIRE is refused until cleared.
    CHECK(a.acquire(0, 250, ready(), 300) == Status::Faulted);
    CHECK(sup.clear(sup.fault().id, false) == Status::Ok);
    CHECK(!sup.armed());  // clearing never re-arms
    CHECK(a.acquire(0, 250, ready(), 310) == Status::Ok);
    CHECK(a.admit(0, old, 320) != Status::Ok);  // the old lease stays dead
    CHECK(a.admit(0, ref_of(a), 320) == Status::Ok);
    // A local takeover after reconnect revokes again.
    a.revoke();
    sup.request(Reason::Takeover);
    CHECK(sup.tick(330) == Reason::None);  // nothing was armed by the new lease
    CHECK(a.admit(0, ref_of(a), 330) != Status::Ok);
}

void clear_fault_cause_present_denied()
{
    SinkLog log;
    SafetySupervisor sup(record, &log);
    CHECK(sup.clear(0, false) == Status::Invalid);  // nothing latched
    sup.request(Reason::FaultHalt);
    CHECK(sup.tick(0) == Reason::FaultHalt);
    const uint32_t id = sup.fault().id;
    CHECK(sup.clear(id + 1, false) == Status::Invalid);
    CHECK(sup.clear(id, true) == Status::LocalResetRequired);  // local halt still present
    CHECK(sup.fault().latched);
    CHECK(sup.clear(id, false) == Status::Ok);
    CHECK(!sup.fault().latched);
    CHECK(sup.clear(id, false) == Status::Invalid);
    CHECK(log.calls == 1);
}

void operation_states()
{
    using namespace OperationState;
    State s = State::Accepted;
    CHECK(apply(s, Event::Start) && s == State::Running);
    CHECK(apply(s, Event::HoldRequested) && s == State::Holding);
    CHECK(!apply(s, Event::Resume));
    CHECK(apply(s, Event::HoldReached) && s == State::Held);
    CHECK(apply(s, Event::CancelRequested) && s == State::Cancelling);
    CHECK(apply(s, Event::CancelRequested) && s == State::Cancelling);
    CHECK(!apply(s, Event::Completed));
    CHECK(apply(s, Event::SafetyAbort) && s == State::Aborted);
    CHECK(!apply(s, Event::CancelDone) && s == State::Aborted);  // terminal is immutable
    State t = State::Running;
    CHECK(apply(t, Event::Completed) && t == State::Succeeded);
    CHECK(!apply(t, Event::SafetyAbort) && t == State::Succeeded);
    State u = State::Accepted;
    CHECK(apply(u, Event::CancelRequested) && apply(u, Event::CancelDone) && u == State::Cancelled);
}
}  // namespace

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    struct {
        const char *name;
        void (*run)();
    } cases[] = {
        {"lease_expires_while_command_thread_blocked", lease_expires_while_command_thread_blocked},
        {"halt_during_partial_move", halt_during_partial_move},
        {"fault_overrides_renew_race", fault_overrides_renew_race},
        {"observer_disconnect_preserves_local_job", observer_disconnect_preserves_local_job},
        {"owned_heater_off_on_loss", owned_heater_off_on_loss},
        {"cooling_fan_safe_on", cooling_fan_safe_on},
        {"armed_without_live_lease_halts", armed_without_live_lease_halts},
        {"reconnect_no_auto_rearm", reconnect_no_auto_rearm},
        {"clear_fault_cause_present_denied", clear_fault_cause_present_denied},
        {"operation_states", operation_states},
    };
    for (const auto &c : cases) {
        if (std::strcmp(c.name, argv[1]) == 0) {
            c.run();
            return failures ? 1 : 0;
        }
    }
    return 2;
}
