#include "RosSession.h"

#include <cstdio>
#include <cstring>

// Fake stack: counts every call so the cases can check order, unwinding and
// that nothing is created twice. Failure switches select the failing stage.
struct FakeStack {
    bool link{false}, agent{true}, session_ok{true};
    bool fail_context{false}, fail_entities{false}, fail_wait_set{false};
    bool fail_stop_entities{false};
    int agent_pings{0}, session_pings{0};
    int context_starts{0}, entity_starts{0}, wait_set_starts{0};
    int context_stops{0}, entity_stops{0}, wait_set_stops{0};
    int lost_entity_stops{0};
    int live{0}, max_live{0};  // started objects not yet stopped (arena stand-in)
    bool track{false};         // fixture mode: count objects instead of recording order
    char order[64]{};

    void note(char c)
    {
        if (track) {
            live += (c >= 'A' && c <= 'Z') ? 1 : -1;
            if (live > max_live) max_live = live;
            return;
        }
        order[std::strlen(order)] = c;
    }
    bool link_up() { return link; }
    bool ping_agent() { ++agent_pings; return agent; }
    bool ping_session() { ++session_pings; return session_ok; }
    // A failed start cleans up after itself, so only a success leaves an object.
    bool start_context() { ++context_starts; if (fail_context) return false; note('C'); return true; }
    bool start_entities() { ++entity_starts; if (fail_entities) return false; note('E'); return true; }
    bool start_wait_set() { ++wait_set_starts; if (fail_wait_set) return false; note('W'); return true; }
    bool stop_wait_set() { ++wait_set_stops; note('w'); return true; }
    bool stop_entities(bool session_lost)
    {
        ++entity_stops; note('e');
        if (session_lost) ++lost_entity_stops;
        return !fail_stop_entities;
    }
    bool stop_context() { ++context_stops; note('c'); return true; }
};

using Session = RosSession<FakeStack>;

static int fail(int code, const char *what)
{
    std::fprintf(stderr, "%s\n", what);
    return code;
}

// A stage failing mid-start unwinds exactly what was started, in reverse, and
// retries only after the backoff delay.
static int session_partial_init_unwind()
{
    FakeStack stack;
    stack.link = true;
    stack.fail_wait_set = true;
    Session session(stack, 51);
    session.step(1000);
    if (session.state() != Session::State::WaitingAgent) return fail(1, "not waiting after failure");
    if (std::strcmp(stack.order, "CEec") != 0) return fail(2, stack.order);
    if (stack.lost_entity_stops != 0) return fail(3, "start unwind used lost-session teardown");
    session.step(1249);
    if (stack.context_starts != 1) return fail(4, "retried before backoff");
    stack.fail_wait_set = false;
    session.step(1250);
    if (session.state() != Session::State::Active || stack.context_starts != 2) return fail(5, "no retry");
    FakeStack second;
    second.link = true;
    second.fail_context = true;
    Session other(second, 51);
    other.step(0);
    if (second.order[0] != '\0' || second.context_stops) return fail(6, second.order);
    return 0;
}

// Link up but no Agent: nothing is created, and pings back off.
static int session_link_up_without_servers()
{
    FakeStack stack;
    Session session(stack, 51);
    session.step(0);
    if (stack.agent_pings != 0) return fail(1, "pinged without link");
    if (session.state() != Session::State::WaitingLink) return fail(2, "not waiting for link");
    stack.link = true;
    stack.agent = false;
    session.step(10);
    session.step(11);
    session.step(259);
    if (stack.agent_pings != 1) return fail(3, "ping storm");
    session.step(260);
    if (stack.agent_pings != 2) return fail(4, "no retry after backoff");
    if (stack.context_starts != 0) return fail(5, "context created without Agent");
    if (session.state() != Session::State::WaitingAgent) return fail(6, "wrong state");
    return 0;
}

// Repeated steps with the link up never create a second session; a lost link
// tears down once (with the lost-session flag) and reconnects once.
static int session_repeated_up_no_duplicate()
{
    FakeStack stack;
    stack.link = true;
    Session session(stack, 51);
    for (uint64_t t = 0; t < 5000; t += 10) session.step(t);
    if (stack.context_starts != 1 || stack.entity_starts != 1 || stack.wait_set_starts != 1)
        return fail(1, "duplicate start");
    if (session.sessions() != 1) return fail(2, "session count");
    stack.link = false;
    session.step(5000);
    session.step(5010);
    if (stack.context_stops != 1 || stack.lost_entity_stops != 1) return fail(3, "teardown count");
    if (session.state() != Session::State::WaitingLink) return fail(4, "not waiting for link");
    stack.link = true;
    for (uint64_t t = 5020; t < 9000; t += 10) session.step(t);
    if (stack.context_starts != 2 || session.sessions() != 2) return fail(5, "reconnect count");
    return 0;
}

// While active, liveness uses the open session (no Agent ping that would open
// a second transport), at most once per interval; a failed session ping tears
// down as a lost session.
static int session_ping_preserves_socket()
{
    FakeStack stack;
    stack.link = true;
    Session session(stack, 51);
    session.step(0);
    const int pings_before = stack.agent_pings;
    for (uint64_t t = 1; t <= 3000; ++t) session.step(t);
    if (stack.agent_pings != pings_before) return fail(1, "agent ping while active");
    if (stack.session_pings != 3) return fail(2, "session ping rate");
    stack.session_ok = false;
    session.step(4000);
    if (session.state() != Session::State::WaitingAgent || stack.lost_entity_stops != 1)
        return fail(3, "lost session not torn down");
    return 0;
}

// A teardown that cannot release an entity quarantines the session: no more
// starts, because the arena may still hold live objects.
static int session_cleanup_failure_quarantines()
{
    FakeStack stack;
    stack.link = true;
    Session session(stack, 51);
    session.step(0);
    stack.fail_stop_entities = true;
    stack.link = false;
    session.step(10);
    if (session.state() != Session::State::Quarantined) return fail(1, "not quarantined");
    if (stack.context_stops != 0) return fail(2, "context stopped under live entities");
    stack.link = true;
    for (uint64_t t = 20; t < 20000; t += 100) session.step(t);
    if (stack.context_starts != 1) return fail(3, "restarted after quarantine");
    return 0;
}

// Runs the session until it is active or the deadline passes; returns the
// time reached. Steps every 10 ms like the ROS task.
static uint64_t run_until_active(Session &session, uint64_t now, uint64_t limit)
{
    for (; now < limit && session.state() != Session::State::Active; now += 10) session.step(now);
    return now;
}

// No Agent, Agent appearance, Agent restart, IP change (the old socket's
// session ping fails), cable loss, a failure at every start stage, then 1000
// link-loss cycles: one session at a time, nothing left alive after each
// teardown, and recovery every time.
static int session_reconnect_fixture()
{
    FakeStack stack;
    stack.track = true;
    stack.link = true;
    stack.agent = false;
    Session session(stack, 51);
    uint64_t now = 0;
    for (; now < 20000; now += 10) session.step(now);
    if (stack.context_starts || session.state() != Session::State::WaitingAgent) return fail(1, "started without Agent");
    stack.agent = true;  // Agent appears: within the 5 s backoff cap
    now = run_until_active(session, now, now + 5100);
    if (session.state() != Session::State::Active || stack.live != 3) return fail(2, "Agent appearance");
    for (int lost = 0; lost < 2; ++lost) {  // Agent restart, then IP change
        stack.session_ok = false;
        session.step(now + 1000);
        stack.session_ok = true;
        if (stack.live != 0 || session.state() != Session::State::WaitingAgent) return fail(3, "lost session");
        now = run_until_active(session, now + 1000, now + 7000);
        if (session.state() != Session::State::Active || stack.live != 3) return fail(4, "recovery");
    }
    bool *stages[] = {&stack.fail_context, &stack.fail_entities, &stack.fail_wait_set};
    for (bool *stage : stages) {
        stack.link = false;
        session.step(now);
        if (stack.live != 0) return fail(5, "cable loss teardown");
        stack.link = true;
        *stage = true;
        const int starts = stack.context_starts;
        for (uint64_t end = now + 6000; now < end; now += 10) session.step(now);
        if (stack.live != 0 || stack.context_starts == starts || session.state() != Session::State::WaitingAgent)
            return fail(6, "failed stage left objects or stopped retrying");
        *stage = false;
        now = run_until_active(session, now, now + 6000);
        if (session.state() != Session::State::Active) return fail(7, "no recovery after stage failure");
    }
    const uint32_t before = session.sessions();
    for (int cycle = 0; cycle < 1000; ++cycle) {
        stack.link = false;
        session.step(now);
        now += 10;
        if (stack.live != 0 || session.state() != Session::State::WaitingLink) return fail(8, "cycle teardown");
        stack.link = true;
        now = run_until_active(session, now, now + 6000);
        if (session.state() != Session::State::Active || stack.live != 3) return fail(9, "cycle reconnect");
    }
    if (session.sessions() != before + 1000 || stack.max_live != 3) return fail(10, "duplicate session or leak");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return fail(90, "usage: ros_session_test CASE");
    struct { const char *name; int (*run)(); } cases[] = {
        {"session_partial_init_unwind", session_partial_init_unwind},
        {"session_link_up_without_servers", session_link_up_without_servers},
        {"session_repeated_up_no_duplicate", session_repeated_up_no_duplicate},
        {"session_ping_preserves_socket", session_ping_preserves_socket},
        {"session_cleanup_failure_quarantines", session_cleanup_failure_quarantines},
        {"session_reconnect_fixture", session_reconnect_fixture},
    };
    for (const auto &c : cases)
        if (std::strcmp(argv[1], c.name) == 0) return c.run();
    return fail(91, "unknown case");
}
