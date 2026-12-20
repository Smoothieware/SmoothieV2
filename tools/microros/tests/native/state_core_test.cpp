// T16 state topics: machine/session/owner codes, SI conversion, event log.
#include <cmath>
#include <cstdio>

#include "StateCore.h"

using namespace StateCore;
using State = OperationState::State;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static Inputs base()
{
    Inputs in{};
    in.config_ok = true;
    return in;
}

static void codes()
{
    Inputs in = base();
    CHECK(machine_state(in) == ready);
    CHECK(session_state(in) == connected_inactive);
    CHECK(owner_class(in) == owner_none);
    in.config_ok = false;
    CHECK(machine_state(in) == config_error);
    in = base();
    in.halted = true;
    in.ros_busy = true;
    CHECK(machine_state(in) == fault);             // a halt wins over activity
    in = base();
    in.fault_latched = true;
    CHECK(machine_state(in) == fault);
    in = base();
    in.lease_live = true;
    CHECK(session_state(in) == connected_active);
    CHECK(owner_class(in) == owner_ros);
    CHECK(machine_state(in) == ready);
    in.deactivated = true;
    CHECK(session_state(in) == connected_inactive);
    CHECK(machine_state(in) == inactive);
    CHECK(owner_class(in) == owner_ros);            // still holds the lease
    in = base();
    in.local_job = true;
    CHECK(owner_class(in) == owner_local);
    CHECK(machine_state(in) == running);
    in = base();
    in.machine_active = true;
    CHECK(machine_state(in) == running);
    in = base();
    in.lease_live = in.ros_busy = true;
    CHECK(machine_state(in) == running);
    in.holding = true;
    CHECK(machine_state(in) == holding);
    in.holding = false;
    in.held = true;
    CHECK(machine_state(in) == held);
    in.stopping = true;
    CHECK(machine_state(in) == stopping);           // stopping wins over held
}

static void si()
{
    CHECK(std::fabs(to_si(10.0F, false) - 0.010) < 1e-9);
    CHECK(std::fabs(to_si(180.0F, true) - 3.14159265358979) < 1e-6);
    CHECK(to_si(0.0F, true) == 0.0);
}

static MotionCore::Op op(uint64_t id, State s)
{
    MotionCore::Op o{};
    o.id = id;
    o.state = s;
    return o;
}

static void events()
{
    EventLog log;
    MotionCore::Op ops[4] = {};
    unsigned out[4];
    CHECK(log.scan(ops, 4, out, 4) == 0);           // empty mirror: nothing
    ops[0] = op(1, State::Running);
    ops[2] = op(2, State::Accepted);
    CHECK(log.scan(ops, 4, out, 4) == 2);
    CHECK(out[0] == 0 && out[1] == 2);
    CHECK(log.emitted(ops, 0) == 1);
    CHECK(log.scan(ops, 4, out, 4) == 1);           // slot 2 still pending
    CHECK(out[0] == 2);
    CHECK(log.emitted(ops, 2) == 2);                // consecutive sequence
    CHECK(log.scan(ops, 4, out, 4) == 0);           // nothing changed
    ops[0].state = State::Succeeded;
    CHECK(log.scan(ops, 4, out, 1) == 1 && out[0] == 0);
    CHECK(log.emitted(ops, 0) == 3);
    CHECK(log.overflow() == 0);
    // Slot 2 replaced before its terminal state was published: one loss.
    ops[2] = op(5, State::Running);
    CHECK(log.scan(ops, 4, out, 4) == 1 && out[0] == 2);
    CHECK(log.overflow() == 1);
    CHECK(log.scan(ops, 4, out, 4) == 1);           // counted once, still pending
    CHECK(log.overflow() == 1);
    (void)log.emitted(ops, 2);
    // Slot 0 replaced after its terminal state was published: no loss.
    ops[0] = op(6, State::Accepted);
    CHECK(log.scan(ops, 4, out, 4) == 1);
    CHECK(log.overflow() == 1);
    // Budget: three changed slots, room for two.
    ops[1] = op(7, State::Running);
    ops[3] = op(8, State::Running);
    CHECK(log.scan(ops, 4, out, 2) == 2);
    // More slots than the log tracks are ignored, not overrun.
    MotionCore::Op many[EventLog::capacity + 4] = {};
    for (auto &m : many) m = op(9, State::Running);
    unsigned wide[EventLog::capacity + 4];
    EventLog other;
    CHECK(other.scan(many, EventLog::capacity + 4, wide, EventLog::capacity + 4) == EventLog::capacity);
}

int main()
{
    codes();
    si();
    events();
    if (failures == 0) std::printf("state core: all cases passed\n");
    return failures == 0 ? 0 : 1;
}
