// T09: temperature targets, waits and autotune (HeaterCore) against a fake.
#include <cmath>
#include <cstdio>

#include "HeaterCore.h"

using HeaterCore::Status;
using State = OperationState::State;

namespace {
int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); } } while (0)

struct Fake final : HeaterCore::Hardware {
    HeaterCore::Info infos[HeaterCore::max_heaters]{};
    float temp[HeaterCore::max_heaters]{};
    float tgt[HeaterCore::max_heaters]{};
    HeaterCore::Gains g[HeaterCore::max_heaters]{};
    HeaterCore::Gains m301[HeaterCore::max_heaters]{};  // gains in M301 units
    int pid_writes = 0;
    bool halt = false;
    int writes = 0, offs = 0, readonly_touch = 0;
    // Autotune script: what the tune does and how it ends.
    HeaterCore::TuneEnd tune_end = HeaterCore::TuneEnd::Completed;
    HeaterCore::Core *core = nullptr;
    uint64_t cancel_op = 0;  // cancel this op from inside the tune (reserved-slot pump)

    Fake()
    {
        infos[0] = {true, false, 0.0F, 300.0F};
        infos[1] = {true, false, 0.0F, 120.0F};
        infos[2] = {true, true, -20.0F, 400.0F};  // read-only sensor: no heater
        for (auto &x : g) x = {10.0F, 0.3F, 50.0F};
    }
    const HeaterCore::Info &info(unsigned i) const override { return infos[i]; }
    float temperature(unsigned i) const override { return temp[i]; }
    float target(unsigned i) const override { return tgt[i]; }
    void write_target(unsigned i, float c) override
    {
        if (infos[i].readonly) ++readonly_touch;
        ++writes;
        tgt[i] = c;
    }
    void write_off(unsigned i) override
    {
        if (infos[i].readonly) ++readonly_touch;  // would dereference a null heater pin
        ++offs;
        tgt[i] = 0;
    }
    bool halted() const override { return halt; }
    HeaterCore::Gains gains(unsigned i) const override { return g[i]; }
    void write_gains(unsigned i, const HeaterCore::Gains &v) override { g[i] = v; }
    HeaterCore::Gains pid(unsigned i) const override { return m301[i]; }
    void write_pid(unsigned i, const HeaterCore::Gains &v) override { m301[i] = v; ++pid_writes; }
    uint32_t tune_timeout = 0;
    HeaterCore::TuneEnd tune(unsigned i, float, unsigned, uint32_t timeout_ms, const volatile bool &cancel) override
    {
        tune_timeout = timeout_ms;
        g[i] = {99.0F, 9.0F, 999.0F};  // the tuner may load gains before it ends
        if (cancel_op != 0 && core != nullptr) (void)core->cancel(cancel_op, 0);
        if (cancel) return HeaterCore::TuneEnd::Cancelled;
        return tune_end;
    }
};

HeaterCore::Request req(uint8_t heater, uint8_t op, double t = 0, double tol = 0, uint32_t dwell = 0,
                        uint32_t timeout = 0, uint8_t cycles = 0)
{
    HeaterCore::Request r{};
    r.heater = heater;
    r.operation = op;
    r.target_c = t;
    r.tolerance_c = tol;
    r.dwell_ms = dwell;
    r.timeout_ms = timeout;
    r.cycles = cycles;
    return r;
}

void literal_one_two_not_presets()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    // 1 and 2 are preset shortcuts only on the G-code path; here they are
    // literal targets, and too low for the sensor range check: rejected.
    CHECK(c.apply(req(0, HeaterCore::set_target, 1.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(0, HeaterCore::set_target, 2.0), next, 0, op) == Status::Invalid);
    CHECK(f.writes == 0 && f.tgt[0] == 0.0F);
    CHECK(c.apply(req(0, HeaterCore::set_target, 2.5), next, 0, op) == Status::Ok && f.tgt[0] == 2.5F);
    CHECK(c.apply(req(0, HeaterCore::set_target, 210.0), next, 0, op) == Status::Ok && f.tgt[0] == 210.0F);
    CHECK(op == 0 && next == 1);  // a target is not a tracked operation
}

void readonly_sensor_write_denied()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    CHECK(c.apply(req(2, HeaterCore::set_target, 50.0), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(req(2, HeaterCore::off), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(req(2, HeaterCore::wait, 50.0, 1.0, 0, 1000), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(req(2, HeaterCore::autotune, 50.0), next, 0, op) == Status::Unsupported);
    CHECK(f.readonly_touch == 0 && f.writes == 0 && f.offs == 0);
}

void nonfinite_range_rejected()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    const double bad[] = {NAN, INFINITY, -INFINITY, 120.5, -5.0, 0.0};
    for (double t : bad) CHECK(c.apply(req(1, HeaterCore::set_target, t), next, 0, op) == Status::Invalid);
    CHECK(f.writes == 0);
    CHECK(c.apply(req(1, HeaterCore::set_target, 120.0), next, 0, op) == Status::Ok);  // the limit itself
    // Wait shape: finite tolerance > 0, finite timeout, dwell within it.
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, NAN, 0, 1000), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 0.0, 0, 1000), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 1.0, 0, 0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 1.0, 2000, 1000), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 1.0, 0, 999), next, 0, op) == Status::Invalid);  // timeout >= 1 s
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 1.0, 60001, 120000), next, 0, op) == Status::Invalid);  // dwell <= 60 s
    CHECK(c.apply(req(1, HeaterCore::wait, 120.0, 1.0, 0, HeaterCore::max_timeout_ms + 1), next, 0, op) ==
          Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::autotune, 100.0, 0, 0, 0, 7), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(1, HeaterCore::autotune, NAN), next, 0, op) == Status::Invalid);
    CHECK(c.apply(req(7, HeaterCore::set_target, 50.0), next, 0, op) == Status::NotConfigured);
    CHECK(c.apply(req(0, 9, 50.0), next, 0, op) == Status::Invalid);
}

void off_no_null_heater()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    CHECK(c.apply(req(0, HeaterCore::set_target, 200.0), next, 0, op) == Status::Ok);
    CHECK(c.apply(req(0, HeaterCore::off), next, 0, op) == Status::Ok && f.offs == 1 && f.tgt[0] <= 0.0F);
    CHECK(c.apply(req(5, HeaterCore::off), next, 0, op) == Status::NotConfigured && f.offs == 1);
    CHECK(f.readonly_touch == 0);
}

void wait_continuous_dwell()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 40, op = 0;
    f.tgt[0] = 200.0F;
    CHECK(c.apply(req(0, HeaterCore::wait, 200.0, 2.0, 1000, 10000), next, 0, op) == Status::Ok);
    CHECK(op == 40 && next == 41);
    const MotionCore::Op *o = c.find(op);
    CHECK(o != nullptr && o->family == MotionCore::Family::HeaterWait && o->axes == 0);
    f.temp[0] = 199.0F;
    c.step(0);
    f.temp[0] = 203.0F;  // leaves the band: the dwell restarts
    c.step(500);
    f.temp[0] = 199.5F;
    c.step(600);
    c.step(1500);
    CHECK(c.find(op)->state == State::Running);
    c.step(1600);
    CHECK(c.find(op)->state == State::Succeeded && c.find(op)->result == Status::Ok);
    // A second wait that never settles times out.
    CHECK(c.apply(req(0, HeaterCore::wait, 200.0, 2.0, 0, 3000), next, 2000, op) == Status::Ok);
    f.temp[0] = 150.0F;
    c.step(4999);
    CHECK(c.find(op)->state == State::Running);
    c.step(5000);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Timeout);
}

void target_change_wait_conflict()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0, op2 = 0;
    f.tgt[0] = 200.0F;
    f.temp[0] = 20.0F;
    // A wait names the target it waits for; another one is a conflict.
    CHECK(c.apply(req(0, HeaterCore::wait, 180.0, 2.0, 0, 9000), next, 0, op) == Status::Conflict);
    CHECK(c.apply(req(0, HeaterCore::wait, 200.0, 2.0, 0, 9000), next, 0, op) == Status::Ok);
    CHECK(c.apply(req(0, HeaterCore::wait, 200.0, 2.0, 0, 9000), next, 0, op2) == Status::Busy);
    f.tgt[0] = 190.0F;  // changed by M104 or another client
    c.step(100);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Conflict);
    // A ROS target change ends the wait the same way.
    CHECK(c.apply(req(0, HeaterCore::wait, 190.0, 2.0, 0, 9000), next, 200, op) == Status::Ok);
    CHECK(c.apply(req(0, HeaterCore::set_target, 170.0), next, 300, op2) == Status::Ok);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Conflict);
    // Off ends it too; no heater off: wait for a target that is not set.
    CHECK(c.apply(req(0, HeaterCore::wait, 170.0, 2.0, 0, 9000), next, 400, op) == Status::Ok);
    CHECK(c.apply(req(0, HeaterCore::off), next, 500, op2) == Status::Ok);
    CHECK(c.find(op)->result == Status::Conflict);
    CHECK(c.apply(req(0, HeaterCore::wait, 170.0, 2.0, 0, 9000), next, 600, op) == Status::Conflict);
    // Cancel: the wait ends Cancelled; the target stays.
    f.tgt[1] = 60.0F;
    CHECK(c.apply(req(1, HeaterCore::wait, 60.0, 1.0, 0, 9000), next, 700, op) == Status::Ok);
    CHECK(c.cancel(op, 800) == Status::Ok && c.find(op)->state == State::Cancelled && f.tgt[1] == 60.0F);
    CHECK(c.cancel(op, 900) == Status::Conflict);
    CHECK(c.cancel(424242, 900) == Status::Invalid);
}

HeaterCore::Request pid_req(uint8_t heater, double kp, double ki, double kd)
{
    HeaterCore::Request r = req(heater, HeaterCore::set_pid);
    r.kp = kp;
    r.ki = ki;
    r.kd = kd;
    return r;
}

void set_pid_rules()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 10, op = 0;
    CHECK(c.apply(pid_req(0, 12.5, 0.4, 60.0), next, 0, op) == Status::Ok);
    CHECK(op == 0 && next == 10 && f.pid_writes == 1);  // immediate, no operation
    CHECK(f.m301[0].p == 12.5F && f.m301[0].i == 0.4F && f.m301[0].d == 60.0F);
    CHECK(c.apply(pid_req(0, 0.0, 0.0, 0.0), next, 0, op) == Status::Invalid);       // all zero: the heater would never heat
    CHECK(c.apply(pid_req(0, -1.0, 0.4, 60.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(pid_req(0, 10001.0, 0.4, 60.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(pid_req(0, std::nan(""), 0.4, 60.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(pid_req(0, 10.0, INFINITY, 60.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(pid_req(0, 10000.0, 0.0, 0.0), next, 0, op) == Status::Ok);      // upper bound inclusive
    CHECK(f.pid_writes == 2);
    CHECK(c.apply(pid_req(2, 10.0, 1.0, 1.0), next, 0, op) == Status::Unsupported);  // sensor without a heater
    CHECK(c.apply(pid_req(5, 10.0, 1.0, 1.0), next, 0, op) == Status::NotConfigured);
    f.tgt[0] = 100.0F;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 0, op) == Status::Ok);  // accepted: next step runs it
    CHECK(c.apply(pid_req(0, 10.0, 1.0, 1.0), next, 0, op) == Status::Busy);         // not while tuning
    CHECK(f.pid_writes == 2);
    c.step(1);
    f.halt = true;
    CHECK(c.apply(pid_req(1, 10.0, 1.0, 1.0), next, 2, op) == Status::Faulted);
}

void autotune_cancel_previous_gains()
{
    Fake f;
    HeaterCore::Core c(f);
    f.core = &c;
    uint64_t next = 10, op = 0;
    // Accepted at once with its id (so it can be cancelled); the next step
    // runs the tune. Cancelled from inside it: previous gains, heater off.
    f.cancel_op = 10;
    f.tgt[0] = 100.0F;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, 0, 0), next, 0, op) == Status::Ok);
    CHECK(op == 10 && c.find(op)->family == MotionCore::Family::HeaterAutotune);
    CHECK(c.find(op)->state == State::Running && f.g[0].p == 10.0F);
    CHECK(c.tuning(0) && !c.tuning(1));
    uint64_t op2 = 0;
    CHECK(c.apply(req(1, HeaterCore::autotune, 100.0), next, 0, op2) == Status::Busy);  // one tune at a time
    c.step(10);
    CHECK(!c.tuning(0));
    CHECK(c.find(op)->state == State::Cancelled && c.find(op)->result == Status::Cancelled);
    CHECK(f.g[0].p == 10.0F && f.g[0].i == 0.3F && f.g[0].d == 50.0F);
    CHECK(f.tgt[0] <= 0.0F);  // no heat restored after a tune
    // Cancelled before it starts: the tune never runs.
    f.cancel_op = 0;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 20, op) == Status::Ok);
    CHECK(c.cancel(op, 21) == Status::Ok);
    c.step(22);
    CHECK(c.find(op)->state == State::Cancelled && f.g[0].p == 10.0F);
    // A halt or sensor fault keeps the previous gains as well.
    f.tune_end = HeaterCore::TuneEnd::Halted;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 30, op) == Status::Ok);
    c.step(31);
    CHECK(c.find(op)->state == State::Aborted && c.find(op)->result == Status::Aborted && f.g[0].p == 10.0F);
    f.tune_end = HeaterCore::TuneEnd::SensorFault;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 40, op) == Status::Ok);
    c.step(41);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Faulted && f.g[0].p == 10.0F);
    // Out of cycles (legacy "probably inaccurate") or out of time: TIMEOUT,
    // previous gains.
    f.tune_end = HeaterCore::TuneEnd::Unresolved;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 42, op) == Status::Ok);
    c.step(43);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Timeout && f.g[0].p == 10.0F);
    CHECK(f.tune_timeout == HeaterCore::max_timeout_ms);  // 0 asks for the maximum
    f.tune_end = HeaterCore::TuneEnd::Timeout;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, 5000), next, 44, op) == Status::Ok);
    c.step(45);
    CHECK(c.find(op)->result == Status::Timeout && f.g[0].p == 10.0F && f.tune_timeout == 5000);
    // Cycles 8..20 (legacy floor 8, policy cap 20); timeout 1 s..1 h.
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, 0, 7), next, 46, op) == Status::Invalid);
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, 0, 21), next, 46, op) == Status::Invalid);
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, 999), next, 46, op) == Status::Invalid);
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0, 0, 0, HeaterCore::max_timeout_ms + 1), next, 46, op) ==
          Status::Invalid);
    // Completed: the new gains stay (in memory, not in the config file).
    f.tune_end = HeaterCore::TuneEnd::Completed;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 50, op) == Status::Ok);
    c.step(51);
    CHECK(c.find(op)->state == State::Succeeded && c.find(op)->result == Status::Ok && f.g[0].p == 99.0F);
}

// Heat a ROS client left on is ROS work: losing the lease must halt (T06),
// which turns every heater off; no heat is restored afterwards.
void ros_heat_arms_lease_halt()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    CHECK(!c.active());
    CHECK(c.apply(req(0, HeaterCore::set_target, 200.0), next, 0, op) == Status::Ok && c.active());
    CHECK(c.apply(req(0, HeaterCore::off), next, 1, op) == Status::Ok && !c.active());
    CHECK(c.apply(req(0, HeaterCore::set_target, 200.0), next, 2, op) == Status::Ok);
    f.halt = true;  // the halt cleared the legacy targets
    c.step(3);
    CHECK(!c.active());
    f.halt = false;
    c.step(4);
    CHECK(!c.active());
    // A wait or tune is ROS work too, until it ends.
    f.tgt[0] = 0.0F;
    CHECK(c.apply(req(0, HeaterCore::autotune, 200.0), next, 5, op) == Status::Ok && c.active());
    CHECK(c.cancel(op, 6) == Status::Ok);
    c.step(7);
    CHECK(!c.active());
}

void sensor_fault_without_network()
{
    Fake f;
    HeaterCore::Core c(f);
    uint64_t next = 1, op = 0;
    f.tgt[0] = 200.0F;
    f.temp[0] = 100.0F;
    CHECK(c.apply(req(0, HeaterCore::wait, 200.0, 2.0, 0, 60000), next, 0, op) == Status::Ok);
    f.temp[0] = NAN;  // sensor lost; no ROS traffic needed for the reaction
    c.step(100);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Faulted);
    CHECK(f.tgt[0] <= 0.0F && f.offs == 1);
    // A halt aborts a wait; nothing reheats afterwards.
    f.temp[0] = 20.0F;
    f.tgt[1] = 80.0F;
    CHECK(c.apply(req(1, HeaterCore::wait, 80.0, 1.0, 0, 60000), next, 200, op) == Status::Ok);
    f.halt = true;
    f.tgt[1] = 0.0F;  // TemperatureControl::on_halt clears targets
    c.step(300);
    CHECK(c.find(op)->state == State::Aborted && c.find(op)->result == Status::Aborted);
    const int writes = f.writes;
    f.halt = false;
    c.step(400);
    c.step(5000);
    CHECK(f.writes == writes && f.tgt[1] == 0.0F);
}
}  // namespace

int main()
{
    literal_one_two_not_presets();
    readonly_sensor_write_denied();
    nonfinite_range_rejected();
    off_no_null_heater();
    wait_continuous_dwell();
    target_change_wait_conflict();
    set_pid_rules();
    autotune_cancel_previous_gains();
    sensor_fault_without_network();
    ros_heat_arms_lease_halt();
    std::printf("heater core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
