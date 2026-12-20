// T10: guarded probe and strategy runs (native, fake hardware).
#include <cmath>
#include <cstdio>

#include "ProbeCore.h"

namespace {
int failures = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c);      \
            ++failures;                                                  \
        }                                                                \
    } while (0)

using ProbeCore::End;
using ProbeCore::Status;
using State = OperationState::State;

struct Fake final : ProbeCore::Hardware {
    ProbeCore::Info inf{true, true, 20.0F, 10.0F};
    bool trig = false, halt = false, known = true, retract_ok = true;
    End end = End::Contact;
    float moved = 4.25F;
    int probes = 0, retracts = 0, calibrations = 0;
    uint32_t timeout_seen = 0;
    float travel_seen = 0;
    ProbeCore::Core *core = nullptr;
    uint64_t cancel_op = 0, watch_op = 0;
    float value_at_retract = -1;
    const ProbeCore::Info &info() const override { return inf; }
    bool triggered() const override { return trig; }
    bool halted() const override { return halt; }
    bool position_known() const override { return known; }
    End probe(uint8_t, bool, float, float travel, uint32_t timeout_ms, const volatile bool &cancel,
              float &moved_mm) override
    {
        ++probes;
        travel_seen = travel;
        timeout_seen = timeout_ms;
        if (cancel_op != 0) (void)core->cancel(cancel_op, 0);  // arrives while the probe moves
        moved_mm = moved;
        return cancel ? End::Cancelled : end;
    }
    bool retract() override
    {
        ++retracts;
        if (core != nullptr && watch_op != 0) value_at_retract = core->find(watch_op)->value;
        return retract_ok;
    }
    End calibrate(uint32_t timeout_ms, const volatile bool &cancel) override
    {
        ++calibrations;
        timeout_seen = timeout_ms;
        if (cancel_op != 0) (void)core->cancel(cancel_op, 0);
        return cancel ? End::Cancelled : end;
    }
};

ProbeCore::Request probe_req(double speed = 5.0, double travel = 10.0, uint32_t timeout = 0, uint8_t axis = 2)
{
    return {ProbeCore::probe, axis, false, speed, travel, timeout};
}

void preconditions()
{
    Fake f;
    ProbeCore::Core c(f);
    uint64_t next = 1, op = 0;
    CHECK(c.apply(probe_req(NAN), next, 0, op) == Status::Invalid);
    CHECK(c.apply(probe_req(0.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(probe_req(10.5), next, 0, op) == Status::Invalid);       // above max speed
    CHECK(c.apply(probe_req(5.0, 20.5), next, 0, op) == Status::Invalid);  // above max travel
    CHECK(c.apply(probe_req(5.0, -1.0), next, 0, op) == Status::Invalid);
    CHECK(c.apply(probe_req(5.0, 10.0, 999), next, 0, op) == Status::Invalid);
    CHECK(c.apply(probe_req(5.0, 10.0, ProbeCore::max_timeout_ms + 1), next, 0, op) == Status::Invalid);
    CHECK(c.apply(probe_req(5.0, 10.0, 0, 3), next, 0, op) == Status::Invalid);
    ProbeCore::Request bad = probe_req();
    bad.operation = 9;
    CHECK(c.apply(bad, next, 0, op) == Status::Invalid);
    f.known = false;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::PositionUnknown);
    f.known = true;
    f.inf.present = false;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::NotConfigured);
    f.inf.present = true;
    CHECK(op == 0 && next == 1 && f.probes == 0);
    // Travel 0 means the configured max_travel; timeout 0 the default.
    CHECK(c.apply(probe_req(5.0, 0.0), next, 0, op) == Status::Ok && op == 1 && next == 2);
    uint64_t op2 = 0;
    CHECK(c.apply(probe_req(), next, 0, op2) == Status::Busy);  // one probe or strategy at a time
    CHECK(c.active() && c.find(op)->family == MotionCore::Family::Probe && c.find(op)->state == State::Running);
    c.step(1);
    CHECK(f.travel_seen == 20.0F && f.timeout_seen == ProbeCore::default_timeout_ms);
    CHECK(!c.active());
}

void initially_triggered_probe()
{
    Fake f;
    ProbeCore::Core c(f);
    uint64_t next = 1, op = 0;
    f.trig = true;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::Conflict && f.probes == 0);
    // Triggered between accept and start: no move, separate outcome.
    f.trig = false;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::Ok);
    f.trig = true;
    c.step(1);
    CHECK(f.probes == 0 && c.find(op)->state == State::Failed && c.find(op)->result == Status::Conflict);
    CHECK(c.find(op)->detail == ProbeCore::detail_triggered);
}

void contact_recorded_before_retract()
{
    Fake f;
    ProbeCore::Core c(f);
    f.core = &c;
    uint64_t next = 1, op = 0;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::Ok);
    f.watch_op = op;
    c.step(1);
    CHECK(f.probes == 1 && f.retracts == 1 && f.value_at_retract == 4.25F);
    const MotionCore::Op *o = c.find(op);
    CHECK(o->state == State::Succeeded && o->result == Status::Ok && o->detail == ProbeCore::detail_contact);
    CHECK(o->value == 4.25F && o->position_known);
    // A failed retract after contact keeps the contact but fails the operation.
    f.retract_ok = false;
    CHECK(c.apply(probe_req(), next, 2, op) == Status::Ok);
    c.step(3);
    o = c.find(op);
    CHECK(o->state == State::Failed && o->result == Status::IoError && o->detail == ProbeCore::detail_retract_failed);
    CHECK(o->value == 4.25F);
}

void no_contact_and_limit()
{
    Fake f;
    ProbeCore::Core c(f);
    uint64_t next = 1, op = 0;
    f.end = End::NoContact;
    f.moved = 10.0F;
    CHECK(c.apply(probe_req(), next, 0, op) == Status::Ok);
    c.step(1);
    const MotionCore::Op *o = c.find(op);
    CHECK(o->state == State::Failed && o->result == Status::Expired && o->detail == ProbeCore::detail_no_contact);
    CHECK(f.retracts == 1 && o->value == 10.0F);  // never reported as a contact
    // A limit switch or halt during the move: no retract, position unknown.
    f.end = End::Halted;
    CHECK(c.apply(probe_req(), next, 2, op) == Status::Ok);
    c.step(3);
    o = c.find(op);
    CHECK(o->state == State::Aborted && o->result == Status::Aborted && o->detail == ProbeCore::detail_halted);
    CHECK(f.retracts == 1 && !o->position_known);
    // Halted before the move started: nothing moves.
    f.halt = true;
    CHECK(c.apply(probe_req(), next, 4, op) == Status::Ok);
    c.step(5);
    CHECK(f.probes == 2 && c.find(op)->state == State::Aborted);
}

void cancel_every_phase()
{
    Fake f;
    ProbeCore::Core c(f);
    f.core = &c;
    uint64_t next = 1, op = 0;
    // Before it starts: nothing moves.
    CHECK(c.apply(probe_req(), next, 0, op) == Status::Ok);
    CHECK(c.cancel(op, 1) == Status::Ok);
    c.step(2);
    CHECK(f.probes == 0 && c.find(op)->state == State::Cancelled && c.find(op)->result == Status::Cancelled);
    // While it moves: stopped, no retract (no surprise move).
    CHECK(c.apply(probe_req(), next, 3, op) == Status::Ok);
    f.cancel_op = op;
    c.step(4);
    CHECK(f.probes == 1 && f.retracts == 0 && c.find(op)->state == State::Cancelled);
    CHECK(c.find(op)->detail == ProbeCore::detail_cancelled);
    // After it ended: terminal result is immutable.
    CHECK(c.cancel(op, 5) == Status::Conflict && c.find(op)->state == State::Cancelled);
    CHECK(c.cancel(999, 5) == Status::Invalid);
    // Timeout: stopped by the binding, failed, no retract.
    f.cancel_op = 0;
    f.end = End::Timeout;
    CHECK(c.apply(probe_req(5.0, 10.0, 2000), next, 6, op) == Status::Ok);
    c.step(7);
    CHECK(f.timeout_seen == 2000 && c.find(op)->result == Status::Timeout && f.retracts == 0);
}

void strategy_measure_apply_calibrate()
{
    Fake f;
    ProbeCore::Core c(f);
    f.core = &c;
    uint64_t next = 1, op = 0;
    ProbeCore::Request r{ProbeCore::level_measure, 0, false, 0, 0, 0};
    // No legacy strategy separates measuring from activating compensation.
    CHECK(c.apply(r, next, 0, op) == Status::Unsupported);
    r.operation = ProbeCore::level_apply;
    CHECK(c.apply(r, next, 0, op) == Status::Unsupported && f.calibrations == 0);
    r.operation = ProbeCore::level_calibrate;
    f.inf.calibration = false;
    CHECK(c.apply(r, next, 0, op) == Status::NotConfigured);
    f.inf.calibration = true;
    f.known = false;
    CHECK(c.apply(r, next, 0, op) == Status::PositionUnknown);
    f.known = true;
    CHECK(c.apply(r, next, 0, op) == Status::Ok && c.find(op)->family == MotionCore::Family::Level);
    c.step(1);
    CHECK(f.calibrations == 1 && c.find(op)->state == State::Succeeded && f.retracts == 0);
    f.end = End::NoContact;
    CHECK(c.apply(r, next, 2, op) == Status::Ok);
    c.step(3);
    CHECK(c.find(op)->result == Status::Faulted && c.find(op)->detail == ProbeCore::detail_strategy_failed);
    f.end = End::Contact;
    CHECK(c.apply(r, next, 4, op) == Status::Ok);
    f.cancel_op = op;
    c.step(5);
    CHECK(c.find(op)->state == State::Cancelled);
}
}  // namespace

int main()
{
    preconditions();
    initially_triggered_probe();
    contact_recorded_before_retract();
    no_contact_and_limit();
    cancel_every_phase();
    strategy_measure_apply_calibrate();
    std::printf("probe core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
