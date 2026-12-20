// T07 motion adapter core against a fake machine. Usage: motion-core
#include <cmath>
#include <cstdio>
#include <vector>

#include "MotionCore.h"

using SmoothieCommand::Status;
using OperationState::State;
using namespace MotionCore;

namespace {
int failures = 0;
#define CHECK(x)                                                        \
    do {                                                                \
        if (!(x)) {                                                     \
            std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

bool near(double a, double b, double tol = 1e-4) { return std::fabs(a - b) <= tol; }

struct Fake : Machine {
    AxisInfo axes[max_axes]{};
    float pos[max_axes]{};          // last requested (native)
    std::vector<std::vector<float>> appended;  // deltas
    std::vector<float> rates;
    unsigned in_queue = 0, capacity = 4, seg = 1;
    bool moving = false, must = false, halt = false, hold = false, decelerated = false, armed = false;
    bool fail_append = false;       // next append halts the machine
    uint8_t homable = 0xff, homed = 0;
    unsigned discards = 0, homes = 0;

    Fake()
    {
        for (unsigned i = 0; i < 3; ++i) axes[i] = {true, false, 500.0F, 1.0F, 0.0F};  // no travel limit
        axes[3] = {true, true, 3600.0F, 1.0F, 0.0F};                                   // rotary A
    }
    const AxisInfo &axis(unsigned i) const override { return axes[i]; }
    void position(float *p) const override { for (unsigned i = 0; i < max_axes; ++i) p[i] = pos[i]; }
    bool must_home() const override { return must; }
    bool halted() const override { return halt; }
    bool room() const override { return in_queue < capacity; }
    unsigned segments(const float *, const float *, float) const override { return seg; }
    bool append(const float *d, float rate) override
    {
        if (fail_append) {
            halt = true;
            return false;
        }
        if (halt) return false;
        appended.emplace_back(d, d + max_axes);
        rates.push_back(rate);
        for (unsigned i = 0; i < max_axes; ++i)
            if (!std::isnan(d[i])) pos[i] += d[i];
        ++in_queue;
        moving = true;
        return true;
    }
    bool idle() const override { return in_queue == 0 && !moving; }
    void feed_hold(bool on) override { hold = on; if (!on) decelerated = false; }
    bool holding() const override { return hold && decelerated; }
    void discard() override { ++discards; in_queue = 0; moving = false; hold = decelerated = false; }
    uint8_t home(uint8_t mask) override { ++homes; homed |= mask & homable; return homed; }
    uint8_t homed_mask() const override { return homed; }
    void arm(bool on) override { armed = on; }
    float override_percent = 100.0F;
    unsigned set_positions = 0;
    float feed_override() const override { return override_percent; }
    void set_feed_override(float percent) override { override_percent = percent; }
    void set_position(unsigned axis, float native) override { pos[axis] = native; ++set_positions; }
    // Test helpers: the step ticker finishes blocks.
    void run_all() { in_queue = 0; moving = false; }
    void run_one() { if (in_queue) --in_queue; moving = in_queue != 0; }
};

MoveRequest move1(uint8_t axis, double pos, double lin = 0.01, double ang = 1.0)
{
    MoveRequest r{};
    r.targets[0] = {axis, pos};
    r.count = 1;
    r.linear_speed = lin;
    r.angular_speed = ang;
    return r;
}

void move_si_and_modal_isolation()
{
    Fake m;
    Core c(m);
    MoveRequest r{};
    r.targets[0] = {0, 0.010};           // 10 mm
    r.targets[1] = {3, 3.14159265358979 / 2};  // 90 degrees
    r.count = 2;
    r.linear_speed = 0.005;              // 5 mm/s -> 2 s
    r.angular_speed = 3.14159265358979;  // 180 deg/s -> 0.5 s
    CHECK(c.submit_move(r, 1, 0) == Status::Ok);
    CHECK(m.appended.empty());           // nothing before step()
    c.step(1);
    CHECK(m.appended.size() == 1);
    CHECK(near(m.appended[0][0], 10.0) && near(m.appended[0][3], 90.0, 1e-3));
    CHECK(std::isnan(m.appended[0][1]) && std::isnan(m.appended[0][2]));  // untargeted unchanged
    CHECK(near(m.rates[0], 5.0));        // common duration: the linear class limits (2 s)
    CHECK(near(to_si(1000.0, false), 1.0) && near(to_native(3.14159265358979, true), 180.0));
    // The machine boundary has no modal state: only absolute targets as deltas
    // (the binding uses Robot::delta_move; test_motion_binding checks the source).
}

void kinematics_cartesian_corexy_nonlinear()
{
    Fake m;
    m.seg = 5;  // nonlinear arm solution: the machine asks for 5 segments
    m.capacity = 100;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.010), 1, 0) == Status::Ok);
    c.step(1);
    CHECK(m.appended.size() == 5);
    for (auto &d : m.appended) CHECK(near(d[0], 2.0));
    CHECK(near(m.pos[0], 10.0));         // ends exactly on target
    // Room for only two segments per pass: the rest waits, never blocks.
    Fake n;
    n.seg = 5;
    n.capacity = 2;
    Core d(n);
    CHECK(d.submit_move(move1(1, 0.010), 2, 0) == Status::Ok);
    d.step(1);
    CHECK(n.appended.size() == 2);
    n.run_all();
    d.step(2);
    CHECK(n.appended.size() == 4);
    CHECK(d.find(2)->state == State::Running);
}

void partial_axes_unique_targets()
{
    Fake m;
    Core c(m);
    MoveRequest r{};
    r.targets[0] = {0, 0.001};
    r.targets[1] = {0, 0.002};
    r.count = 2;
    r.linear_speed = 0.01;
    CHECK(c.submit_move(r, 1, 0) == Status::Invalid);  // duplicate axis
    CHECK(c.submit_move(move1(0, NAN), 2, 0) == Status::Invalid);
    CHECK(c.submit_move(move1(0, INFINITY), 3, 0) == Status::Invalid);
    CHECK(c.submit_move(move1(5, 0.001), 4, 0) == Status::Invalid);  // axis not configured
    CHECK(c.submit_move(move1(0, 0.001, 0), 5, 0) == Status::Invalid);  // no linear speed
    CHECK(c.submit_move(move1(0, 0.001, 1.0), 6, 0) == Status::Invalid);  // 1000 mm/s > 500 max
    m.axes[0].min_pos = 0;
    m.axes[0].max_pos = 200;
    CHECK(c.submit_move(move1(0, 0.300), 7, 0) == Status::Invalid);  // beyond configured travel
    m.must = true;
    CHECK(c.submit_move(move1(0, 0.001), 8, 0) == Status::PositionUnknown);
    CHECK(m.appended.empty() && c.find(1) == nullptr && !c.busy());  // atomic: nothing recorded
    m.must = false;
    m.pos[1] = 7.0F;
    CHECK(c.submit_move(move1(0, 0.001), 9, 0) == Status::Ok);
    c.step(1);
    CHECK(std::isnan(m.appended[0][1]) && near(m.pos[1], 7.0));
}

void home_per_axis_failure()
{
    Fake m;
    m.homable = 0x3;  // z has no working switch
    Core c(m);
    CHECK(c.submit_home(0x7, 1, 0) == Status::Ok);
    CHECK(c.submit_move(move1(0, 0.001), 2, 0) == Status::Busy);
    c.step(1);
    const Op *op = c.find(1);
    CHECK(op->state == State::Failed && op->result == Status::PositionUnknown && op->homed == 0x3);
    CHECK(c.submit_home(0x3, 3, 2) == Status::Ok);
    c.step(3);
    CHECK(c.find(3)->state == State::Succeeded);
    CHECK(c.submit_home(0x20, 4, 4) == Status::Invalid);  // axis c not configured
}

void append_partial_failure_safe_cancel()
{
    Fake m;
    m.seg = 4;
    m.capacity = 100;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.004), 1, 0) == Status::Ok);
    CHECK(m.armed);
    m.capacity = 2;
    c.step(1);                // two of four segments appended
    m.fail_append = true;     // halt while appending the rest
    m.run_all();
    c.step(2);
    CHECK(c.find(1)->state == State::Aborted && c.find(1)->result == Status::Aborted);
    CHECK(!m.armed);
    // After a local reset (M999) nothing of the old operation is appended.
    m.halt = false;
    m.fail_append = false;
    const size_t before = m.appended.size();
    c.step(3);
    CHECK(m.appended.size() == before);
    CHECK(c.submit_move(move1(0, 0.001), 2, 4) == Status::Ok);
}

void last_step_fence()
{
    Fake m;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.001), 1, 0) == Status::Ok);
    CHECK(c.submit_move(move1(0, 0.002), 2, 0) == Status::Ok);
    c.step(1);
    CHECK(m.appended.size() == 2);
    CHECK(c.find(1)->state == State::Running);
    m.run_one();              // first block done, second still stepping
    c.step(2);
    CHECK(c.find(1)->state == State::Running);  // never early
    CHECK(c.snapshot().completed_fence == 0 && c.snapshot().accepted_fence == 2);
    m.run_one();
    c.step(3);
    CHECK(c.find(1)->state == State::Succeeded && c.find(2)->state == State::Succeeded);
    CHECK(c.snapshot().completed_fence == 2 && c.find(2)->position_known);
    CHECK(!m.armed && !c.busy());
}

void hold_decelerate_resume()
{
    Fake m;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.001), 1, 0) == Status::Ok);
    c.step(1);
    CHECK(c.hold(1) == Status::Ok);
    CHECK(m.hold && c.find(1)->state == State::Holding);
    c.step(2);
    CHECK(c.find(1)->state == State::Holding);  // still decelerating
    m.decelerated = true;
    c.step(3);
    CHECK(c.find(1)->state == State::Held && c.snapshot().held);
    CHECK(c.resume(1) == Status::Ok);
    CHECK(!m.hold && c.find(1)->state == State::Running);
    m.run_all();
    c.step(4);
    CHECK(c.find(1)->state == State::Succeeded);
    CHECK(c.resume(1) == Status::Conflict);
}

void stop_discards_owned_queue()
{
    Fake m;
    m.seg = 3;
    m.capacity = 1;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.003), 1, 0) == Status::Ok);
    CHECK(c.submit_move(move1(1, 0.003), 2, 0) == Status::Ok);
    c.step(1);
    CHECK(c.stop(1) == Status::Ok);
    CHECK(c.find(1)->state == State::Cancelling && c.find(2)->state == State::Cancelling);
    c.step(2);                // decelerating: nothing discarded yet
    CHECK(m.discards == 0);
    m.decelerated = true;
    c.step(3);
    CHECK(m.discards == 1 && c.find(1)->state == State::Cancelled && c.find(2)->state == State::Cancelled);
    CHECK(m.appended.size() == 1 && !m.armed);
    m.capacity = 10;
    c.step(4);
    CHECK(m.appended.size() == 1);  // the remainder is gone
}

void old_cancel_other_op_denied()
{
    Fake m;
    Core c(m);
    CHECK(c.submit_move(move1(0, 0.001), 1, 0) == Status::Ok);
    c.step(1);
    m.run_all();
    c.step(2);
    CHECK(c.find(1)->state == State::Succeeded);
    CHECK(c.submit_move(move1(0, 0.002), 2, 3) == Status::Ok);
    c.step(4);
    CHECK(c.stop(1) == Status::Conflict);   // delayed cancel of a finished operation
    CHECK(c.hold(1) == Status::Conflict);
    CHECK(c.stop(99) == Status::Invalid);   // never existed
    CHECK(c.find(2)->state == State::Running && !m.hold);
}
}  // namespace

void feed_override_bounds_and_halt()
{
    Fake m;
    Core c(m);
    CHECK(c.set_feed_override(150.0) == Status::Ok && near(m.override_percent, 150.0));
    CHECK(c.set_feed_override(10.0) == Status::Ok && c.set_feed_override(200.0) == Status::Ok);
    CHECK(c.set_feed_override(9.9) == Status::Invalid && c.set_feed_override(200.1) == Status::Invalid);
    CHECK(c.set_feed_override(std::nan("")) == Status::Invalid);
    CHECK(near(m.override_percent, 200.0));  // refusals change nothing
    CHECK(c.submit_move(move1(0, 0.010), 1, 0) == Status::Ok);
    CHECK(c.set_feed_override(50.0) == Status::Ok);  // allowed while an operation is live
    m.halt = true;
    CHECK(c.set_feed_override(100.0) == Status::Faulted && near(m.override_percent, 50.0));
}

PositionRequest position1(uint8_t axis, double pos)
{
    PositionRequest r{};
    r.targets[0] = {axis, pos};
    r.count = 1;
    return r;
}

MoveRequest arc_req(double x_mm, double y_mm, uint8_t dir, double cx_mm, double cy_mm)
{
    MoveRequest r{};
    r.targets[0] = {0, x_mm / 1000.0};
    r.targets[1] = {1, y_mm / 1000.0};
    r.count = 2;
    r.linear_speed = 0.01;  // 10 mm/s
    r.angular_speed = 1.0;
    r.arc_direction = dir;
    r.center_x = cx_mm / 1000.0;
    r.center_y = cy_mm / 1000.0;
    return r;
}

// Runs every appended segment and reports the worst radius error against the
// centre (mm) and the end position.
void run_all(Core &c, Fake &m, double cx, double cy, double &worst, uint64_t &t)
{
    worst = 0;
    unsigned guard = 0;
    while (guard++ < 20000) {
        const size_t before = m.appended.size();
        c.step(++t);
        for (size_t k = before; k < m.appended.size(); ++k) {
            // position after segment k
            (void)k;
        }
        const double r = std::hypot(m.pos[0] - cx, m.pos[1] - cy);
        if (m.appended.size() != before) worst = std::fmax(worst, std::fabs(r - 10.0));
        m.in_queue = 0;
        m.moving = false;
        if (c.find(1) != nullptr && OperationState::terminal(c.find(1)->state)) break;
    }
}

void arc_moves()
{
    uint64_t t = 0;
    double worst = 0;
    {   // quarter circle, counter-clockwise, (10,0) -> (0,10) about the origin
        Fake m;
        m.pos[0] = 10.0F;
        Core c(m);
        CHECK(c.submit_move(arc_req(0, 10, arc_counterclockwise, 0, 0), 1, 0) == Status::Ok);
        run_all(c, m, 0, 0, worst, t);
        CHECK(m.appended.size() >= 17);           // 0.01 mm chord error needs about 18 chords
        CHECK(worst < 0.011 && near(m.pos[0], 0.0, 1e-3) && near(m.pos[1], 10.0, 1e-3));
        CHECK(c.find(1)->state == OperationState::State::Succeeded);
        // The duration follows the arc length (15.7 mm at 10 mm/s), not the chord.
        CHECK(near(m.rates[0], 10.0, 0.05));
    }
    {   // clockwise from (10,0) to (0,10) is three quarters of the circle
        Fake m;
        m.pos[0] = 10.0F;
        Core c(m);
        CHECK(c.submit_move(arc_req(0, 10, arc_clockwise, 0, 0), 1, 0) == Status::Ok);
        t = 0;
        run_all(c, m, 0, 0, worst, t);
        CHECK(m.appended.size() >= 50 && worst < 0.011 && near(m.pos[0], 0.0, 1e-3) && near(m.pos[1], 10.0, 1e-3));
    }
    {   // start equal to end: a full circle
        Fake m;
        m.pos[0] = 10.0F;
        Core c(m);
        CHECK(c.submit_move(arc_req(10, 0, arc_counterclockwise, 0, 0), 1, 0) == Status::Ok);
        t = 0;
        run_all(c, m, 0, 0, worst, t);
        CHECK(m.appended.size() >= 70 && worst < 0.011 && near(m.pos[0], 10.0, 1e-3) && near(m.pos[1], 0.0, 1e-3));
    }
    {   // helix: z rises linearly with the angle
        Fake m;
        m.pos[0] = 10.0F;
        Core c(m);
        MoveRequest r = arc_req(0, 10, arc_counterclockwise, 0, 0);
        r.targets[2] = {2, 0.002};
        r.count = 3;
        CHECK(c.submit_move(r, 1, 0) == Status::Ok);
        t = 0;
        run_all(c, m, 0, 0, worst, t);
        CHECK(near(m.pos[2], 2.0, 1e-3) && worst < 0.011);
    }
    {   // refused before anything is appended
        Fake m;
        m.pos[0] = 10.0F;
        Core c(m);
        CHECK(c.submit_move(arc_req(0, 12, arc_counterclockwise, 0, 0), 1, 0) == Status::Invalid);  // radii 10 and 12
        CHECK(c.submit_move(arc_req(0, 10, 3, 0, 0), 2, 0) == Status::Invalid);                     // bad direction
        MoveRequest r = arc_req(0, 10, arc_counterclockwise, 0, 0);
        r.count = 1;  // y missing
        CHECK(c.submit_move(r, 3, 0) == Status::Invalid);
        r = arc_req(0, 10, arc_counterclockwise, std::nan(""), 0);
        CHECK(c.submit_move(r, 4, 0) == Status::Invalid);
        m.pos[0] = 0.0F;  // start on the centre: no radius
        CHECK(c.submit_move(arc_req(0, 10, arc_counterclockwise, 0, 0), 5, 0) == Status::Invalid);
        m.pos[0] = 10.0F;
        // Speed over an axis limit (500 mm/s) along the arc is refused as for a line.
        r = arc_req(0, 10, arc_counterclockwise, 0, 0);
        r.linear_speed = 0.6;
        CHECK(c.submit_move(r, 6, 0) == Status::Invalid);
        CHECK(m.appended.empty() && !c.busy());
    }
}

void set_position_rules()
{
    Fake m;
    Core c(m);
    PositionRequest r = position1(0, 0.010);  // 10 mm
    r.targets[1] = {3, 3.14159265358979 / 2};  // A, 90 degrees
    r.count = 2;
    CHECK(c.set_position(r) == Status::Ok);
    CHECK(m.set_positions == 2 && near(m.pos[0], 10.0) && near(m.pos[3], 90.0, 1e-3));
    CHECK(m.appended.empty() && m.homed == 0);  // no motion, nothing marked homed
    PositionRequest bad = position1(4, 0.0);    // axis 4 is not present
    CHECK(c.set_position(bad) == Status::Invalid);
    bad = position1(0, std::nan(""));
    CHECK(c.set_position(bad) == Status::Invalid);
    bad = position1(0, 1.0e6);                  // 1e9 mm: absurd
    CHECK(c.set_position(bad) == Status::Invalid);
    bad = position1(0, 0.0);
    bad.targets[1] = {0, 0.0};                  // axis listed twice
    bad.count = 2;
    CHECK(c.set_position(bad) == Status::Invalid);
    CHECK(c.set_position(PositionRequest{}) == Status::Invalid);  // no target
    CHECK(m.set_positions == 2);  // refusals change nothing
    m.axes[1] = {true, false, 500.0F, 0.0F, 100.0F};  // travel 0 to 100 mm
    CHECK(c.set_position(position1(1, 0.150)) == Status::Invalid);
    CHECK(c.set_position(position1(1, 0.050)) == Status::Ok);
    CHECK(c.submit_move(move1(0, 0.020), 5, 0) == Status::Ok);
    CHECK(c.set_position(position1(0, 0.0)) == Status::Busy);  // a live operation
    c.step(1);
    m.run_all();
    c.step(2);
    CHECK(c.set_position(position1(0, 0.0)) == Status::Ok);    // idle again
    m.moving = true;
    CHECK(c.set_position(position1(0, 0.0)) == Status::Busy);  // planner not idle
    m.moving = false;
    m.halt = true;
    CHECK(c.set_position(position1(0, 0.0)) == Status::Faulted);
}

int main()
{
    move_si_and_modal_isolation();
    kinematics_cartesian_corexy_nonlinear();
    partial_axes_unique_targets();
    home_per_axis_failure();
    append_partial_failure_safe_cancel();
    last_step_fence();
    hold_decelerate_resume();
    stop_discards_owned_queue();
    old_cancel_other_op_denied();
    feed_override_bounds_and_halt();
    set_position_rules();
    arc_moves();
    if (failures) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::puts("motion core: all cases passed");
    return 0;
}
