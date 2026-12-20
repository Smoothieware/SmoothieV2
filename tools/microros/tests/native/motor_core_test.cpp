// T08 motor core cases against a fake pair of driver families.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "MotorCore.h"

using namespace MotorCore;

namespace {
int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); ++failures; } } while (0)

struct Fake : Hardware {
    MotorInfo m[max_motors]{};
    bool is_moving = false, has_power = true;
    bool en[max_motors]{};
    uint32_t ma[max_motors]{};
    int ms[max_motors]{};
    float scale[max_motors]{};
    int writes = 0;
    int fail_microsteps_on = -1;  // this driver keeps its old value (failed SPI write)
    int option_writes = 0;
    uint8_t last_code = 0, last_value = 0;
    bool option_ok = true;

    explicit Fake(Driver d)
    {
        const uint32_t limit = d == Driver::Tmc2590 ? 4400 : 2800;
        for (unsigned i = 0; i < 4; ++i) {
            m[i] = {true, d, limit, -1, false};
            ms[i] = 32;
            ma[i] = 1000;
            scale[i] = 1.0F;
        }
        m[1].slave = 3;  // beta drives delta
        m[3].is_slave = true;
        m[2].driver = Driver::None;  // gamma: plain step/dir, enable pin only
        m[2].max_ma = 0;
        ms[2] = -1;
    }
    const MotorInfo &info(unsigned i) const override { return m[i]; }
    bool moving() const override { return is_moving; }
    bool power() const override { return has_power; }
    void write_enable(unsigned i, bool on) override
    {
        ++writes;
        en[i] = on;
        if (m[i].slave >= 0) en[m[i].slave] = on;
    }
    bool enabled(unsigned i) const override { return en[i]; }
    void write_current(unsigned i, uint32_t v) override { ++writes; ma[i] = v; }
    uint32_t commanded_ma(unsigned i) const override { return ma[i]; }
    void write_microsteps(unsigned i, uint16_t v) override
    {
        ++writes;
        if (static_cast<int>(i) != fail_microsteps_on) ms[i] = v;
    }
    int read_microsteps(unsigned i) const override { return ms[i]; }
    void rescale_steps(unsigned i, float f) override { scale[i] *= f; }
    bool write_option(unsigned, uint8_t code, uint8_t value) override
    {
        ++option_writes;
        last_code = code;
        last_value = value;
        return option_ok;
    }
};

Request req(uint8_t motor, uint8_t op) { return Request{motor, op, false, 0.0, 0, 0, -1, 0}; }

void current_bounds_units(Driver d)
{
    Fake hw(d);
    Core core(hw);
    Request r = req(0, set_current);
    r.current_a = 1.25;  // amperes in, milliamperes to the driver
    CHECK(core.apply(r) == Status::Ok);
    CHECK(hw.ma[0] == 1250);
    CHECK(std::fabs(core.state(0).current_a - 1.25F) < 1e-6F && core.state(0).current_known);
    const int before = hw.writes;
    const double bads[] = {0.0, -1.0, static_cast<double>(NAN), static_cast<double>(INFINITY),
                           hw.m[0].max_ma / 1000.0 + 0.001};
    for (double bad : bads) {
        r.current_a = bad;
        CHECK(core.apply(r) == Status::Invalid);
    }
    r.current_a = hw.m[0].max_ma / 1000.0;  // the configured limit itself is allowed
    CHECK(core.apply(r) == Status::Ok && hw.ma[0] == hw.m[0].max_ma);
    CHECK(hw.writes == before + 1);
    // Master and slave both receive it, each checked against its own limit first.
    hw.m[3].max_ma = 900;
    r = req(1, set_current);
    r.current_a = 1.0;
    const int w = hw.writes;
    CHECK(core.apply(r) == Status::Invalid && hw.writes == w && hw.ma[1] == 1000 && hw.ma[3] == 1000);
    r.current_a = 0.8;
    CHECK(core.apply(r) == Status::Ok && hw.ma[1] == 800 && hw.ma[3] == 800);
    // A slave is changed through its master; no driver means no current control.
    CHECK(core.apply(req(3, set_current)) == Status::Conflict);
    r = req(2, set_current);
    r.current_a = 0.5;
    CHECK(core.apply(r) == Status::Unsupported);
    CHECK(core.apply(req(5, set_current)) == Status::NotConfigured);
}

void microsteps_idle_calibration(Driver d)
{
    Fake hw(d);
    Core core(hw);
    Request r = req(0, set_microsteps);
    r.microsteps = 16;
    hw.is_moving = true;
    CHECK(core.apply(r) == Status::Busy && hw.ms[0] == 32 && hw.writes == 0);
    Request c = req(0, set_current);
    c.current_a = 1.0;
    CHECK(core.apply(c) == Status::Busy && hw.writes == 0);
    hw.is_moving = false;
    // Exact powers of two only: a driver would round 24 down silently.
    for (uint16_t bad : {0, 3, 24, 512}) {
        r.microsteps = bad;
        CHECK(core.apply(r) == Status::Invalid);
    }
    CHECK(hw.writes == 0);
    r.microsteps = 16;
    CHECK(core.apply(r) == Status::Ok && hw.ms[0] == 16);
    CHECK(std::fabs(hw.scale[0] - 0.5F) < 1e-6F);  // steps/mm follows: mm positions unchanged
    CHECK(core.state(0).microsteps_known && core.state(0).microsteps == 16);
    // Coupled pair: both drivers move together, the master's steps/mm follows.
    r = req(1, set_microsteps);
    r.microsteps = 64;
    CHECK(core.apply(r) == Status::Ok && hw.ms[1] == 64 && hw.ms[3] == 64 && std::fabs(hw.scale[1] - 2.0F) < 1e-6F);
}

void partial_write_restores(Driver d)
{
    Fake hw(d);
    Core core(hw);
    hw.fail_microsteps_on = 3;  // the slave refuses the change
    Request r = req(1, set_microsteps);
    r.microsteps = 8;
    CHECK(core.apply(r) == Status::IoError);
    CHECK(hw.ms[1] == 32 && hw.ms[3] == 32);  // master restored, pair consistent
    CHECK(std::fabs(hw.scale[1] - 1.0F) < 1e-6F);
}

void unsupported_option(Driver d)
{
    Fake hw(d);
    Core core(hw);
    Request r = req(0, set_options);
    CHECK(core.apply(r) == Status::Invalid);  // no option
    r.option_count = 1;
    CHECK(core.apply(r) == Status::Invalid && hw.option_writes == 0);  // unknown name (option -1)
    r.option = static_cast<int8_t>(option_slot("step_interpolation"));
    CHECK(r.option == 2 && option_slot("cool_step") == 3 && option_slot("m911") == -1 && option_slot(nullptr) == -1);
    r.value = 2;
    CHECK(core.apply(r) == Status::Invalid && hw.option_writes == 0);  // booleans only
    r.value = 1;
    r.option_count = 2;
    CHECK(core.apply(r) == Status::Invalid && hw.option_writes == 0);  // one option per request
    r.option_count = 1;
    CHECK(core.apply(r) == Status::Ok && hw.option_writes == 1 && hw.last_code == 4 && hw.last_value == 1);
    hw.is_moving = true;
    CHECK(core.apply(r) == Status::Busy && hw.option_writes == 1);
    hw.is_moving = false;
    hw.option_ok = false;
    CHECK(core.apply(r) == Status::IoError);
    Request g = r;
    g.motor = 2;  // gamma has no TMC driver
    CHECK(core.apply(g) == Status::Unsupported);
    g.motor = 3;  // delta follows beta
    CHECK(core.apply(g) == Status::Conflict);
    CHECK(core.apply(req(0, 9)) == Status::Invalid);
}

void missing_readback_not_zero(Driver d)
{
    Fake hw(d);
    Core core(hw);
    const State s = core.state(2);  // no driver: nothing read back
    CHECK(!s.driver && !s.microsteps_known && !s.current_known);
    hw.ms[0] = -1;  // driver present, readback unavailable
    CHECK(!core.state(0).microsteps_known);
    CHECK(core.state(0).driver && core.state(0).current_known);
}

void shared_slave_enable(Driver d)
{
    Fake hw(d);
    Core core(hw);
    Request r = req(1, enable);
    r.enabled = true;
    CHECK(core.apply(r) == Status::Ok && hw.en[1] && hw.en[3]);
    CHECK(core.state(3).enabled);
    r.enabled = false;
    hw.is_moving = true;  // never cut the drivers under a running move
    CHECK(core.apply(r) == Status::Busy && hw.en[1]);
    hw.is_moving = false;
    CHECK(core.apply(r) == Status::Ok && !hw.en[1] && !hw.en[3]);
    r = req(3, enable);
    r.enabled = true;
    CHECK(core.apply(r) == Status::Conflict);
}

void power_absent_fault(Driver d)
{
    Fake hw(d);
    Core core(hw);
    hw.has_power = false;
    Request r = req(0, enable);
    r.enabled = true;
    CHECK(core.apply(r) == Status::Faulted && hw.writes == 0 && !hw.en[0]);
    CHECK(!core.state(0).power);
    r.enabled = false;  // disabling is always allowed
    CHECK(core.apply(r) == Status::Ok);
}
}  // namespace

int main()
{
    for (Driver d : {Driver::Tmc2660, Driver::Tmc2590}) {
        current_bounds_units(d);
        microsteps_idle_calibration(d);
        partial_write_restores(d);
        unsupported_option(d);
        missing_readback_not_zero(d);
        shared_slave_enable(d);
        power_absent_fault(d);
    }
    std::printf("%s motor core cases\n", failures ? "FAILED" : "passed");
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
