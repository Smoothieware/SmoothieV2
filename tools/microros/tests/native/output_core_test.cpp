// T11: output writes, kinds, bounds, local-rule ownership (native, fake hardware).
#include <cmath>
#include <cstdio>

#include "OutputCore.h"

namespace {
int failures = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c);      \
            ++failures;                                                  \
        }                                                                \
    } while (0)

using OutputCore::Kind;
using OutputCore::Status;

struct Fake final : OutputCore::Hardware {
    OutputCore::Info inf[4] = {
        {true, Kind::Digital, false, false, false, 0.0F, 1.0F},  // 0 digital
        {true, Kind::Pwm, false, false, false, 0.0F, 0.8F},      // 1 PWM, ON = 80 %
        {true, Kind::Pwm, true, false, true, 1.0F, 1.0F},        // 2 rule-owned fan
        {false, Kind::None, false, false, false, 0.0F, 0.0F},    // 3 absent
    };
    bool on[4] = {}, halt = false;
    float power[4] = {};
    int writes = 0;
    const OutputCore::Info &info(unsigned i) const override { return inf[i < 4 ? i : 3]; }
    bool halted() const override { return halt; }
    void write(unsigned i, bool o, float p) override { on[i] = o; power[i] = p; ++writes; }
    bool commanded(unsigned i, float &p) const override { p = power[i]; return on[i]; }
};

OutputCore::Request req(uint8_t op, uint8_t out, bool d, double p) { return {op, out, d, p}; }

void digital_writes()
{
    Fake f;
    OutputCore::Core c(f);
    CHECK(c.apply(req(OutputCore::set_digital, 0, true, 0)) == Status::Ok && f.on[0] && f.power[0] == 1.0F);
    CHECK(c.owner(0) == OutputCore::owner_ros);
    CHECK(c.apply(req(OutputCore::set_digital, 0, false, 0)) == Status::Ok && !f.on[0] && f.power[0] == 0.0F);
    // A digital output takes no power: wrong kind.
    CHECK(c.apply(req(OutputCore::set_power, 0, false, 1.0)) == Status::Unsupported);
    // Changed locally after the ROS write: no longer ROS-owned.
    f.on[0] = true;
    f.power[0] = 1.0F;
    CHECK(c.owner(0) == OutputCore::owner_local);
}

void pwm_bounds_and_off()
{
    Fake f;
    OutputCore::Core c(f);
    CHECK(c.apply(req(OutputCore::set_power, 1, false, 0.25)) == Status::Ok && f.on[1] && f.power[1] == 0.25F);
    CHECK(c.apply(req(OutputCore::set_power, 1, false, 1.0)) == Status::Ok && f.power[1] == 1.0F);
    // OFF is zero physical output, also on PWM.
    CHECK(c.apply(req(OutputCore::set_power, 1, false, 0.0)) == Status::Ok && !f.on[1] && f.power[1] == 0.0F);
    CHECK(c.apply(req(OutputCore::set_digital, 1, true, 0)) == Status::Ok && f.on[1] && f.power[1] == 0.8F);
    CHECK(c.apply(req(OutputCore::set_digital, 1, false, 0)) == Status::Ok && !f.on[1] && f.power[1] == 0.0F);
    const int before = f.writes;
    CHECK(c.apply(req(OutputCore::set_power, 1, false, -0.01)) == Status::Invalid);
    CHECK(c.apply(req(OutputCore::set_power, 1, false, 1.01)) == Status::Invalid);
    CHECK(c.apply(req(OutputCore::set_power, 1, false, NAN)) == Status::Invalid);
    CHECK(c.apply(req(OutputCore::set_power, 1, false, INFINITY)) == Status::Invalid);
    CHECK(c.apply(req(9, 1, false, 0.5)) == Status::Invalid);
    CHECK(f.writes == before);
}

void ownership_absent_and_halt()
{
    Fake f;
    OutputCore::Core c(f);
    // A temperature switch owns output 2: ROS cannot override required cooling.
    CHECK(c.apply(req(OutputCore::set_digital, 2, false, 0)) == Status::Conflict && f.writes == 0);
    CHECK(c.owner(2) == OutputCore::owner_rule);
    CHECK(c.apply(req(OutputCore::set_digital, 3, true, 0)) == Status::NotConfigured);
    CHECK(c.apply(req(OutputCore::set_digital, 15, true, 0)) == Status::NotConfigured);
    CHECK(c.apply(req(OutputCore::set_digital, 16, true, 0)) == Status::NotConfigured);
    CHECK(c.owner(1) == OutputCore::owner_local);  // never written by ROS
    f.halt = true;  // halted: outputs hold their safe state until M999
    CHECK(c.apply(req(OutputCore::set_digital, 0, true, 0)) == Status::Faulted && f.writes == 0);
}

void hal_shared_pins()
{
    // Adc3.cpp adcpinlut, Spi.cpp SPI1x/SPI2x, Uart.cpp USART1x/USART2x
    // (every board variant): their drivers ignore allocate_hal_pin's result.
    CHECK(OutputCore::hal_shared_pin('C', 0) && OutputCore::hal_shared_pin('F', 10) &&
          OutputCore::hal_shared_pin('H', 5));
    CHECK(OutputCore::hal_shared_pin('A', 5) && OutputCore::hal_shared_pin('B', 15) &&
          OutputCore::hal_shared_pin('E', 12) && OutputCore::hal_shared_pin('E', 6));
    CHECK(OutputCore::hal_shared_pin('D', 8) && OutputCore::hal_shared_pin('B', 11) &&
          OutputCore::hal_shared_pin('B', 9) && OutputCore::hal_shared_pin('H', 14));
    CHECK(!OutputCore::hal_shared_pin('E', 3) && !OutputCore::hal_shared_pin('A', 0) &&
          !OutputCore::hal_shared_pin('C', 1) && !OutputCore::hal_shared_pin('x', 0));
}
}  // namespace

int main()
{
    digital_writes();
    pwm_bounds_and_off();
    ownership_absent_and_halt();
    hal_shared_pins();
    std::printf("output core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
