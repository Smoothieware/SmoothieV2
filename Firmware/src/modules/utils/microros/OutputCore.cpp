#include "OutputCore.h"

#include <cmath>

namespace OutputCore {

bool hal_shared_pin(char port, uint8_t pin)
{
    static const struct {
        char port;
        uint8_t pin;
    } shared[] = {
        {'C', 0}, {'F', 10}, {'F', 8}, {'F', 6}, {'F', 4}, {'H', 5},  // Adc3.cpp:40-47
        {'A', 5}, {'A', 6}, {'B', 5},                                // Spi.cpp SPI1x
        {'B', 13}, {'B', 14}, {'B', 15}, {'E', 12}, {'E', 5}, {'E', 6},  // Spi.cpp SPI2x (both variants)
        {'D', 8}, {'B', 11},                                         // Uart.cpp USART1x
        {'B', 9}, {'B', 8}, {'H', 14},                               // Uart.cpp USART2x (both variants)
    };
    for (const auto &s : shared)
        if (s.port == port && s.pin == pin) return true;
    return false;
}

Status Core::apply(const Request &r)
{
    if (r.operation != set_digital && r.operation != set_power) return Status::Invalid;
    if (r.output >= max_outputs || !hw_.info(r.output).present) return Status::NotConfigured;
    const Info &info = hw_.info(r.output);
    if (info.rule_owned) return Status::Conflict;  // the local rule keeps required cooling
    bool on = false;
    float power = 0.0F;
    if (r.operation == set_digital) {
        on = r.digital;
        power = !on ? 0.0F : info.kind == Kind::Pwm ? info.on_power : 1.0F;
    } else {
        if (info.kind != Kind::Pwm) return Status::Unsupported;  // a digital output takes a boolean
        if (!std::isfinite(r.power) || r.power < 0.0 || r.power > 1.0) return Status::Invalid;
        power = static_cast<float>(r.power);
        on = power > 0.0F;
    }
    if (hw_.halted()) return Status::Faulted;  // safe states hold until the local reset
    hw_.write(r.output, on, power);
    ros_written_[r.output] = true;
    ros_on_[r.output] = on;
    ros_power_[r.output] = power;
    return Status::Ok;
}

uint8_t Core::owner(unsigned i) const
{
    if (i >= max_outputs || !hw_.info(i).present) return owner_unknown;
    if (hw_.info(i).rule_owned) return owner_rule;
    float power = 0.0F;
    const bool on = hw_.commanded(i, power);
    if (ros_written_[i] && on == ros_on_[i] && std::fabs(power - ros_power_[i]) < 0.001F) return owner_ros;
    return owner_local;
}
}  // namespace OutputCore
