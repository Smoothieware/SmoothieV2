#pragma once

#include <cstdint>

#include "CommandContracts.h"

// ROS outputs (T11), free of firmware types so it is tested natively.
// outputs/control writes a configured output switch through the Hardware
// binding: a boolean for a digital output, a normalized power for a PWM one.
// Outputs owned by a local rule (temperature switch) refuse ROS writes.
namespace OutputCore {
using SmoothieCommand::Status;

constexpr unsigned max_outputs = 16;
constexpr uint8_t set_digital = 1, set_power = 2;  // OutputControl.operation
// OutputState.owner_class
constexpr uint8_t owner_unknown = 0, owner_ros = 1, owner_local = 2, owner_rule = 3;

enum class Kind : uint8_t { None = 0, Digital = 1, Pwm = 2 };  // OutputState.kind

struct Info {
    bool present;
    Kind kind;
    bool rule_owned;     // a temperature switch drives it
    bool keeps_on_halt;  // ignore_on_halt: no safe state is applied
    bool safe_digital;   // state applied on halt
    float safe_power;    // 0..1, applied on halt
    float on_power;      // 0..1, the configured ON value
};

struct Request {
    uint8_t operation;
    uint8_t output;
    bool digital;
    double power;
};

struct Hardware {
    virtual const Info &info(unsigned i) const = 0;
    virtual bool halted() const = 0;
    // Drives the output; power is 0..1 (digital: 0 or 1).
    virtual void write(unsigned i, bool on, float power) = 0;
    virtual bool commanded(unsigned i, float &power) const = 0;  // on/off and power now
protected:
    ~Hardware() = default;
};

// A pin that a HAL driver may claim without checking ownership: the ADC3
// channel pins (Adc3.cpp adcpinlut), SPI1/SPI2 (Spi.cpp) and USART1/USART2
// (Uart.cpp), every board variant. ROS gpio refuses these (fail closed);
// port is 'A'..'K', pin 0..15.
bool hal_shared_pin(char port, uint8_t pin);

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    Status apply(const Request &r);
    // OWNER: ROS while the output still holds what ROS last wrote.
    uint8_t owner(unsigned i) const;

private:
    Hardware &hw_;
    bool ros_written_[max_outputs]{};
    bool ros_on_[max_outputs]{};
    float ros_power_[max_outputs]{};
};
}  // namespace OutputCore
