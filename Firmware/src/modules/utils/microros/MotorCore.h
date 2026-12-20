#pragma once

#include <cstdint>

#include "CommandContracts.h"

// Pure core of the ROS motor-control service (T08). It checks a request
// against every driver it touches (a master and its slave) before any write,
// refuses current and microstep changes while the machine moves, and reports
// what it applied. The firmware side is MotorBinding; tests use a fake.
namespace MotorCore {
using SmoothieCommand::Status;

constexpr unsigned max_motors = 6;  // alpha..zeta actuator keys
constexpr uint8_t enable = 1, set_current = 2, set_microsteps = 3, set_options = 4;

enum class Driver : uint8_t { None, Tmc2660, Tmc2590 };

// motors/state fault_flags: the TMC2660/TMC2590 status bits of the driver's
// last periodic readback (no extra SPI traffic). Same order as the .msg docs.
constexpr uint32_t fault_stall = 1u << 0, fault_over_temp_warning = 1u << 1, fault_over_temp_shutdown = 1u << 2,
                   fault_short_a = 1u << 3, fault_short_b = 1u << 4, fault_open_a = 1u << 5, fault_open_b = 1u << 6;

// SET_OPTIONS allowlist: boolean chopper options of the TMC2660 and TMC2590,
// each the legacy `M911.3 P<motor> S<code> Z<0|1>`. One option per request.
constexpr unsigned option_total = 5;
constexpr const char *option_names[option_total] = {"random_off_time", "double_edge", "step_interpolation", "cool_step",
                                                    "passive_fast_decay"};
constexpr uint8_t option_codes[option_total] = {2, 3, 4, 5, 6};  // the S word of M911.3
int option_slot(const char *name);  // index into the tables above, or -1

struct MotorInfo {
    bool present;
    Driver driver;
    uint32_t max_ma;   // configured driver current limit (mA)
    int8_t slave;      // index of the slave this master drives, or -1
    bool is_slave;     // driven by another motor; changed through its master
};

class Hardware {
public:
    virtual ~Hardware() = default;
    virtual const MotorInfo &info(unsigned i) const = 0;
    virtual bool moving() const = 0;                     // planner not idle
    virtual bool power() const = 0;                      // motor supply present
    virtual void write_enable(unsigned i, bool on) = 0;  // master and its slave
    virtual bool enabled(unsigned i) const = 0;
    virtual void write_current(unsigned i, uint32_t ma) = 0;  // one driver only
    virtual uint32_t commanded_ma(unsigned i) const = 0;
    virtual void write_microsteps(unsigned i, uint16_t microsteps) = 0;  // one driver only
    virtual int read_microsteps(unsigned i) const = 0;   // < 0: no readback
    virtual void rescale_steps(unsigned i, float factor) = 0;  // steps/mm, position kept
    // M911.3 S<code> Z<value> on the master and its slave; false: not accepted.
    virtual bool write_option(unsigned, uint8_t, uint8_t) { return false; }
    virtual uint32_t driver_faults(unsigned) const { return 0; }  // fault_* bits, 0 without a driver
};

struct Request {
    uint8_t motor;
    uint8_t operation;
    bool enabled;
    double current_a;
    uint16_t microsteps;
    uint8_t option_count;
    int8_t option;  // SET_OPTIONS: slot of the named option, -1 unknown or unusable
    uint8_t value;  // SET_OPTIONS: 0 or 1
};

struct State {
    bool driver;
    bool enabled;
    bool power;
    bool current_known;
    float current_a;
    bool microsteps_known;  // false: no readback, never reported as 0
    uint16_t microsteps;
};

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    Status apply(const Request &r);
    State state(unsigned motor) const;

private:
    Hardware &hw_;
};
}  // namespace MotorCore
