#pragma once

#include <cstddef>
#include <cstdint>

#include "CommandContracts.h"
#include "MotionCore.h"
#include "OperationState.h"

// Pure core of the ROS heater service (T09): literal targets, OFF, tracked
// waits and autotune over a hardware interface (HeaterBinding on the board).
// Operations use the shared record (MotionCore::Op): family HeaterWait or
// HeaterAutotune, `axes` holds the heater index. Command context only.
namespace HeaterCore {
using SmoothieCommand::Status;

constexpr unsigned max_heaters = 8;
constexpr unsigned op_capacity = 8;
// HeaterControl.operation values (HeaterControl.srv).
constexpr uint8_t set_target = 1, off = 2, wait = 3, autotune = 4, set_pid = 5;
// SET_PID gains are M301 P, I and D: finite, 0 to this bound, not all zero.
constexpr double max_pid_gain = 10000.0;
// At or below this, TemperatureControl skips its sensor range check
// (thermistor_read_tick), so a ROS target must be above it.
constexpr double min_target_celsius = 2.0;
constexpr uint32_t max_timeout_ms = 3600000;  // one hour
constexpr uint8_t default_tune_cycles = 8, min_tune_cycles = 8, max_tune_cycles = 20;
constexpr uint32_t min_timeout_ms = 1000, max_dwell_ms = 60000;

struct Info {
    bool present;
    bool readonly;  // a sensor without a heater
    float min_c, max_c;
};
struct Gains {
    float p, i, d;
};
// Unresolved: ran out of cycles without settling; Timeout: ran out of time.
enum class TuneEnd : uint8_t { Completed, Cancelled, Halted, SensorFault, Unresolved, Timeout };

class Hardware {
public:
    virtual const Info &info(unsigned i) const = 0;
    virtual float temperature(unsigned i) const = 0;  // last reading; non-finite: sensor fault
    virtual float target(unsigned i) const = 0;       // <= 0: off
    virtual void write_target(unsigned i, float celsius) = 0;  // literal, already validated
    virtual void write_off(unsigned i) = 0;
    virtual bool halted() const = 0;
    virtual Gains gains(unsigned i) const = 0;
    virtual void write_gains(unsigned i, const Gains &g) = 0;
    // The same gains in M301 units (P, I, D), as a console shows and sets them.
    virtual Gains pid(unsigned i) const = 0;
    virtual void write_pid(unsigned i, const Gains &g) = 0;
    // Blocks until the tune ends; polls `cancel` at each step.
    virtual TuneEnd tune(unsigned i, float target, unsigned cycles, uint32_t timeout_ms, const volatile bool &cancel) = 0;

protected:
    ~Hardware() = default;
};

struct Request {
    uint8_t heater;
    uint8_t operation;
    double target_c;
    double tolerance_c;
    uint32_t dwell_ms;
    uint32_t timeout_ms;
    uint8_t cycles;  // autotune; 0: default
    double kp, ki, kd;  // set_pid, M301 units
};

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    // WAIT and AUTOTUNE take an id from next_op and report it in op_id.
    // AUTOTUNE is only accepted here: the next step() runs it (blocking).
    Status apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    // Waits: band, dwell, timeout, fault, conflict, halt; then runs an
    // accepted tune until it ends (not from a nested, renewals-only pass).
    void step(uint64_t now_ms);
    Status cancel(uint64_t op_id, uint64_t now_ms);
    const MotionCore::Op *find(uint64_t op_id) const;
    const MotionCore::Op *history() const { return ops_; }  // op_capacity entries
    bool tuning(unsigned heater) const;  // an accepted or running tune drives it
    // ROS work on the heaters: a ROS-set target still on, or a live wait or
    // tune. While true, losing the ROS lease halts the machine.
    bool active() const;

private:
    struct Wait {
        float target;
        float tolerance;
        uint32_t dwell_ms, timeout_ms;
        uint64_t band_since;
        bool in_band;
    };
    MotionCore::Op &record(uint64_t id, MotionCore::Family f, unsigned heater, uint64_t now_ms);
    MotionCore::Op *slot(uint64_t op_id);
    void end(MotionCore::Op &op, OperationState::Event e, Status result, uint64_t now_ms);
    void end_waits(unsigned heater, Status result, uint64_t now_ms);
    void run_tune(uint64_t now_ms);

    Hardware &hw_;
    MotionCore::Op ops_[op_capacity]{};
    Wait waits_[op_capacity]{};
    unsigned next_slot_{0};
    volatile bool tune_cancel_{false};
    uint8_t ros_heat_{0};  // heaters whose target a ROS client set (bit per heater)
    uint64_t tuning_{0};  // accepted or running tune
    float tune_target_{0};
    uint8_t tune_cycles_{0};
    uint32_t tune_timeout_ms_{0};
};
}  // namespace HeaterCore
