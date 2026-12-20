#pragma once

#include <cstddef>
#include <cstdint>

#include "MotorCore.h"

// Pure part of the periodic state topics (no ROS, no RTOS): page split,
// per-topic rate schedule, staleness and the motor state row. The ROS task
// copies rows into the generated message storage (RosTopicPublisher).
namespace TopicCore {

// Pages needed for `total` entries at `per_page` per page. An empty set
// still gets one page, so readers see total = 0. per_page 0: not paged here.
uint16_t page_count(uint16_t total, uint8_t per_page);
// First entry and entry count of page `page`; false if the page is past the end.
bool page_range(uint16_t page, uint8_t per_page, uint16_t total, uint16_t &first, uint16_t &count);

// A sample older than three publish periods is marked stale.
bool stale(uint64_t sample_ms, uint64_t now_ms, uint8_t rate_hz);

// Rate scheduler: due() is true at most once per period per topic; after a
// gap it fires once, without a burst of missed periods.
class Schedule {
public:
    static constexpr size_t capacity = 16;
    bool due(size_t topic, uint8_t rate_hz, uint64_t now_ms);
    void reset();

private:
    uint64_t next_[capacity]{};
    bool started_[capacity]{};
};

// MotorState.axis_kind values (documentation/micro-ros/motors.md).
constexpr uint8_t axis_unknown = 0, axis_linear = 1, axis_rotary = 2, axis_extruder = 3;

// One motor as sampled on the command thread.
struct MotorSample {
    bool present;
    bool is_slave;
    MotorCore::Driver driver;
    MotorCore::State state;
    bool moving;
    int32_t step_position;
    uint32_t faults;  // MotorCore::fault_* bits
};
struct MotorSnapshot {
    uint64_t sequence;      // 0: never sampled
    uint64_t monotonic_ms;
    MotorSample motors[MotorCore::max_motors];
};

struct MotorRow {
    bool enabled_command, readback_valid, enabled_readback;
    double current_command_amperes, current_readback_amperes;
    bool current_readback_valid;
    uint16_t microsteps_command, microsteps_readback;
    bool microsteps_readback_valid;
    bool moving;
    double step_position;
    const char *position_unit;
    uint8_t axis_kind;
    const char *driver_type;
    uint32_t fault_flags;
    bool slave;
};
// Fills `row` from a sample; parent family and id come from the registry.
// False for an absent motor.
bool motor_row(const MotorSample &m, const char *parent_family, const char *parent, MotorRow &row);
// TemperatureState.controller_state and tune_state (documentation/micro-ros/topics.md).
constexpr uint8_t controller_off = 0, controller_regulating = 1, controller_tuning = 2;
constexpr uint8_t tune_idle = 0, tune_running = 1;

// One temperature channel as sampled on the command thread.
struct TemperatureSample {
    bool present;
    bool readonly;
    bool tuning;
    uint8_t runaway;    // TemperatureControl runaway state
    float temperature;  // non-finite: no valid reading
    float target;       // <= 0: off
    float output;       // heater duty, 0..1
    float min_c, max_c;
    float kp, ki, kd;   // PID gains in M301 units
};
constexpr unsigned max_temperatures = 8;
struct TemperatureSnapshot {
    uint64_t sequence;  // 0: never sampled
    uint64_t monotonic_ms;
    TemperatureSample channels[max_temperatures];
};
struct TemperatureRow {
    bool sample_valid;
    uint16_t sensor_fault;  // 1: no valid reading
    double temperature, target_celsius, output_fraction, min_celsius, max_celsius;
    bool heater_present, read_only;
    uint8_t controller_state, runaway_state, tune_state;
    float kp, ki, kd;
};
// False for an absent channel.
bool temperature_row(const TemperatureSample &s, TemperatureRow &row);

// InputState.role (InputState.msg).
constexpr uint8_t role_unknown = 0, role_endstop = 1, role_probe = 2, role_filament = 3, role_button = 4;
// One digital input as sampled on the command thread.
struct InputSample {
    bool present;
    bool active;    // logical state, after the configured inversion ("!")
    bool inverted;  // configured "!": active when the line is low
    uint8_t role;
    uint32_t debounce_ms;
    uint32_t encoder_count;  // filament encoder pulses (wrapping), when valid
    uint32_t event_count;    // activations seen at the sample rate (wrapping), when valid
    bool encoder_count_valid;
    bool event_count_valid;
};
constexpr unsigned max_inputs = 24;
struct InputSnapshot {
    uint64_t sequence;  // 0: never sampled
    uint64_t monotonic_ms;
    InputSample inputs[max_inputs];
};
struct InputRow {
    bool raw, active, active_high, valid;
    uint32_t debounce_ms;
    uint8_t role;
    uint32_t encoder_count;
    bool encoder_count_valid;
    uint32_t event_count;
    bool event_count_valid;
};
// False for an absent input.
bool input_row(const InputSample &s, InputRow &row);

// VoltageState.power_state (documented in topics.md).
constexpr uint8_t power_unknown = 0, power_off = 1, power_on = 2;
constexpr float motor_supply_min_volts = 6.0F;  // Robot::periodic_checks
struct VoltageSample {
    bool present;
    bool motor_supply;  // the "vmotor" monitor
    float volts;        // scaled by the configured divider; inf: read failed
};
constexpr unsigned max_voltages = 8;
struct VoltageSnapshot {
    uint64_t sequence;
    uint64_t monotonic_ms;
    VoltageSample channels[max_voltages];
};
struct VoltageRow {
    bool valid, undervoltage;
    float volts;
    uint8_t power_state;
};
bool voltage_row(const VoltageSample &s, VoltageRow &row);

// One output switch as sampled on the command thread (outputs/state).
struct OutputSample {
    bool present, rule_owned, on, safe_digital;
    uint8_t kind, owner;  // OutputCore::Kind, OutputCore owner_*
    float power, safe_power;
};
constexpr unsigned max_outputs = 16;
struct OutputSnapshot {
    uint64_t sequence;
    uint64_t monotonic_ms;
    OutputSample outputs[max_outputs];
};

// tools/state (T12): slots 0-3 extruders, then laser, lathe, ELS.
// kind is ToolCore::Target (1 extruder, 2 laser, 3 lathe, 4 ELS).
struct ToolSample {
    bool present, selected, retracted, feedback_valid;
    uint8_t kind;
    float power, factor, feedback;  // power 0..1 (laser), factor (extruder), feedback (lathe rpm)
};
constexpr unsigned max_tools = 8;
constexpr unsigned tool_laser_slot = 4, tool_lathe_slot = 5, tool_els_slot = 6;
struct ToolSnapshot {
    uint64_t sequence;
    uint64_t monotonic_ms;
    ToolSample tools[max_tools];
};
}  // namespace TopicCore
