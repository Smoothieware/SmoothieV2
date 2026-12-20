#include "TopicCore.h"

#include <cmath>

#include <cstring>

namespace TopicCore {
uint16_t page_count(uint16_t total, uint8_t per_page)
{
    if (per_page == 0) return 0;
    return total == 0 ? 1 : static_cast<uint16_t>((total + per_page - 1u) / per_page);
}

bool page_range(uint16_t page, uint8_t per_page, uint16_t total, uint16_t &first, uint16_t &count)
{
    if (page >= page_count(total, per_page)) return false;
    first = static_cast<uint16_t>(page * per_page);
    const unsigned left = total - first;
    count = static_cast<uint16_t>(left < per_page ? left : per_page);
    return true;
}

bool stale(uint64_t sample_ms, uint64_t now_ms, uint8_t rate_hz)
{
    if (sample_ms == 0) return true;
    if (rate_hz == 0 || now_ms <= sample_ms) return false;
    return now_ms - sample_ms > 3000u / rate_hz;
}

bool Schedule::due(size_t topic, uint8_t rate_hz, uint64_t now_ms)
{
    if (topic >= capacity || rate_hz == 0) return false;
    if (started_[topic] && now_ms < next_[topic]) return false;
    const uint64_t period = 1000u / rate_hz;
    // Next slot from the previous one; after a gap, restart from now.
    next_[topic] = started_[topic] && now_ms < next_[topic] + period ? next_[topic] + period : now_ms + period;
    started_[topic] = true;
    return true;
}

void Schedule::reset()
{
    for (size_t i = 0; i < capacity; ++i) started_[i] = false;
}

bool motor_row(const MotorSample &m, const char *parent_family, const char *parent, MotorRow &row)
{
    if (!m.present) return false;
    row = MotorRow{};
    // The enable output is commanded only; no driver reports it back.
    row.enabled_command = m.state.enabled;
    row.current_command_amperes = m.state.current_known ? m.state.current_a : 0.0;
    // Microsteps are read from the driver configuration: the command is the readback.
    row.microsteps_readback_valid = m.state.microsteps_known;
    row.microsteps_readback = m.state.microsteps_known ? m.state.microsteps : 0;
    row.microsteps_command = row.microsteps_readback;
    row.moving = m.moving;
    row.step_position = m.step_position;
    row.position_unit = "steps";
    row.driver_type = m.driver == MotorCore::Driver::Tmc2660   ? "tmc2660"
                      : m.driver == MotorCore::Driver::Tmc2590 ? "tmc2590"
                                                               : "step_dir";
    row.slave = m.is_slave;
    row.fault_flags = m.faults;
    row.axis_kind = axis_unknown;
    if (parent_family != nullptr && parent != nullptr) {
        if (std::strcmp(parent_family, "extruder") == 0) row.axis_kind = axis_extruder;
        else if (std::strcmp(parent_family, "axis") == 0)
            row.axis_kind = (std::strcmp(parent, "a") == 0 || std::strcmp(parent, "b") == 0 ||
                             std::strcmp(parent, "c") == 0) ? axis_rotary : axis_linear;
    }
    return true;
}
bool temperature_row(const TemperatureSample &s, TemperatureRow &row)
{
    row = TemperatureRow{};
    if (!s.present) return false;
    row.sample_valid = std::isfinite(s.temperature);
    row.sensor_fault = row.sample_valid ? 0 : 1;
    row.temperature = row.sample_valid ? s.temperature : 0.0;
    row.read_only = s.readonly;
    row.heater_present = !s.readonly;
    row.min_celsius = s.min_c;
    row.max_celsius = s.max_c;
    row.runaway_state = s.runaway;
    if (s.readonly) return true;  // no heater: no target, output, gains or controller
    row.kp = s.kp;
    row.ki = s.ki;
    row.kd = s.kd;
    const bool on = s.target > 0.0F;
    row.target_celsius = on ? s.target : 0.0;
    row.output_fraction = s.output < 0.0F ? 0.0 : s.output > 1.0F ? 1.0 : s.output;
    row.controller_state = s.tuning ? controller_tuning : on ? controller_regulating : controller_off;
    row.tune_state = s.tuning ? tune_running : tune_idle;
    return true;
}
bool input_row(const InputSample &s, InputRow &row)
{
    if (!s.present) return false;
    row.active = s.active;
    row.raw = s.active != s.inverted;  // electrical level
    row.active_high = !s.inverted;
    row.valid = true;
    row.debounce_ms = s.debounce_ms;
    row.role = s.role;
    row.encoder_count = s.encoder_count;
    row.encoder_count_valid = s.encoder_count_valid;
    row.event_count = s.event_count;
    row.event_count_valid = s.event_count_valid;
    return true;
}

bool voltage_row(const VoltageSample &s, VoltageRow &row)
{
    if (!s.present) return false;
    row.volts = s.volts;
    row.valid = std::isfinite(s.volts);
    row.undervoltage = row.valid && s.motor_supply && s.volts < motor_supply_min_volts;
    row.power_state = !row.valid || !s.motor_supply ? power_unknown : row.undervoltage ? power_off : power_on;
    return true;
}
}  // namespace TopicCore
