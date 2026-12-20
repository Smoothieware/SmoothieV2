// T09 prerequisite: shared state-topic path (paging, rate, staleness, motor rows).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "TopicCore.h"

namespace {
int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); } } while (0)

void empty_set_one_page()
{
    CHECK(TopicCore::page_count(0, 4) == 1);  // an empty set is still announced
    uint16_t first = 9, n = 9;
    CHECK(TopicCore::page_range(0, 4, 0, first, n) && n == 0);
}

void pages_cover_all()
{
    CHECK(TopicCore::page_count(6, 4) == 2);
    CHECK(TopicCore::page_count(8, 4) == 2);
    CHECK(TopicCore::page_count(3, 0) == 0);  // no page size: not publishable
    uint16_t first = 0, n = 0;
    CHECK(TopicCore::page_range(1, 4, 6, first, n) && first == 4 && n == 2);
    CHECK(!TopicCore::page_range(2, 4, 6, first, n));
}

void schedule_rate()
{
    TopicCore::Schedule s;
    CHECK(s.due(0, 10, 1000));
    CHECK(!s.due(0, 10, 1050));
    CHECK(s.due(0, 10, 1100));
    CHECK(s.due(0, 10, 5000));   // after a gap: once, no backlog burst
    CHECK(!s.due(0, 10, 5010));
    CHECK(!s.due(1, 0, 1000));   // rate 0: event topic, never periodic
    CHECK(!s.due(TopicCore::Schedule::capacity, 10, 1000));
    s.reset();
    CHECK(s.due(0, 10, 5020));   // a new session publishes at once
}

void stale_after_three_periods()
{
    CHECK(!TopicCore::stale(1000, 1300, 10));
    CHECK(TopicCore::stale(1000, 1301, 10));
    CHECK(TopicCore::stale(0, 1000, 10));     // never sampled
    CHECK(!TopicCore::stale(1300, 1000, 10)); // sample newer than the clock read: not stale
}

void motor_row_units()
{
    TopicCore::MotorSample m{};
    m.present = true;
    m.driver = MotorCore::Driver::Tmc2590;
    m.state.driver = true;
    m.state.enabled = true;
    m.state.current_known = true;
    m.state.current_a = 1.25F;
    m.state.microsteps_known = false;
    m.step_position = -1200;
    m.moving = true;
    m.faults = MotorCore::fault_stall | MotorCore::fault_short_b;
    TopicCore::MotorRow r{};
    CHECK(TopicCore::motor_row(m, "axis", "a", r));
    CHECK(r.enabled_command && !r.readback_valid && !r.enabled_readback);
    CHECK(r.current_command_amperes > 1.249 && r.current_command_amperes < 1.251);
    CHECK(!r.current_readback_valid && r.current_readback_amperes == 0.0);
    CHECK(!r.microsteps_readback_valid && r.microsteps_readback == 0 && r.microsteps_command == 0);
    CHECK(r.step_position == -1200.0 && r.moving);
    CHECK(r.fault_flags == 0x11u);
    CHECK(std::strcmp(r.position_unit, "steps") == 0);
    CHECK(std::strcmp(r.driver_type, "tmc2590") == 0);
    CHECK(r.axis_kind == TopicCore::axis_rotary && !r.slave);

    m.state.microsteps_known = true;
    m.state.microsteps = 32;
    m.is_slave = true;
    m.driver = MotorCore::Driver::None;
    m.state.driver = false;
    CHECK(TopicCore::motor_row(m, "axis", "y", r));
    CHECK(r.microsteps_readback_valid && r.microsteps_readback == 32 && r.microsteps_command == 32);
    CHECK(std::strcmp(r.driver_type, "step_dir") == 0 && r.slave && r.axis_kind == TopicCore::axis_linear);
    CHECK(TopicCore::motor_row(m, "extruder", "e0", r) && r.axis_kind == TopicCore::axis_extruder);
    CHECK(TopicCore::motor_row(m, nullptr, nullptr, r) && r.axis_kind == TopicCore::axis_unknown);
    m.present = false;
    CHECK(!TopicCore::motor_row(m, "axis", "x", r));  // absent motor: no row
}
void temperature_row_faults_and_states()
{
    TopicCore::TemperatureSample s{};
    s.present = true;
    s.temperature = 201.5F;
    s.target = 200.0F;
    s.output = 0.4F;
    s.min_c = 0.0F;
    s.max_c = 300.0F;
    s.runaway = 3;
    s.kp = 12.5F;
    s.ki = 0.4F;
    s.kd = 60.0F;
    TopicCore::TemperatureRow r{};
    CHECK(TopicCore::temperature_row(s, r));
    CHECK(r.sample_valid && r.sensor_fault == 0 && r.temperature == 201.5);
    CHECK(r.kp == 12.5F && r.ki == 0.4F && r.kd == 60.0F);
    CHECK(r.target_celsius == 200.0 && r.output_fraction > 0.39 && r.output_fraction < 0.41);
    CHECK(r.heater_present && !r.read_only && r.max_celsius == 300.0 && r.runaway_state == 3);
    CHECK(r.controller_state == TopicCore::controller_regulating && r.tune_state == TopicCore::tune_idle);
    s.temperature = NAN;  // no valid reading: never reported as a temperature
    CHECK(TopicCore::temperature_row(s, r) && !r.sample_valid && r.sensor_fault == 1 && r.temperature == 0.0);
    s.temperature = 20.0F;
    s.target = -1.0F;  // off (UNDEFINED)
    CHECK(TopicCore::temperature_row(s, r) && r.target_celsius == 0.0 && r.controller_state == TopicCore::controller_off);
    s.tuning = true;
    CHECK(TopicCore::temperature_row(s, r) && r.controller_state == TopicCore::controller_tuning &&
          r.tune_state == TopicCore::tune_running);
    s = TopicCore::TemperatureSample{};
    s.present = true;
    s.readonly = true;
    s.temperature = 35.0F;
    s.target = 50.0F;  // ignored: a read-only sensor has no heater
    s.output = 1.0F;
    s.kp = 5.0F;  // ignored as well
    CHECK(TopicCore::temperature_row(s, r) && !r.heater_present && r.read_only && r.kp == 0.0F);
    CHECK(r.target_celsius == 0.0 && r.output_fraction == 0.0 && r.controller_state == TopicCore::controller_off);
    s.present = false;
    CHECK(!TopicCore::temperature_row(s, r));
}

// T10: an input row keeps the logical state (after inversion) and derives
// the electrical level from the configured polarity.
void input_row_polarity()
{
    TopicCore::InputSample s{};
    TopicCore::InputRow r{};
    s.present = true;
    s.active = true;
    s.inverted = false;
    s.debounce_ms = 10;
    s.role = TopicCore::role_endstop;
    CHECK(TopicCore::input_row(s, r) && r.active && r.raw && r.active_high && r.valid && r.debounce_ms == 10 &&
          r.role == TopicCore::role_endstop);
    s.inverted = true;  // "!" pin: active when the line is low
    CHECK(TopicCore::input_row(s, r) && r.active && !r.raw && !r.active_high);
    s.active = false;
    CHECK(TopicCore::input_row(s, r) && !r.active && r.raw);
    CHECK(!r.encoder_count_valid);
    s.encoder_count = 70000;  // filament encoder pulses, wrapping uint32
    s.encoder_count_valid = true;
    s.role = TopicCore::role_filament;
    CHECK(TopicCore::input_row(s, r) && r.encoder_count_valid && r.encoder_count == 70000 &&
          r.role == TopicCore::role_filament);
    s.event_count = 3;
    s.event_count_valid = true;
    CHECK(TopicCore::input_row(s, r) && r.event_count_valid && r.event_count == 3);
    s.present = false;
    CHECK(!TopicCore::input_row(s, r));
    CHECK(TopicCore::max_inputs == 24);
}

void voltage_row_states()
{
    TopicCore::VoltageSample s{};
    TopicCore::VoltageRow r{};
    s.present = true;
    s.volts = 24.1F;
    s.motor_supply = true;
    CHECK(TopicCore::voltage_row(s, r) && r.valid && r.volts == 24.1F && r.power_state == TopicCore::power_on &&
          !r.undervoltage);
    s.volts = 2.0F;  // vmotor below 6 V: the motor supply is off (Robot::periodic_checks)
    CHECK(TopicCore::voltage_row(s, r) && r.valid && r.power_state == TopicCore::power_off && r.undervoltage);
    s.volts = INFINITY;  // ADC read failed
    CHECK(TopicCore::voltage_row(s, r) && !r.valid && r.power_state == TopicCore::power_unknown && !r.undervoltage);
    s.volts = NAN;
    CHECK(TopicCore::voltage_row(s, r) && !r.valid);
    s.volts = 3.3F;
    s.motor_supply = false;  // other rails: no threshold is configured
    CHECK(TopicCore::voltage_row(s, r) && r.valid && r.power_state == TopicCore::power_unknown && !r.undervoltage);
    s.present = false;
    CHECK(!TopicCore::voltage_row(s, r));
}
}  // namespace

int main()
{
    empty_set_one_page();
    pages_cover_all();
    schedule_rate();
    stale_after_three_periods();
    motor_row_units();
    temperature_row_faults_and_states();
    input_row_polarity();
    voltage_row_states();
    std::printf("topic core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
