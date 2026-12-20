#include "MotorCore.h"

#include <cmath>
#include <cstring>

namespace MotorCore {
int option_slot(const char *name)
{
    if (name == nullptr) return -1;
    for (unsigned i = 0; i < option_total; ++i)
        if (std::strcmp(name, option_names[i]) == 0) return static_cast<int>(i);
    return -1;
}

namespace {
bool power_of_two_microsteps(uint16_t v) { return v >= 1 && v <= 256 && (v & (v - 1u)) == 0; }
}  // namespace

Status Core::apply(const Request &r)
{
    if (r.operation < enable || r.operation > set_options) return Status::Invalid;
    if (r.motor >= max_motors || !hw_.info(r.motor).present) return Status::NotConfigured;
    const MotorInfo &m = hw_.info(r.motor);
    if (m.is_slave) return Status::Conflict;  // a slave follows its master
    // The set of drivers this request touches: the master, then its slave.
    unsigned set[2] = {r.motor, 0};
    unsigned n = 1;
    if (m.slave >= 0 && static_cast<unsigned>(m.slave) < max_motors && hw_.info(m.slave).present)
        set[n++] = static_cast<unsigned>(m.slave);

    switch (r.operation) {
    case enable:
        if (r.enabled && !hw_.power()) return Status::Faulted;
        if (!r.enabled && hw_.moving()) return Status::Busy;
        hw_.write_enable(r.motor, r.enabled);
        for (unsigned i = 0; i < n; ++i)
            if (hw_.enabled(set[i]) != r.enabled) return Status::IoError;
        return Status::Ok;

    case set_current: {
        for (unsigned i = 0; i < n; ++i)
            if (hw_.info(set[i]).driver == Driver::None) return Status::Unsupported;
        if (!std::isfinite(r.current_a) || r.current_a <= 0.0) return Status::Invalid;
        const double ma = std::round(r.current_a * 1000.0);
        for (unsigned i = 0; i < n; ++i)
            if (ma < 1.0 || ma > hw_.info(set[i]).max_ma) return Status::Invalid;
        if (hw_.moving()) return Status::Busy;
        for (unsigned i = 0; i < n; ++i) hw_.write_current(set[i], static_cast<uint32_t>(ma));
        return Status::Ok;
    }

    case set_microsteps: {
        for (unsigned i = 0; i < n; ++i)
            if (hw_.info(set[i]).driver == Driver::None) return Status::Unsupported;
        if (!power_of_two_microsteps(r.microsteps)) return Status::Invalid;
        if (hw_.moving()) return Status::Busy;
        int before[2];
        for (unsigned i = 0; i < n; ++i) {
            before[i] = hw_.read_microsteps(set[i]);
            if (before[i] <= 0) return Status::IoError;  // no readback: no calibration base
        }
        bool ok = true;
        for (unsigned i = 0; i < n; ++i) {
            hw_.write_microsteps(set[i], r.microsteps);
            if (hw_.read_microsteps(set[i]) != r.microsteps) ok = false;
        }
        if (!ok) {
            // Put every driver back so a coupled pair never steps differently.
            for (unsigned i = 0; i < n; ++i) hw_.write_microsteps(set[i], static_cast<uint16_t>(before[i]));
            return Status::IoError;
        }
        if (before[0] != r.microsteps)
            hw_.rescale_steps(r.motor, static_cast<float>(r.microsteps) / static_cast<float>(before[0]));
        return Status::Ok;
    }

    default:  // set_options
        if (r.option_count != 1 || r.option < 0 || r.option >= static_cast<int>(option_total) || r.value > 1)
            return Status::Invalid;
        for (unsigned i = 0; i < n; ++i)
            if (hw_.info(set[i]).driver == Driver::None) return Status::Unsupported;
        if (hw_.moving()) return Status::Busy;
        // The driver write reaches the slave too (StepperMotor::set_options).
        return hw_.write_option(r.motor, option_codes[r.option], r.value) ? Status::Ok : Status::IoError;
    }
}

State Core::state(unsigned motor) const
{
    State s{};
    s.power = hw_.power();
    if (motor >= max_motors || !hw_.info(motor).present) return s;
    const MotorInfo &m = hw_.info(motor);
    s.enabled = hw_.enabled(motor);
    s.driver = m.driver != Driver::None;
    if (!s.driver) return s;
    s.current_known = true;
    s.current_a = static_cast<float>(hw_.commanded_ma(motor)) / 1000.0F;
    const int ms = hw_.read_microsteps(motor);
    s.microsteps_known = ms > 0;
    s.microsteps = s.microsteps_known ? static_cast<uint16_t>(ms) : 0;
    return s;
}
}  // namespace MotorCore
