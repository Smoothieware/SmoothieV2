#include "MotorBinding.h"

#include <cmath>

#include "Conveyor.h"
#include "GCode.h"
#include "Robot.h"
#include "StepTicker.h"
#include "StepperMotor.h"
#ifdef DRIVER_TMC
#include "TMC2590.h"
#include "TMC26X.h"
#endif

// Slaves are not in Robot::actuators: the master holds them and Robot gives
// them their own motor id, so each slot is found by motor id.
void MotorBinding::configure()
{
    for (unsigned i = 0; i < MotorCore::max_motors; ++i) {
        info_[i] = {false, MotorCore::Driver::None, 0, -1, false};
        motors_[i] = nullptr;
    }
    Robot *r = Robot::getInstance();
    const unsigned n = r ? r->get_number_registered_motors() : 0;
    for (unsigned i = 0; i < n; ++i) {
        StepperMotor *m = r->actuators[i];
        if (m == nullptr || m->get_motor_id() >= MotorCore::max_motors) continue;
        motors_[m->get_motor_id()] = m;
        StepperMotor *s = m->get_slave();
        if (s != nullptr && s->get_motor_id() < MotorCore::max_motors) {
            motors_[s->get_motor_id()] = s;
            info_[m->get_motor_id()].slave = static_cast<int8_t>(s->get_motor_id());
            info_[s->get_motor_id()].is_slave = true;
        }
    }
    for (unsigned i = 0; i < MotorCore::max_motors; ++i) {
        StepperMotor *m = motors_[i];
        if (m == nullptr) continue;
        MotorCore::MotorInfo &a = info_[i];
        a.present = true;
#ifdef DRIVER_TMC
        if (m->tmc != nullptr && m->tmc_type == 2660) {
            a.driver = MotorCore::Driver::Tmc2660;
            a.max_ma = static_cast<TMC26X *>(m->tmc)->max_current;
        } else if (m->tmc != nullptr && m->tmc_type == 2590) {
            a.driver = MotorCore::Driver::Tmc2590;
            a.max_ma = static_cast<TMC2590 *>(m->tmc)->max_current;
        }
#endif
    }
}

int32_t MotorBinding::step_position(unsigned i) const
{
    StepperMotor *m = motor(i);
    return m != nullptr ? m->get_current_step_position() : 0;
}

bool MotorBinding::moving() const { return !Conveyor::getInstance()->is_idle(); }

bool MotorBinding::power() const
{
#ifdef DRIVER_TMC
    return StepperMotor::get_vmot();
#else
    return true;
#endif
}

// StepperMotor::enable drives the slave too and reloads drivers after a
// motor power loss.
void MotorBinding::write_enable(unsigned i, bool on)
{
    if (StepperMotor *m = motor(i)) m->enable(on);
}

bool MotorBinding::enabled(unsigned i) const
{
    const StepperMotor *m = motor(i);
    return m != nullptr && m->is_enabled();
}

void MotorBinding::write_current(unsigned i, uint32_t ma)
{
#ifdef DRIVER_TMC
    StepperMotor *m = motor(i);
    if (m == nullptr || m->tmc == nullptr) return;
    m->current_ma = ma;  // restored after a standstill reduction, as M907 does
    m->tmc->setCurrent(ma);
#else
    (void)i;
    (void)ma;
#endif
}

uint32_t MotorBinding::commanded_ma(unsigned i) const
{
#ifdef DRIVER_TMC
    const StepperMotor *m = motor(i);
    return m != nullptr ? m->current_ma : 0;
#else
    (void)i;
    return 0;
#endif
}

// The drivers keep the status word of their last periodic readback; these
// getters only test it (no SPI), so they are safe from the ROS sampling task.
template <class D> uint32_t MotorBinding::fault_bits(D &d)
{
    uint32_t f = 0;
    if (d.isStallGuardReached()) f |= MotorCore::fault_stall;
    if (d.isOverTemperature_WARNING()) f |= MotorCore::fault_over_temp_warning;
    if (d.isOverTemperature_SHUTDOWN()) f |= MotorCore::fault_over_temp_shutdown;
    if (d.isShortToGroundA()) f |= MotorCore::fault_short_a;
    if (d.isShortToGroundB()) f |= MotorCore::fault_short_b;
    if (d.isOpenLoadA()) f |= MotorCore::fault_open_a;
    if (d.isOpenLoadB()) f |= MotorCore::fault_open_b;
    return f;
}

uint32_t MotorBinding::driver_faults(unsigned i) const
{
#ifdef DRIVER_TMC
    const StepperMotor *m = motor(i);
    if (m == nullptr || m->tmc == nullptr) return 0;
    if (m->tmc_type == 2660) return fault_bits(*static_cast<TMC26X *>(m->tmc));
    if (m->tmc_type == 2590) return fault_bits(*static_cast<TMC2590 *>(m->tmc));
#else
    (void)i;
#endif
    return 0;
}

bool MotorBinding::write_option(unsigned i, uint8_t code, uint8_t value)
{
#ifdef DRIVER_TMC
    StepperMotor *m = motor(i);
    if (m == nullptr || m->tmc == nullptr) return false;
    GCode g;
    g.set_command('M', 911, 3);
    g.add_arg('S', code);
    g.add_arg('Z', value);
    return m->set_options(g);
#else
    (void)i;
    (void)code;
    (void)value;
    return false;
#endif
}

void MotorBinding::write_microsteps(unsigned i, uint16_t microsteps)
{
#ifdef DRIVER_TMC
    StepperMotor *m = motor(i);
    if (m != nullptr && m->tmc != nullptr) m->tmc->setMicrosteps(microsteps);
#else
    (void)i;
    (void)microsteps;
#endif
}

// The driver's own record of the last value it was programmed with; the
// chip is not read back over SPI.
int MotorBinding::read_microsteps(unsigned i) const
{
#ifdef DRIVER_TMC
    const StepperMotor *m = motor(i);
    if (m == nullptr || m->tmc == nullptr) return -1;
    return m->tmc->getMicrosteps();
#else
    (void)i;
    return -1;
#endif
}

// As M909.1: steps/mm follows the microsteps, millimetre positions are kept,
// and the rate limit is lowered if the step frequency would be exceeded.
void MotorBinding::rescale_steps(unsigned i, float factor)
{
    StepperMotor *m = motor(i);
    if (m == nullptr) return;
    m->change_steps_per_mm(m->get_steps_per_mm() * factor);
    const float frequency = StepTicker::getInstance()->get_frequency();
    if (m->get_max_rate() * m->get_steps_per_mm() > frequency)
        m->set_max_rate(floorf(frequency / m->get_steps_per_mm()));
}
