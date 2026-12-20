#pragma once

#include "MotorCore.h"

class StepperMotor;

// Firmware side of the ROS motor-control service (T08): MotorCore::Hardware
// over Robot's actuators and their TMC drivers. Command context only. A
// friend of StepperMotor, TMC26X and TMC2590 (declared on existing lines) so
// that each driver is written on its own and its configured limit is read.
class MotorBinding final : public MotorCore::Hardware {
public:
    void configure();  // after the actuators and slaves are set up

    const MotorCore::MotorInfo &info(unsigned i) const override { return info_[i]; }
    bool moving() const override;
    bool power() const override;
    void write_enable(unsigned i, bool on) override;
    bool enabled(unsigned i) const override;
    void write_current(unsigned i, uint32_t ma) override;
    uint32_t commanded_ma(unsigned i) const override;
    void write_microsteps(unsigned i, uint16_t microsteps) override;
    int read_microsteps(unsigned i) const override;
    void rescale_steps(unsigned i, float factor) override;
    bool write_option(unsigned i, uint8_t code, uint8_t value) override;
    uint32_t driver_faults(unsigned i) const override;
    int32_t step_position(unsigned i) const;  // steps from home; 0 if absent

private:
    // Reads the cached driver status; a member so the drivers' friend
    // declaration of MotorBinding reaches their private getters.
    template <class D> static uint32_t fault_bits(D &d);
    MotorCore::MotorInfo info_[MotorCore::max_motors]{};
    StepperMotor *motors_[MotorCore::max_motors]{};  // by motor id, slaves included
    StepperMotor *motor(unsigned i) const { return i < MotorCore::max_motors ? motors_[i] : nullptr; }
};
