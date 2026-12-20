#pragma once

#include "MotionCore.h"

// Firmware side of the ROS motion adapter (T07): MotionCore::Machine over
// Robot, Conveyor, StepTicker and Endstops. Command context only, except
// where noted. A friend of Robot, StepTicker and Endstops (declared on
// existing lines) so that no member is added to those classes.
class MotionBinding final : public MotionCore::Machine {
public:
    using Arm = void (*)(bool on);
    explicit MotionBinding(Arm on_arm) : arm_(on_arm) {}

    // Reads axis presence, units, rate limits and the kinematic type once
    // after configuration.
    void configure(uint8_t axis_mask);  // axes registered in the ROS resource registry

    const MotionCore::AxisInfo &axis(unsigned i) const override { return axes_[i]; }
    void position(float *native) const override;
    bool must_home() const override;
    bool halted() const override;
    bool room() const override;
    unsigned segments(const float *from, const float *to, float rate) const override;
    bool append(const float *delta, float rate) override;
    bool idle() const override;
    void feed_hold(bool on) override;
    bool holding() const override;
    void discard() override;
    uint8_t home(uint8_t mask) override;
    uint8_t homed_mask() const override;
    void arm(bool on) override { if (arm_) arm_(on); }
    float feed_override() const override;
    void set_feed_override(float percent) override;
    void set_position(unsigned axis, float native) override;

private:
    MotionCore::AxisInfo axes_[MotionCore::max_axes]{};
    Arm arm_;
};
