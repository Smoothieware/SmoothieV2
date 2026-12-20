#pragma once

#include "ToolCore.h"

class MotionBinding;
class Extruder;
class TemperatureControl;
class Module;

// ToolCore::Hardware over the configured [extruder] instances, the laser and
// the drilling cycles. Lines go through the legacy dispatcher on the command
// thread, so each module keeps its own timing, interlocks and halt handling.
class ToolBinding final : public ToolCore::Hardware {
public:
    using Busy = bool (*)();  // another ROS operation (move, home, probe, tune) is running
    ToolBinding(MotionBinding &motion, Busy busy) : motion_(motion), busy_(busy) {}
    void configure();  // after boot: extruders (registry family "extruder"), laser, drilling
    int extruder_index(const char *id) const;  // normalized registry id, or -1
    const char *extruder_id(unsigned i) const { return i < count_ ? ids_[i] : ""; }
    float laser_power() const;     // current laser PWM duty 0..1, or -1 without a laser
    float extrusion_factor(unsigned i) const;  // flow times volumetric multiplier
    bool lathe_present() const { return lathe_ != nullptr; }
    float lathe_rpm() const;       // measured spindle speed (encoder)
    bool els_present() const { return els_ != nullptr; }

    unsigned extruder_count() const override { return count_; }
    const ToolCore::ExtruderInfo &extruder(unsigned i) const override;
    bool laser_present() const override { return laser_ != nullptr; }
    bool cycles_present() const override { return drill_ != nullptr; }
    bool halted() const override;
    bool idle() const override;
    bool homed_xyz() const override;
    bool dispatch(const char *line) override;
    void hold(bool on) override;
    bool holding() const override;
    void discard() override;
    void set_flow(unsigned extruder, float fraction) override;
    void set_laser_scale(float fraction) override;
    bool dwell_in_seconds() const override;

private:
    MotionBinding &motion_;
    Busy busy_;
    unsigned count_{0};
    Extruder *ex_[ToolCore::max_extruders]{};
    TemperatureControl *hot_[ToolCore::max_extruders]{};
    char ids_[ToolCore::max_extruders][33]{};
    mutable ToolCore::ExtruderInfo info_[ToolCore::max_extruders]{};
    Module *laser_{nullptr};
    Module *drill_{nullptr};
    Module *lathe_{nullptr};
    Module *els_{nullptr};
};
