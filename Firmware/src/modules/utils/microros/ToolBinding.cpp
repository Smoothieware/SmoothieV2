#include "ToolBinding.h"

#include <cmath>
#include <cstring>

#include "Dispatcher.h"
#include "Extruder.h"
#include "Laser.h"
#include "Lathe.h"
#include "MachineDiscovery.h"
#include "Module.h"
#include "MotionBinding.h"
#include "OutputStream.h"
#include "StepperMotor.h"
#include "TemperatureControl.h"
#include "drillingcycles.h"

void ToolBinding::configure()
{
    count_ = 0;
    for (Module *m : Module::lookup_group("extruder")) {
        if (count_ >= ToolCore::max_extruders) break;
        if (!MachineDiscovery::contract_id(m->get_instance_name(), ids_[count_])) continue;
        auto *e = static_cast<Extruder *>(m);  // group "extruder" is only Extruder (no RTTI)
        ex_[count_] = e;
        hot_[count_] = nullptr;
        // The hotend is the temperature control with the extruder's tool id
        // (heaters that are not hotends default to 253 and below).
        for (Module *t : Module::lookup_group("temperature control")) {
            auto *tc = static_cast<TemperatureControl *>(t);
            if (tc->tool_id == e->get_tool_id()) hot_[count_] = tc;
        }
        ++count_;
    }
    laser_ = Module::lookup("laser");
    drill_ = Module::lookup("Drillingcycles");
    lathe_ = Module::lookup("Lathe");
    els_ = Module::lookup("ELS");
}

int ToolBinding::extruder_index(const char *id) const
{
    if (id == nullptr) return -1;
    for (unsigned i = 0; i < count_; ++i)
        if (std::strcmp(ids_[i], id) == 0) return static_cast<int>(i);
    return -1;
}

const ToolCore::ExtruderInfo &ToolBinding::extruder(unsigned i) const
{
    static const ToolCore::ExtruderInfo none{};
    if (i >= count_) return none;
    ToolCore::ExtruderInfo &info = info_[i];
    info.present = true;
    info.selected = ex_[i]->selected;
    info.tool_id = ex_[i]->get_tool_id();
    info.has_hotend = hot_[i] != nullptr;
    info.hotend_c = hot_[i] != nullptr ? hot_[i]->get_temperature() : 0.0F;
    info.hotend_target_c = hot_[i] != nullptr ? hot_[i]->target_temperature : 0.0F;
    return info;
}

float ToolBinding::laser_power() const
{
    return laser_ != nullptr ? static_cast<Laser *>(laser_)->get_current_power() : -1.0F;
}

float ToolBinding::extrusion_factor(unsigned i) const { return i < count_ ? ex_[i]->get_e_scale() : 0.0F; }

float ToolBinding::lathe_rpm() const { return lathe_ != nullptr ? static_cast<Lathe *>(lathe_)->get_rpm() : 0.0F; }

bool ToolBinding::halted() const { return Module::is_halted(); }

bool ToolBinding::idle() const { return motion_.idle() && (busy_ == nullptr || !busy_()); }

bool ToolBinding::homed_xyz() const { return !motion_.must_home() || (motion_.homed_mask() & 0x7) == 0x7; }

bool ToolBinding::dispatch(const char *line)
{
    static OutputStream quiet;  // results are reported through the operation record
    return THEDISPATCHER->dispatch(line, quiet);
}

void ToolBinding::hold(bool on) { motion_.feed_hold(on); }

bool ToolBinding::holding() const { return motion_.holding(); }

void ToolBinding::discard() { motion_.discard(); }

// Same effect as M221 S<percent> on the selected extruder (Extruder.cpp
// handle_mcode), without reaching the laser, which also takes M221.
void ToolBinding::set_flow(unsigned i, float fraction)
{
    if (i >= count_ || !(fraction > 0.0F)) return;
    Extruder *e = ex_[i];
    const float last = e->extruder_multiplier;
    e->extruder_multiplier = fraction;
    if (last > 0.0F) e->stepper_motor->change_last_milestone(e->stepper_motor->get_last_milestone() * (fraction / last));
}

void ToolBinding::set_laser_scale(float fraction)
{
    if (laser_ != nullptr) static_cast<Laser *>(laser_)->set_scale(fraction * 100.0F);  // M221 on the laser
}

bool ToolBinding::dwell_in_seconds() const
{
    return drill_ == nullptr || static_cast<Drillingcycles *>(drill_)->dwell_units == 0;  // DWELL_UNITS_S
}
