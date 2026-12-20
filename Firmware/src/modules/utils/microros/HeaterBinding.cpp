#include "HeaterBinding.h"

#include "RosScratch.h"

#include <cmath>
#include <cstring>

#include "Module.h"
#include "ModuleById.h"
#include "OutputStream.h"
#include "PID_Autotuner.h"
#include "ResourceRegistry.h"
#include "SigmaDeltaPwm.h"
#include "TemperatureControl.h"

#include "FreeRTOS.h"
#include "task.h"

namespace {
const volatile bool *active_cancel = nullptr;  // set while a ROS tune runs
TickType_t tune_started = 0, tune_ticks = 0;
bool tune_timed_out = false;
}

const HeaterCore::Info HeaterBinding::absent_{};

void HeaterBinding::configure(const ResourceRegistry &registry, uint32_t generation)
{
    count_ = 0;
    ResourceRegistry::Page &page = RosScratch::take<ResourceRegistry::Page>();  // startup, ROS task only; shared scratch, too large for the stack
    uint16_t cursor = 0;
    unsigned records = 0;
    do {
        page = registry.page(generation, cursor, "temperature");
        if (page.status != ResourceRegistry::Status::Ok) return;
        records += page.count;
        cursor = page.next_cursor;
    } while (page.more);
    if (records > HeaterCore::max_heaters) records = HeaterCore::max_heaters;
    slots_.reset(new Slot[records]());
    cursor = 0;
    do {
        page = registry.page(generation, cursor, "temperature");
        if (page.status != ResourceRegistry::Status::Ok) return;
        for (uint16_t i = 0; i < page.count && count_ < records; ++i) {
            auto *t = static_cast<TemperatureControl *>(module_by_id("temperature control", page.records[i].id));
            if (t == nullptr) continue;
            slots_[count_].control = t;
            std::memcpy(slots_[count_].id, page.records[i].id, sizeof slots_[count_].id);
            HeaterCore::Info &info = slots_[count_].info;
            // A read-only channel has no heater pin: nothing may write it.
            info.present = true;
            info.readonly = t->readonly || t->heater_pin == nullptr;
            info.min_c = t->min_temp;
            info.max_c = t->max_temp;
            ++count_;
        }
        cursor = page.next_cursor;
    } while (page.more);
}

int HeaterBinding::index(const char *id) const
{
    for (unsigned i = 0; i < count_; ++i)
        if (std::strcmp(id, slots_[i].id) == 0) return static_cast<int>(i);
    return -1;
}

bool HeaterBinding::cancel_requested()
{
    if (active_cancel == nullptr) return false;
    if (!tune_timed_out && xTaskGetTickCount() - tune_started >= tune_ticks) tune_timed_out = true;
    return *active_cancel || tune_timed_out;
}

float HeaterBinding::temperature(unsigned i) const
{
    TemperatureControl *t = tc(i);
    return t != nullptr ? t->get_temperature() : NAN;
}

float HeaterBinding::target(unsigned i) const
{
    TemperatureControl *t = tc(i);
    return t != nullptr ? t->target_temperature : 0.0F;
}

void HeaterBinding::write_target(unsigned i, float celsius)
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || info(i).readonly) return;
    // The legacy target setter without its 1/2 preset shortcut and max clamp
    // (HeaterCore validated the value); applied now, like request("set_temperature").
    const float last = t->target_temperature;
    t->target_temperature = celsius;
    if (last <= 0.0F) {
        t->lastInput = t->last_reading;
        t->iTerm = t->o;
        if (t->iTerm > t->i_max) t->iTerm = t->i_max;
        else if (t->iTerm < 0.0F) t->iTerm = 0.0F;
    }
    t->runaway_state = TemperatureControl::NOT_HEATING;
}

void HeaterBinding::write_off(unsigned i)
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || info(i).readonly) return;  // never a null heater pin
    t->target_temperature = -1;  // UNDEFINED in TemperatureControl.cpp
    t->heater_pin->set((t->o = 0));
}

bool HeaterBinding::halted() const { return Module::is_halted(); }

HeaterCore::Gains HeaterBinding::gains(unsigned i) const
{
    TemperatureControl *t = tc(i);
    if (t == nullptr) return {0, 0, 0};
    return {t->p_factor, t->i_factor, t->d_factor};  // internal units, restored as is
}

void HeaterBinding::write_gains(unsigned i, const HeaterCore::Gains &g)
{
    TemperatureControl *t = tc(i);
    if (t == nullptr) return;
    t->p_factor = g.p;
    t->i_factor = g.i;
    t->d_factor = g.d;
}

// M301 units: I and D are stored scaled by the PID period (setPIDi/setPIDd).
HeaterCore::Gains HeaterBinding::pid(unsigned i) const
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || t->PIDdt <= 0.0F) return {0, 0, 0};
    return {t->p_factor, t->i_factor / t->PIDdt, t->d_factor * t->PIDdt};
}

void HeaterBinding::write_pid(unsigned i, const HeaterCore::Gains &g)
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || t->PIDdt <= 0.0F) return;
    t->setPIDp(g.p);
    t->setPIDi(g.i);
    t->setPIDd(g.d);
}

HeaterCore::TuneEnd HeaterBinding::tune(unsigned i, float target, unsigned cycles, uint32_t timeout_ms,
                                        const volatile bool &cancel)
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || info(i).readonly) return HeaterCore::TuneEnd::SensorFault;
    static OutputStream quiet;  // progress is reported through the operation
    PID_Autotuner tuner(t);
    tune_started = xTaskGetTickCount();
    tune_ticks = pdMS_TO_TICKS(timeout_ms);
    tune_timed_out = false;
    active_cancel = &cancel;
    tuner.run_auto_pid(quiet, target, static_cast<int>(cycles));  // returns after abort() or finishUp()
    active_cancel = nullptr;
    if (cancel) return HeaterCore::TuneEnd::Cancelled;
    if (tune_timed_out) return HeaterCore::TuneEnd::Timeout;
    if (Module::is_halted()) return HeaterCore::TuneEnd::Halted;
    const float now = t->get_temperature();
    if (std::isinf(now) || std::isnan(now)) return HeaterCore::TuneEnd::SensorFault;
    // finishUp() also runs when the cycles ran out ("probably inaccurate").
    if (tuner.peakCount >= tuner.requested_cycles) return HeaterCore::TuneEnd::Unresolved;
    return HeaterCore::TuneEnd::Completed;
}

float HeaterBinding::output_fraction(unsigned i) const
{
    TemperatureControl *t = tc(i);
    if (t == nullptr || info(i).readonly || t->heater_pin == nullptr) return 0.0F;
    const int max = t->heater_pin->max_pwm();
    return max > 0 ? static_cast<float>(t->o) / static_cast<float>(max) : 0.0F;
}

uint8_t HeaterBinding::runaway_state(unsigned i) const
{
    TemperatureControl *t = tc(i);
    return t != nullptr ? static_cast<uint8_t>(t->runaway_state) : 0;
}
