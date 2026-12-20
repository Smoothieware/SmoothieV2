#include "OutputBinding.h"

#include "RosScratch.h"

#include <cmath>
#include <cstring>

#include "Module.h"
#include "ModuleById.h"
#include "Pin.h"
#include "Pwm.h"
#include "ResourceRegistry.h"
#include "SigmaDeltaPwm.h"
#include "Switch.h"
#include "TemperatureSwitch.h"

namespace {
const OutputCore::Info absent{false, OutputCore::Kind::None, false, false, false, 0.0F, 0.0F};

float clamp01(float v) { return v < 0.0F ? 0.0F : v > 1.0F ? 1.0F : v; }
}  // namespace

void OutputBinding::configure(const ResourceRegistry &registry, uint32_t generation)
{
    count_ = 0;
    ResourceRegistry::Page &page = RosScratch::take<ResourceRegistry::Page>();  // startup, ROS task only; shared scratch, too large for the stack
    const std::vector<Module *> rules = Module::lookup_group("temperature switch");
    uint16_t cursor = 0;
    unsigned records = 0;
    do {
        page = registry.page(generation, cursor, "output");
        if (page.status != ResourceRegistry::Status::Ok) return;
        records += page.count;
        cursor = page.next_cursor;
    } while (page.more);
    if (records > OutputCore::max_outputs) records = OutputCore::max_outputs;
    slots_.reset(new Slot[records]());
    cursor = 0;
    do {
        page = registry.page(generation, cursor, "output");
        if (page.status != ResourceRegistry::Status::Ok) return;
        for (uint16_t i = 0; i < page.count && count_ < records; ++i) {
            auto *s = static_cast<Switch *>(module_by_id("switch", page.records[i].id));
            if (s == nullptr || !s->is_output() || s->output_type == Switch::NONE) continue;
            slots_[count_].module = s;
            std::memcpy(slots_[count_].id, page.records[i].id, sizeof slots_[count_].id);
            OutputCore::Info &info = slots_[count_].info;
            info.present = true;
            info.kind = s->output_type == Switch::DIGITAL ? OutputCore::Kind::Digital : OutputCore::Kind::Pwm;
            for (Module *m : rules)
                {
                // TemperatureSwitch looks its switch up by the raw name.
                char mapped[33];
                if (MachineDiscovery::contract_id(static_cast<TemperatureSwitch *>(m)->switch_name.c_str(), mapped) &&
                    std::strcmp(mapped, page.records[i].id) == 0)
                    info.rule_owned = true;
            }
            info.keeps_on_halt = s->ignore_on_halt;
            info.safe_digital = s->halt_setting;
            // Mirrors Switch::on_halt for each kind.
            if (s->output_type == Switch::HWPWM)
                info.safe_power = clamp01((s->halt_setting ? s->default_on_value : s->switch_value) / 100.0F);
            else
                info.safe_power = s->halt_setting ? 1.0F : 0.0F;
            if (s->output_type == Switch::HWPWM) info.on_power = clamp01(s->default_on_value / 100.0F);
            else if (s->output_type == Switch::SIGMADELTA && s->sigmadelta_pin->max_pwm() > 0)
                info.on_power = clamp01(s->switch_value / s->sigmadelta_pin->max_pwm());
            else info.on_power = 1.0F;
            if (info.on_power <= 0.0F) info.on_power = 1.0F;  // an ON that writes nothing is not ON
            ++count_;
        }
        cursor = page.next_cursor;
    } while (page.more);
}

int OutputBinding::index(const char *id) const
{
    for (unsigned i = 0; i < count_; ++i)
        if (std::strcmp(id, slots_[i].id) == 0) return static_cast<int>(i);
    return -1;
}

const OutputCore::Info &OutputBinding::info(unsigned i) const { return i < count_ ? slots_[i].info : absent; }

bool OutputBinding::halted() const { return Module::is_halted(); }

void OutputBinding::write(unsigned i, bool on, float power)
{
    if (i >= count_) return;
    Switch *s = slots_[i].module;
    power = on ? clamp01(power) : 0.0F;
    switch (s->output_type) {
    case Switch::DIGITAL: s->digital_pin->set(on); break;
    case Switch::SIGMADELTA: s->sigmadelta_pin->pwm(static_cast<int>(std::lround(power * s->sigmadelta_pin->max_pwm()))); break;
    case Switch::HWPWM: s->pwm_pin->set(power); break;  // OFF is 0 %, not the startup value
    case Switch::NONE: return;
    }
    s->switch_state = on;
}

bool OutputBinding::commanded(unsigned i, float &power) const
{
    power = 0.0F;
    if (i >= count_) return false;
    const Switch *s = slots_[i].module;
    switch (s->output_type) {
    case Switch::DIGITAL: power = s->digital_pin->get() ? 1.0F : 0.0F; break;
    case Switch::SIGMADELTA:
        power = s->sigmadelta_pin->max_pwm() > 0 ? clamp01(static_cast<float>(s->sigmadelta_pin->get_pwm()) /
                                                           s->sigmadelta_pin->max_pwm()) : 0.0F;
        break;
    case Switch::HWPWM: power = clamp01(s->pwm_pin->get()); break;
    case Switch::NONE: break;
    }
    return s->switch_state;
}

bool OutputBinding::digital_pin(unsigned i, char &port, uint8_t &pin) const
{
    if (i >= count_ || slots_[i].module->output_type != Switch::DIGITAL) return false;
    port = static_cast<char>(slots_[i].module->digital_pin->get_gpioport());
    pin = static_cast<uint8_t>(slots_[i].module->digital_pin->get_gpiopin());
    return true;
}
