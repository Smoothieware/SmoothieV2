#include "InputBinding.h"

#include <cctype>
#include <cstdio>
#include <cstring>

#include "ConfigReader.h"
#include "Endstops.h"
#include "FilamentDetector.h"
#include "KillButton.h"
#include "Module.h"
#include "Switch.h"

void InputBinding::read_names(std::istream &config)
{
    count_ = 0;
    overflow_ = false;
    ConfigReader cr(config);
    ConfigReader::sub_section_map_t ssmap;
    if (!cr.get_sub_sections("endstops", ssmap)) return;
    names_.reset(new char[ssmap.size() < max_endstops ? ssmap.size() : max_endstops][33]());
    for (auto &s : ssmap) {  // std::map order, as Endstops::load_endstops
        if (s.first == "common") continue;
        auto &mm = s.second;
        if (!cr.get_bool(mm, "enable", false)) continue;
        const char *axis = cr.get_string(mm, "axis", "");
        const char *axes = "XYZABC";
        const char *a = *axis ? std::strchr(axes, std::toupper(static_cast<unsigned char>(*axis))) : nullptr;
        const char *pin = cr.get_string(mm, "pin", "nc");
        if (!a || std::strcmp(pin, "nc") == 0 || !*pin) continue;  // Endstops skips these too
        if (count_ == max_endstops || s.first.size() >= 33) {
            overflow_ = true;
            continue;
        }
        std::memcpy(names_[count_], s.first.c_str(), s.first.size() + 1);
        list_[count_] = {names_[count_], static_cast<uint8_t>(a - axes)};
        ++count_;
    }
}

void InputBinding::configure_extras()
{
    extra_count_ = 0;
    const std::vector<Module *> switches = Module::lookup_group("switch");
    size_t room = switches.size() + 2;  // plus the kill button and the filament detector
    if (room > max_extras) room = max_extras;
    extras_.reset(new ExtraSlot[room]());
    for (Module *m : switches) {
        auto *sw = static_cast<Switch *>(m);
        if (sw->is_output() || sw->input_pin == nullptr || extra_count_ == room) continue;
        extras_[extra_count_].module = m;
        extras_[extra_count_].kind = Extra::Switch;
        if (!MachineDiscovery::contract_id(m->get_instance_name(), extras_[extra_count_].id)) continue;
        ++extra_count_;
    }
    // Singletons, under the ids MachineDiscovery gives them.
    Module *kill = Module::lookup("killbutton");
    if (kill != nullptr && extra_count_ < room) {
        extras_[extra_count_].module = kill;
        extras_[extra_count_].kind = Extra::Kill;
        std::strcpy(extras_[extra_count_++].id, "kill_button");
    }
    Module *filament = Module::lookup("FilamentDetector");
    if (filament != nullptr && extra_count_ < room) {
        extras_[extra_count_].module = filament;
        extras_[extra_count_].kind = Extra::Filament;
        std::strcpy(extras_[extra_count_++].id, "filament_detector");
    }
}

int InputBinding::extra_slot(const char *id) const
{
    for (size_t i = 0; i < extra_count_; ++i)
        if (std::strcmp(id, extras_[i].id) == 0) return static_cast<int>(first_extra + i);
    return -1;
}

bool InputBinding::configure()
{
    configure_extras();
    usable_ = false;
    endstops_ = static_cast<Endstops *>(Module::lookup("endstops"));
    if (endstops_ == nullptr) return count_ == 0;
    bool same = !overflow_ && endstops_->endstops.size() == count_;
    for (size_t i = 0; same && i < count_; ++i) same = endstops_->endstops[i]->axis_index == list_[i].axis_index;
    if (!same) {
        printf("WARNING: micro-ROS: endstop entries differ from the configuration; endstop inputs not published\n");
        return false;
    }
    usable_ = true;
    return true;
}

void InputBinding::sample(TopicCore::InputSnapshot &out) const
{
    for (unsigned i = 0; i < max_endstops; ++i) {
        TopicCore::InputSample &s = out.inputs[i];
        s = TopicCore::InputSample{};
        if (!usable_ || i >= count_) continue;
        const auto *e = endstops_->endstops[i];
        s.present = true;
        s.active = e->pin.get();
        s.inverted = e->pin.is_inverting();
        s.debounce_ms = endstops_->debounce_ms;
        s.role = TopicCore::role_endstop;
        if (primed_[i] && s.active && !was_active_[i]) ++hits_[i];
        was_active_[i] = s.active;
        primed_[i] = true;
        s.event_count = hits_[i];
        s.event_count_valid = true;
    }
    for (unsigned i = 0; i < max_extras; ++i) {
        TopicCore::InputSample &s = out.inputs[first_extra + i];
        s = TopicCore::InputSample{};
        if (i >= extra_count_) continue;
        switch (extras_[i].kind) {
        case Extra::Switch: {
            const Pin *pin = static_cast<const Switch *>(extras_[i].module)->input_pin;
            s.present = true;
            s.active = pin->get();
            s.inverted = pin->is_inverting();
            s.role = TopicCore::role_button;
            break;
        }
        case Extra::Kill: {
            const Pin &pin = static_cast<const KillButton *>(extras_[i].module)->kill_button;
            s.present = true;
            s.active = pin.get();
            s.inverted = pin.is_inverting();
            s.role = TopicCore::role_button;
            break;
        }
        case Extra::Filament: {
            const auto *f = static_cast<const FilamentDetector *>(extras_[i].module);
            // The bulge switch when fitted, else the detector pin (FilamentDetector
            // leaves detector_pin unset when a bulge pin exists). Encoder
            // pulses are a raw wrapping count, not consumed length.
            const Pin *pin = f->bulge_pin != nullptr ? f->bulge_pin : f->detector_pin;
            s.present = true;
            s.active = pin != nullptr && pin->get();
            s.inverted = pin != nullptr && pin->is_inverting();
            s.role = TopicCore::role_filament;
            s.encoder_count_valid = f->encoder_pin != nullptr;
            if (s.encoder_count_valid) s.encoder_count = f->pulses.load();
            break;
        }
        }
    }
}
