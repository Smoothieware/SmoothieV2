#pragma once

#include <cstddef>
#include <cstdint>
#include <istream>
#include <memory>

#include "MachineDiscovery.h"
#include "TopicCore.h"

class Endstops;
class Module;

// Command-side source of the endstop inputs (T10). Endstops keeps no entry
// names, so read_names() collects them from the configuration with the same
// order and filters as Endstops::load_endstops; configure() then checks that
// both lists agree (count and axis) before the names are used. Endstops is a
// friend of this class, declared on an existing line.
class InputBinding {
public:
    // Snapshot slots: endstops, then switch inputs, the kill button and the
    // filament detector (T11), the probe in the last slot.
    static constexpr unsigned probe_slot = TopicCore::max_inputs - 1;
    static constexpr unsigned max_endstops = 12;
    static constexpr unsigned first_extra = max_endstops;
    static constexpr unsigned max_extras = probe_slot - first_extra;

    void read_names(std::istream &config);  // before discovery
    bool configure();  // after the modules are configured; false: lists disagree
    const MachineDiscovery::Endstop *endstops() const { return list_; }
    size_t endstop_count() const { return usable_ ? count_ : 0; }
    void sample(TopicCore::InputSnapshot &out) const;  // all slots but the probe's
    // Slot of a switch input, "kill_button" or "filament_detector"; -1 if none.
    // Reads data fixed at configure().
    int extra_slot(const char *id) const;

private:
    std::unique_ptr<char[][33]> names_;  // one per endstops entry, allocated once
    MachineDiscovery::Endstop list_[max_endstops]{};
    size_t count_{0};
    bool overflow_{false};
    bool usable_{false};
    // Activations (inactive to active) seen between samples, per endstop. A
    // pulse shorter than the sample period is missed; Endstops keeps no counter.
    mutable uint32_t hits_[max_endstops]{};
    mutable bool was_active_[max_endstops]{};
    mutable bool primed_[max_endstops]{};
    Endstops *endstops_{nullptr};
    enum class Extra : uint8_t { Switch, Kill, Filament };
    void configure_extras();
    struct ExtraSlot {
        Module *module;
        Extra kind;
        char id[33];  // registry id
    };
    std::unique_ptr<ExtraSlot[]> extras_;  // sized to the configured switches, allocated once
    size_t extra_count_{0};
};
