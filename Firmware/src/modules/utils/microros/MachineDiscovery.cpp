#include "MachineDiscovery.h"

#include <cstdio>
#include <cstring>

namespace {
struct GroupClass {
    const char *group;
    const char *family;     // nullptr: not a ROS resource (see reason)
    const char *singleton;  // id for a singleton module, nullptr for instances
    const char *reason;
};

// Every Module group registered by the firmware must appear here; the source
// scan in tools/microros/tests/test_machine_discovery.py enforces it. An
// unknown group at runtime fails discovery rather than being skipped.
const GroupClass groups[] = {
    // BEGIN GROUP TABLE
    {"temperature control", "temperature", nullptr, nullptr},
    {"switch", "output", nullptr, "input when it has no output pin"},
    {"extruder", "extruder", nullptr, nullptr},
    {"temperature switch", "rule", nullptr, "local rule owned by the board"},
    {"laser", "tool", "laser", nullptr},
    {"Lathe", "tool", "lathe", nullptr},
    {"ELS", "tool", "els", nullptr},
    {"zprobe", "probe", "zprobe", nullptr},
    {"killbutton", "input", "kill_button", nullptr},
    {"FilamentDetector", "input", "filament_detector", nullptr},
    {"Drillingcycles", "cycle", "drilling", nullptr},
    {"robot", nullptr, nullptr, "axes and motors come from the robot inventory"},
    {"conveyor", nullptr, nullptr, "planner queue, reported by motion state"},
    {"network", nullptr, nullptr, "transport, reported by diagnostics"},
    {"currentcontrol", nullptr, nullptr, "motor current is a motor attribute"},
    {"player", nullptr, nullptr, "local jobs use the jobs endpoints"},
    {"endstops", nullptr, nullptr, "each configured endstop is an input of its axis"},
    {"st7920", nullptr, nullptr, "local user interface"},
    {"tm1638", nullptr, nullptr, "local user interface"},
    {"max7219", nullptr, nullptr, "local user interface"},
    {"buttonbox", nullptr, nullptr, "local user interface"},
    {"mpg", nullptr, nullptr, "local user interface"},
    {"DRO", nullptr, nullptr, "local user interface"},
    // END GROUP TABLE
};

const char *const motor_names[MachineDiscovery::motor_keys] = {"alpha", "beta", "gamma", "delta", "epsilon", "zeta"};
const char *const axis_names[MachineDiscovery::motor_keys] = {"x", "y", "z", "a", "b", "c"};
constexpr uint8_t first_extruder_key = 3;  // Extruder uses actuator A_AXIS + tool_id

const GroupClass *classify(const char *group)
{
    for (const auto &g : groups) {
        if (std::strcmp(g.group, group) == 0) return &g;
    }
    return nullptr;
}

// Lowercase ASCII and map '-', ' ' and '.' to '_'. No other renaming: the
// result must already be a contract id, or discovery fails.
bool sanitize(const char *name, char (&out)[33])
{
    if (!name) return false;
    size_t i = 0;
    for (; name[i]; ++i) {
        if (i == 32) return false;
        char c = name[i];
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        if (c == '-' || c == ' ' || c == '.') c = '_';
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
        out[i] = c;
    }
    out[i] = '\0';
    return i > 0 && out[0] >= 'a' && out[0] <= 'z';
}

uint16_t binding(MachineDiscovery::Source source, size_t index)
{
    return static_cast<uint16_t>(static_cast<uint16_t>(source) << 8 | (index & 0xff));
}
}

bool MachineDiscovery::add(Result &result, const char *family, const char *name, const char *parent_family,
                           const char *parent, uint16_t adapter_index)
{
    char id[33];
    if (!sanitize(name, id)) {
        result.status = Status::InvalidName;
        std::snprintf(result.diagnostic, sizeof result.diagnostic, "%s '%s' is not a valid resource id", family, name ? name : "");
        return false;
    }
    for (size_t i = 0; i < count_ && i < ResourceRegistry::capacity; ++i) {
        if (std::strcmp(entries_[i].family, family) == 0 && std::strcmp(entries_[i].id, id) == 0) {
            result.status = Status::NameCollision;
            std::snprintf(result.diagnostic, sizeof result.diagnostic, "%s '%s' and '%s' both map to '%s'",
                          family, entries_[i].original, name, id);
            return false;
        }
    }
    if (count_ < ResourceRegistry::capacity) {
        auto &entry = entries_[count_];
        entry.family = family;
        std::memcpy(entry.id, id, sizeof id);
        entry.parent_family = parent_family ? parent_family : "";
        std::snprintf(entry.parent, sizeof entry.parent, "%s", parent ? parent : "");
        entry.original = name;
        entry.adapter_index = adapter_index;
    }
    ++count_;  // counted beyond capacity so the diagnostic reports the real total
    return true;
}

MachineDiscovery::Result MachineDiscovery::discover(const Inventory &inventory, ResourceRegistry &registry)
{
    Result result;
    count_ = 0;
    auto fail = [&](Status status, const char *format, const char *a, int b) {
        result.status = status;
        std::snprintf(result.diagnostic, sizeof result.diagnostic, format, a, b);
        registry.build({nullptr, 1});  // invalidates the previous catalog
        return result;
    };
    if ((inventory.motor_count && !inventory.motors) || (inventory.instance_count && !inventory.instances) ||
        (inventory.voltage_count && !inventory.voltages) || inventory.motor_count > motor_keys ||
        inventory.instance_count > 0xff || inventory.voltage_count > 0xff ||
        (inventory.endstop_count && !inventory.endstops) || inventory.endstop_count > 0xff) {
        return fail(Status::InvalidInventory, "%sinvalid inventory (%d)", "", 0);
    }

    // Module instances first, so extruder names are known for motor parents.
    for (size_t i = 0; i < inventory.instance_count; ++i) {
        const auto &instance = inventory.instances[i];
        if (!instance.group) return fail(Status::InvalidInventory, "%smodule %d has no group", "", static_cast<int>(i));
        const GroupClass *g = classify(instance.group);
        if (!g) return fail(Status::UnclassifiedGroup, "unclassified module group '%s' (%d)", instance.group, static_cast<int>(i));
        const bool named = instance.name && *instance.name;
        if (named == (g->singleton != nullptr) && g->family) {
            return fail(Status::InvalidInventory, "module group '%s' has an unexpected instance shape (%d)", instance.group, static_cast<int>(i));
        }
        if (!g->family) continue;
        const char *family = g->family;
        if (std::strcmp(instance.group, "switch") == 0 && !instance.output) family = "input";
        if (!add(result, family, named ? instance.name : g->singleton, nullptr, nullptr, binding(Source::Instance, i))) {
            registry.build({nullptr, 1});
            return result;
        }
    }

    for (size_t i = 0; i < inventory.motor_count; ++i) {
        const auto &motor = inventory.motors[i];
        if (motor.key >= motor_keys || motor.master_key >= motor_keys) {
            return fail(Status::InvalidInventory, "%smotor %d has an invalid actuator key", "", static_cast<int>(i));
        }
        for (size_t j = 0; j < i; ++j) {
            if (inventory.motors[j].key == motor.key) return fail(Status::InvalidInventory, "motor '%s' listed twice (%d)", motor_names[motor.key], 0);
        }
        const char *parent_family = "axis";
        const char *parent = axis_names[motor.key];
        char extruder_id[33] = {};
        if (motor.extruder) {
            const Instance *owner = nullptr;
            for (size_t j = 0; j < inventory.instance_count; ++j) {
                const auto &instance = inventory.instances[j];
                if (std::strcmp(instance.group, "extruder") == 0 && motor.key >= first_extruder_key &&
                    instance.tool_id == motor.key - first_extruder_key) owner = &instance;
            }
            if (!owner || motor.master_key != motor.key || !sanitize(owner->name, extruder_id)) {
                return fail(Status::InvalidInventory, "extruder motor '%s' has no extruder with tool id %d",
                            motor_names[motor.key], motor.key - first_extruder_key);
            }
            parent_family = "extruder";
            parent = extruder_id;
        } else if (motor.master_key != motor.key) {
            const Motor *master = nullptr;
            for (size_t j = 0; j < inventory.motor_count; ++j) {
                if (inventory.motors[j].key == motor.master_key) master = &inventory.motors[j];
            }
            if (!master || master->extruder || master->master_key != master->key) {
                return fail(Status::InvalidInventory, "slave motor '%s' has no driven master (%d)", motor_names[motor.key], motor.master_key);
            }
            parent = axis_names[motor.master_key];
        } else if (!add(result, "axis", axis_names[motor.key], nullptr, nullptr, binding(Source::Axis, i))) {
            registry.build({nullptr, 1});
            return result;
        }
        if (!add(result, "motor", motor_names[motor.key], parent_family, parent, binding(Source::Motor, i))) {
            registry.build({nullptr, 1});
            return result;
        }
    }

    for (size_t i = 0; i < inventory.voltage_count; ++i) {
        if (!add(result, "voltage", inventory.voltages[i], nullptr, nullptr, binding(Source::Voltage, i))) {
            registry.build({nullptr, 1});
            return result;
        }
    }

    // Endstops (T10): inputs named by their endstops section entry, parented
    // to the axis they serve, which the robot must drive.
    for (size_t i = 0; i < inventory.endstop_count; ++i) {
        const auto &e = inventory.endstops[i];
        bool axis = false;
        for (size_t j = 0; j < inventory.motor_count; ++j) {
            const auto &m = inventory.motors[j];
            if (m.key == e.axis_index && !m.extruder && m.master_key == m.key) axis = true;
        }
        if (!e.name || e.axis_index >= motor_keys || !axis) {
            return fail(Status::InvalidInventory, "endstop '%s' has no driven axis (%d)", e.name ? e.name : "",
                        e.axis_index);
        }
        if (!add(result, "input", e.name, "axis", axis_names[e.axis_index], binding(Source::Endstop, i))) {
            registry.build({nullptr, 1});
            return result;
        }
    }

    if (count_ > ResourceRegistry::capacity) {
        return fail(Status::Capacity, "%s%d resources exceed the registry capacity of 64", "", static_cast<int>(count_));
    }
    for (size_t i = 0; i < count_; ++i) {
        const auto &e = entries_[i];
        registrations_[i] = {e.id, e.family, e.parent_family, e.parent, e.adapter_index};
    }
    result.registry = registry.build({registrations_, count_});
    if (result.registry != ResourceRegistry::Status::Ok) {
        return fail(Status::Registry, "%sregistry rejected the inventory (status %d)", "", static_cast<int>(result.registry));
    }
    result.status = Status::Ok;
    result.count = count_;
    return result;
}

bool MachineDiscovery::contract_id(const char *name, char (&out)[33]) { return sanitize(name, out); }
