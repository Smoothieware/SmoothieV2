#pragma once

#include "ResourceRegistry.h"

#include <cstddef>
#include <cstdint>

// Turns a plain inventory of the configured machine into registry entries.
// Firmware glue fills the inventory from Robot, the Module registry and the
// voltage monitors after configuration; this class reads no firmware state.
//
// Families (wire-visible in ListResources and ResourceDescriptor.family):
//   axis, motor, temperature, extruder, output, input, tool, probe, cycle,
//   rule, voltage. Motor parents are axis (driven or slaved) or extruder.
class MachineDiscovery {
public:
    static constexpr size_t motor_keys = 6;  // alpha..zeta actuator keys
    enum class Status : uint8_t {
        Ok, InvalidInventory, UnclassifiedGroup, InvalidName, NameCollision, Capacity, Registry
    };
    // adapter_index = source << 8 | index into that inventory list.
    enum class Source : uint8_t { Axis = 1, Motor = 2, Instance = 3, Voltage = 4, Endstop = 5 };
    struct Motor {
        uint8_t key;         // actuator key index, alpha = 0
        uint8_t master_key;  // equals key unless this motor is slaved
        bool extruder;       // flagged by an extruder (actuator A_AXIS + tool_id)
    };
    struct Instance {
        const char *group;   // Module group name, exactly as registered
        const char *name;    // instance name, empty for singleton modules
        bool output;         // switch: has an output pin
        uint8_t tool_id;     // extruder: selects actuator A_AXIS + tool_id
    };
    struct Endstop {
        const char *name;    // endstops section entry name (minx, max_y, ...)
        uint8_t axis_index;  // 0 = X
    };
    struct Inventory {
        const Motor *motors;
        size_t motor_count;
        const Instance *instances;
        size_t instance_count;
        const char *const *voltages;
        size_t voltage_count;
        const Endstop *endstops{nullptr};  // T10; in Endstops::endstops order
        size_t endstop_count{0};
    };
    struct Result {
        Status status{Status::InvalidInventory};
        size_t count{0};
        ResourceRegistry::Status registry{ResourceRegistry::Status::NotReady};
        char diagnostic[128]{};
    };

    static Source source_of(uint16_t adapter_index) { return static_cast<Source>(adapter_index >> 8); }
    static uint8_t index_of(uint16_t adapter_index) { return static_cast<uint8_t>(adapter_index & 0xff); }
    // The registry id of a module instance name (lowercase; "-", " ", "." become "_").
    static bool contract_id(const char *name, char (&out)[33]);

    // Rebuilds the registry. On any failure the registry is left not ready.
    Result discover(const Inventory &inventory, ResourceRegistry &registry);

private:
    struct Entry {
        const char *family;
        char id[33];
        const char *parent_family;
        char parent[33];
        const char *original;  // configured name, for collision diagnostics
        uint16_t adapter_index;
    };
    bool add(Result &result, const char *family, const char *name, const char *parent_family,
             const char *parent, uint16_t adapter_index);
    Entry entries_[ResourceRegistry::capacity]{};
    ResourceRegistry::Registration registrations_[ResourceRegistry::capacity]{};
    size_t count_{0};
};
