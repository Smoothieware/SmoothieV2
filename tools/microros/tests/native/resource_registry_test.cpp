#include "ResourceRegistry.h"
#include <array>
#include <cstring>
#include <cstdlib>
#include <new>
#include <string>

static bool track_allocations;
static size_t allocation_count;
void *operator new(size_t bytes)
{
    if (track_allocations) ++allocation_count;
    if (void *memory = std::malloc(bytes ? bytes : 1)) return memory;
    throw std::bad_alloc();
}
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, size_t) noexcept { std::free(memory); }

int main()
{
    track_allocations = true;
    ResourceRegistry registry;
    if (registry.page(0, 0, "").status != ResourceRegistry::Status::NotReady) return 1;
    if (registry.build({nullptr, 0}) != ResourceRegistry::Status::Ok) return 2;
    auto empty = registry.page(0, 0, "");
    if (empty.status != ResourceRegistry::Status::Ok || empty.total || empty.count || empty.more || !empty.generation) return 3;

    const ResourceRegistry::Registration machine[] = {
        {"motor_slave", "motor", "axis", "axis_x", 1},
        {"heater_bed", "temperature", "", "", 0},
        {"extruder_tool", "tool", "", "", 0},
        {"axis_x", "axis", "", "", 0},
        {"heater_nozzle", "temperature", "tool", "extruder_tool", 1},
    };
    if (registry.build({machine, 5}) != ResourceRegistry::Status::Ok) return 4;
    auto page = registry.page(0, 0, "");
    if (page.status != ResourceRegistry::Status::Ok || page.total != 5 || page.count != 4 || !page.more ||
        page.next_cursor != 4 || std::strcmp(page.records[0].id, "axis_x") ||
        std::strcmp(page.records[1].id, "motor_slave")) return 5;  // sorted by family, then id
    auto second = registry.page(page.generation, 4, "");
    if (second.count != 1 || second.more || std::strcmp(second.records[0].id, "extruder_tool")) return 5;
    auto handle = registry.find("motor", "motor_slave", page.generation);
    const auto *resolved = registry.resolve(handle.handle);
    if (handle.status != ResourceRegistry::Status::Ok || !resolved || resolved->adapter_index != 1 ||
        std::strcmp(page.records[1].parent, "axis_x") || std::strcmp(page.records[1].parent_family, "axis")) return 6;
    auto heaters = registry.page(page.generation, 0, "temperature");
    if (heaters.total != 2 || heaters.count != 2 || std::strcmp(heaters.records[0].id, "heater_bed")) return 7;
    if (registry.find("motor", "missing", page.generation).status != ResourceRegistry::Status::NotConfigured) return 8;
    if (registry.find("axis", "motor_slave", page.generation).status != ResourceRegistry::Status::NotConfigured) return 31;
    if (registry.page(page.generation, 6, "").status != ResourceRegistry::Status::InvalidCursor) return 9;
    if (registry.page(0, 1, "").status != ResourceRegistry::Status::StaleGeneration) return 10;

    // A configured name may repeat across families (extruder and heater "hotend").
    const ResourceRegistry::Registration shared[] = {{"hotend", "tool", "", "", 0}, {"hotend", "temperature", "", "", 1}};
    if (registry.build({shared, 2}) != ResourceRegistry::Status::Ok) return 32;
    auto tool = registry.find("tool", "hotend", registry.page(0, 0, "").generation);
    if (tool.status != ResourceRegistry::Status::Ok || registry.resolve(tool.handle)->adapter_index != 0) return 33;
    // Stock configuration: heater parented to the extruder of the same name.
    const ResourceRegistry::Registration stock[] = {{"hotend", "extruder", "", "", 0},
                                                    {"hotend", "temperature", "extruder", "hotend", 1}};
    if (registry.build({stock, 2}) != ResourceRegistry::Status::Ok) return 34;
    // The descriptor publishes only the parent id: it must be unambiguous among
    // the parent families used by the child family (motor: axis or extruder).
    const ResourceRegistry::Registration ambiguous[] = {{"x", "axis", "", "", 0}, {"x", "extruder", "", "", 1},
        {"alpha", "motor", "axis", "x", 0}, {"delta", "motor", "extruder", "x", 1}};
    if (registry.build({ambiguous, 4}) != ResourceRegistry::Status::InvalidParent) return 36;
    const ResourceRegistry::Registration wrong_family[] = {{"hotend", "extruder", "", "", 0},
                                                           {"alpha", "motor", "axis", "hotend", 0}};
    if (registry.build({wrong_family, 2}) != ResourceRegistry::Status::InvalidParent) return 37;
    const ResourceRegistry::Registration half_parent[] = {{"alpha", "motor", "axis", "", 0}};
    if (registry.build({half_parent, 1}) != ResourceRegistry::Status::InvalidParent) return 38;
    if (registry.build({machine, 5}) != ResourceRegistry::Status::Ok) return 35;
    handle = registry.find("motor", "motor_slave", registry.page(0, 0, "").generation);
    const ResourceRegistry::Registration duplicates[] = {{"same", "axis", "", "", 0}, {"same", "axis", "", "", 1}};
    if (registry.build({duplicates, 2}) != ResourceRegistry::Status::Duplicate) return 11;
    if (registry.resolve(handle.handle) || registry.page(0, 0, "").status != ResourceRegistry::Status::NotReady) return 12;

    const ResourceRegistry::Registration invalid[] = {{"Bad_Name", "axis", "", "", 0}};
    if (registry.build({invalid, 1}) != ResourceRegistry::Status::InvalidName) return 13;
    const ResourceRegistry::Registration missing_parent[] = {{"child", "motor", "axis", "absent", 0}};
    if (registry.build({missing_parent, 1}) != ResourceRegistry::Status::InvalidParent) return 14;
    const ResourceRegistry::Registration cycle[] = {{"first", "tool", "tool", "second", 0}, {"second", "tool", "tool", "first", 0}};
    if (registry.build({cycle, 2}) != ResourceRegistry::Status::InvalidParent) return 15;

    std::array<std::string, 65> names;
    std::array<ResourceRegistry::Registration, 65> many{};
    track_allocations = false; // Fixture storage is not part of the registry.
    for (size_t i = 0; i < many.size(); ++i) {
        names[i] = "resource_" + std::to_string(100 + i);
        many[i] = {names[i].c_str(), i < 32 ? "input" : "output", "", "", static_cast<uint16_t>(i)};
    }
    track_allocations = true;
    if (registry.build({many.data(), 65}) != ResourceRegistry::Status::Capacity) return 16;
    if (registry.build({many.data(), 64}) != ResourceRegistry::Status::Ok) return 17;
    // A caller can retain a page across a rebuild, including parent names.
    if (std::strcmp(page.records[1].parent, "axis_x") || std::strcmp(page.records[1].parent_family, "axis")) return 39;
    auto first = registry.page(0, 0, "");
    if (registry.family(first.generation + 1, "input").first ||
        registry.family(first.generation, "bad.family").first) return 43;
    auto missing = registry.family(first.generation, "missing");
    if (!missing.first || missing.begin() != missing.end()) return 44;
    unsigned seen = 0;
    for (const auto &entry : registry.family(first.generation, "output")) {
        if (entry.adapter_index != 32 + seen++) return 45;
    }
    if (seen != 32) return 46;
    if (first.count != 4 || first.total != 64 || !first.more || first.next_cursor != 4) return 18;
    for (uint16_t cursor = 4; cursor < 64; cursor += 4) {
        auto next = registry.page(first.generation, cursor, "");
        if (next.count != 4 || next.total != 64 || next.more != (cursor < 60) || next.next_cursor != cursor + 4 ||
            std::strcmp(next.records[0].id, names[cursor].c_str())) return 19;
    }
    auto inputs = registry.page(first.generation, 0, "input");
    if (inputs.count != 4 || inputs.total != 32 || !inputs.more || inputs.next_cursor != 4) return 25;
    auto next_inputs = registry.page(first.generation, inputs.next_cursor, "input");
    if (next_inputs.count != 4 || std::strcmp(next_inputs.records[0].id, "resource_104")) return 26;
    auto outputs = registry.page(first.generation, 0, "output");
    if (outputs.count != 4 || outputs.total != 32 || std::strcmp(outputs.records[0].id, "resource_132")) return 27;
    auto absent_family = registry.page(first.generation, 0, "temperature");
    if (absent_family.count || absent_family.total || absent_family.more) return 28;
    if (registry.page(first.generation, 0, "bad.family").status != ResourceRegistry::Status::InvalidName) return 29;
    for (uint16_t cursor = 0; cursor <= 64; ++cursor) {
        for (const char *family : {"", "input", "output", "absent"}) {
            const auto part = registry.page(first.generation, cursor, family);
            unsigned total = 0, count = 0, next = 64;
            for (unsigned i = 0; i < 64; ++i) {
                if (*family && std::strcmp(family, many[i].family)) continue;
                ++total;
                if (i < cursor) continue;
                if (count < ResourceRegistry::page_capacity) {
                    if (part.records[count++].adapter_index != i) return 42;
                } else if (next == 64) next = i;
            }
            if (part.total != total || part.count != count || part.next_cursor != next ||
                part.more != (next < 64) || part.status != ResourceRegistry::Status::Ok) return 40;
        }
    }
    // Names in the registry are copies, not borrowed pointers into configuration.
    track_allocations = false;
    names[0] = "changed";
    track_allocations = true;
    if (registry.find("input", "resource_100", first.generation).status != ResourceRegistry::Status::Ok) return 20;
    if (registry.build({nullptr, 1}) != ResourceRegistry::Status::InvalidView) return 21;
    if (registry.page(first.generation, 0, "").status != ResourceRegistry::Status::NotReady) return 22;
    if (registry.build({machine, 5}) != ResourceRegistry::Status::Ok) return 23;
    if (registry.page(first.generation, 0, "").status != ResourceRegistry::Status::StaleGeneration) return 24;
    if (sizeof(ResourceRegistry) > 4608) return 41;
    if (allocation_count) return 30;
    return 0;
}
