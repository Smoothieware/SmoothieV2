// T03 discovery cases: the classifier turns a plain machine inventory (filled by
// firmware glue from Robot, Module and the voltage monitors) into registry entries.
#include "MachineDiscovery.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using D = MachineDiscovery;

static int expect_records(const ResourceRegistry &registry, const std::vector<std::string> &expected)
{
    auto page = registry.page(0, 0, "");
    std::vector<std::string> actual;
    uint16_t cursor = 0;
    for (;;) {
        if (page.status != ResourceRegistry::Status::Ok) return 90;
        for (uint16_t i = 0; i < page.count; ++i) {
            const auto &r = page.records[i];
            actual.push_back(std::string(r.family) + "/" + r.id + (r.parent[0] ? std::string("<") + r.parent_family + "/" + r.parent : ""));
        }
        if (!page.more) break;
        cursor = page.next_cursor;
        page = registry.page(page.generation, cursor, "");
    }
    if (actual != expected) {
        for (const auto &a : actual) std::fprintf(stderr, "%s\n", a.c_str());
        return 91;
    }
    return 0;
}

static int empty_machine()
{
    D discovery;
    ResourceRegistry registry;
    auto result = discovery.discover({nullptr, 0, nullptr, 0, nullptr, 0}, registry);
    if (result.status != D::Status::Ok || result.count) return 1;
    return expect_records(registry, {});
}

static int multi_heater_slave_and_extruder()
{
    // alpha..gamma drive X..Z, delta is slaved to alpha (X), epsilon is the
    // tool 1 extruder motor (A_AXIS + tool_id), matching Robot/Extruder setup.
    const D::Motor motors[] = {{0, 0, false}, {1, 1, false}, {2, 2, false}, {3, 0, false}, {4, 4, true}};
    const D::Instance instances[] = {
        {"robot", "", false, 0}, {"conveyor", "", false, 0},
        {"temperature control", "hotend", false, 0}, {"temperature control", "bed", false, 0},
        {"extruder", "hotend", false, 1}, {"switch", "fan", true, 0}, {"switch", "door", false, 0},
        {"laser", "", false, 0}, {"endstops", "", false, 0}, {"temperature switch", "hotend_fan", false, 0},
    };
    const char *const voltages[] = {"vmotor", "vfet"};
    D discovery;
    ResourceRegistry registry;
    auto result = discovery.discover({motors, 5, instances, 10, voltages, 2}, registry);
    if (result.status != D::Status::Ok) { std::fprintf(stderr, "%s\n", result.diagnostic); return 1; }
    if (result.count != 17) return 2;
    if (int r = expect_records(registry, {
            "axis/x", "axis/y", "axis/z", "extruder/hotend", "input/door",
            "motor/alpha<axis/x", "motor/beta<axis/y", "motor/delta<axis/x", "motor/epsilon<extruder/hotend",
            "motor/gamma<axis/z", "output/fan", "rule/hotend_fan", "temperature/bed", "temperature/hotend",
            "tool/laser", "voltage/vfet", "voltage/vmotor"})) return r;
    // Adapter bindings identify the inventory entry, never a name lookup.
    auto slave = registry.find("motor", "delta", registry.page(0, 0, "").generation);
    const auto *record = registry.resolve(slave.handle);
    if (!record || D::source_of(record->adapter_index) != D::Source::Motor || D::index_of(record->adapter_index) != 3) return 3;
    auto fan = registry.find("output", "fan", registry.page(0, 0, "").generation);
    record = registry.resolve(fan.handle);
    if (!record || D::source_of(record->adapter_index) != D::Source::Instance || D::index_of(record->adapter_index) != 5) return 4;
    return 0;
}

static int name_collision()
{
    D discovery;
    ResourceRegistry registry;
    const D::Instance clash[] = {{"switch", "Spindle-Fan", true, 0}, {"switch", "spindle_fan", true, 0}};
    auto result = discovery.discover({nullptr, 0, clash, 2, nullptr, 0}, registry);
    if (result.status != D::Status::NameCollision || !std::strstr(result.diagnostic, "Spindle-Fan") ||
        !std::strstr(result.diagnostic, "spindle_fan")) return 1;
    if (registry.page(0, 0, "").status != ResourceRegistry::Status::NotReady) return 2;
    // Sanitizing alone (case and separators) is accepted and keeps the binding.
    const D::Instance mixed[] = {{"switch", "Spindle-Fan", true, 0}};
    if (discovery.discover({nullptr, 0, mixed, 1, nullptr, 0}, registry).status != D::Status::Ok) return 3;
    if (registry.find("output", "spindle_fan", registry.page(0, 0, "").generation).status != ResourceRegistry::Status::Ok) return 4;
    const D::Instance bad[] = {{"switch", "5v", true, 0}};
    result = discovery.discover({nullptr, 0, bad, 1, nullptr, 0}, registry);
    if (result.status != D::Status::InvalidName || !std::strstr(result.diagnostic, "5v")) return 5;
    const D::Instance long_name[] = {{"switch", "a23456789012345678901234567890123", true, 0}};
    if (discovery.discover({nullptr, 0, long_name, 1, nullptr, 0}, registry).status != D::Status::InvalidName) return 6;
    // The same name in two families is not a collision (stock hotend config).
    const D::Instance stock[] = {{"temperature control", "hotend", false, 0}, {"switch", "hotend", true, 0}};
    if (discovery.discover({nullptr, 0, stock, 2, nullptr, 0}, registry).status != D::Status::Ok) return 7;
    // An unknown module group is never skipped silently.
    const D::Instance unknown[] = {{"mystery", "", false, 0}};
    result = discovery.discover({nullptr, 0, unknown, 1, nullptr, 0}, registry);
    if (result.status != D::Status::UnclassifiedGroup || !std::strstr(result.diagnostic, "mystery")) return 8;
    // Singleton groups must not carry an instance name and vice versa.
    const D::Instance shape[] = {{"laser", "second", false, 0}};
    if (discovery.discover({nullptr, 0, shape, 1, nullptr, 0}, registry).status != D::Status::InvalidInventory) return 9;
    // An extruder-flagged motor needs the extruder whose tool id selects it.
    const D::Motor orphan[] = {{0, 0, false}, {1, 1, false}, {2, 2, false}, {3, 3, true}};
    result = discovery.discover({orphan, 4, nullptr, 0, nullptr, 0}, registry);
    if (result.status != D::Status::InvalidInventory || !std::strstr(result.diagnostic, "delta")) return 10;
    return 0;
}

static int capacity_65()
{
    std::vector<std::string> names;
    for (int i = 0; i < 65; ++i) names.push_back("switch_" + std::to_string(100 + i));
    std::vector<D::Instance> instances;
    for (const auto &n : names) instances.push_back({"switch", n.c_str(), true, 0});
    D discovery;
    ResourceRegistry registry;
    auto result = discovery.discover({nullptr, 0, instances.data(), 65, nullptr, 0}, registry);
    if (result.status != D::Status::Capacity || !std::strstr(result.diagnostic, "65")) return 1;
    if (registry.page(0, 0, "").status != ResourceRegistry::Status::NotReady) return 2;
    result = discovery.discover({nullptr, 0, instances.data(), 64, nullptr, 0}, registry);
    if (result.status != D::Status::Ok || result.count != 64) return 3;
    return 0;
}

// Fixture reconciliation: the Python test derives an inventory from a sample
// config.ini and compares this catalog with hand-written expectations. Input,
// one tab-separated line each: "M key master extruder", "I group name output
// tool_id", "V name". Output: one record per line, all pages in order.
static int catalog_stdin()
{
    static std::vector<D::Motor> motors;
    static std::vector<std::string> strings;  // stable storage for names
    std::vector<std::vector<std::string>> rows;
    char line[256];
    while (std::fgets(line, sizeof line, stdin)) {
        std::vector<std::string> f;
        std::string cur;
        for (const char *c = line; *c && *c != '\n'; ++c) {
            if (*c == '\t') { f.push_back(cur); cur.clear(); } else cur += *c;
        }
        f.push_back(cur);
        rows.push_back(f);
    }
    strings.reserve(rows.size() * 2);
    std::vector<D::Instance> instances;
    std::vector<const char *> voltages;
    for (const auto &f : rows) {
        if (f[0] == "M" && f.size() == 4) {
            motors.push_back({static_cast<uint8_t>(std::stoi(f[1])), static_cast<uint8_t>(std::stoi(f[2])), f[3] == "1"});
        } else if (f[0] == "I" && f.size() == 5) {
            strings.push_back(f[1]);
            const char *group = strings.back().c_str();
            strings.push_back(f[2]);
            instances.push_back({group, strings.back().c_str(), f[3] == "1", static_cast<uint8_t>(std::stoi(f[4]))});
        } else if (f[0] == "V" && f.size() == 2) {
            strings.push_back(f[1]);
            voltages.push_back(strings.back().c_str());
        } else {
            return 80;
        }
    }
    static D discovery;
    static ResourceRegistry registry;
    auto result = discovery.discover({motors.data(), motors.size(), instances.data(), instances.size(),
                                      voltages.data(), voltages.size()}, registry);
    if (result.status != D::Status::Ok) {
        std::printf("status %d %s\n", static_cast<int>(result.status), result.diagnostic);
        return 0;
    }
    auto page = registry.page(0, 0, "");
    for (;;) {
        if (page.status != ResourceRegistry::Status::Ok) return 81;
        for (uint16_t i = 0; i < page.count; ++i) {
            const auto &r = page.records[i];
            std::printf("%s/%s%s%s%s\n", r.family, r.id, r.parent[0] ? "<" : "", r.parent_family, r.parent[0] ? (std::string("/") + r.parent).c_str() : "");
        }
        if (!page.more) break;
        page = registry.page(page.generation, page.next_cursor, "");
    }
    std::printf("count %u\n", static_cast<unsigned>(result.count));
    return 0;
}

// T10: each configured endstop is an input named after its endstops
// section entry, parented to its axis; bound by its index in Endstops.
static int endstops()
{
    const D::Motor motors[] = {{0, 0, false}, {1, 1, false}, {2, 2, false}};
    const D::Endstop ends[] = {{"minx", 0}, {"max_y", 1}, {"Z-Min", 2}};
    D::Inventory inv{motors, 3, nullptr, 0, nullptr, 0};
    inv.endstops = ends;
    inv.endstop_count = 3;
    D discovery;
    ResourceRegistry registry;
    auto result = discovery.discover(inv, registry);
    if (result.status != D::Status::Ok) { std::fprintf(stderr, "%s\n", result.diagnostic); return 1; }
    if (int r = expect_records(registry, {"axis/x", "axis/y", "axis/z", "input/max_y<axis/y", "input/minx<axis/x",
                                          "input/z_min<axis/z", "motor/alpha<axis/x", "motor/beta<axis/y",
                                          "motor/gamma<axis/z"})) return r;
    auto z = registry.find("input", "z_min", registry.page(0, 0, "").generation);
    const auto *record = registry.resolve(z.handle);
    if (!record || D::source_of(record->adapter_index) != D::Source::Endstop || D::index_of(record->adapter_index) != 2) return 3;
    // An endstop on an axis the robot does not have is an invalid inventory.
    const D::Endstop bad[] = {{"mina", 3}};
    inv.endstops = bad;
    inv.endstop_count = 1;
    D again;
    ResourceRegistry r2;
    if (again.discover(inv, r2).status != D::Status::InvalidInventory) return 4;
    return 0;
}

// T11: bindings find a module from its registry id with the same mapping.
int contract_ids()
{
    char id[33];
    if (!MachineDiscovery::contract_id("Fan-1.Aux", id) || std::strcmp(id, "fan_1_aux") != 0) return 1;
    if (MachineDiscovery::contract_id("9lives", id) || MachineDiscovery::contract_id("", id)) return 2;
    if (MachineDiscovery::contract_id("a/b", id)) return 3;
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 99;
    const std::string c = argv[1];
    if (c == "registry_empty_machine") return empty_machine();
    if (c == "registry_multi_heater_slave_and_extruder") return multi_heater_slave_and_extruder();
    if (c == "registry_name_collision") return name_collision();
    if (c == "registry_endstops") return endstops();
    if (c == "contract_ids") return contract_ids();
    if (c == "registry_capacity_65") return capacity_65();
    if (c == "catalog_stdin") return catalog_stdin();
    return 98;
}
