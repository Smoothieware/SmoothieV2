#include "RosConfiguration.h"
#include <sstream>
#include <cstdio>
#include <cstdlib>
#include <new>

static bool track_allocations;
static size_t largest_allocation;
void *operator new(size_t bytes)
{
    if (track_allocations && bytes > largest_allocation) largest_allocation = bytes;
    if (void *memory = std::malloc(bytes)) return memory;
    throw std::bad_alloc();
}
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, size_t) noexcept { std::free(memory); }

static bool check(const char *text, bool valid, bool enabled)
{
    std::istringstream input(text);
    auto result = RosConfiguration::parse(input);
    return result.valid == valid && result.configuration.enabled == enabled &&
           (valid || !result.diagnostic.empty());
}

int main()
{
    if (!check("[network]\nenable=true\n", true, false)) return 1;
    if (!check("[micro-ros]\nenable=false\n", true, false)) return 2;
    const char *valid = "[micro-ros]\nenable=true\ndevice_name=prime_test\n"
                        "agent_address=192.0.2.10\nagent_port=8888\nclient_key=0x1234\n";
    if (!check(valid, true, true)) return 3;
    if (!check("[micro-ros]\nenable=true\nenable=false\n", false, false)) return 4;
    if (!check("[micro-ros]\nenable=true\n[micro-ros]\nenable=false\n", false, false)) return 5;
    if (!check("[micro-ros]\nenable=maybe\n", false, false)) return 6;
    if (!check("[micro-ros]\nenable=true\nagent_port=12garbage\n", false, false)) return 7;
    if (!check("[micro-ros]\nenable=true\nagent_address=999.0.0.1\n", false, false)) return 8;
    if (!check("[micro-ros]\nallow_motions=true\n", false, false)) return 9;
    if (!check("[micro-ros]\nenable=true\ndevice_name=x\nagent_address=1.2.3.4\nclient_key=1\nallow_motion=true\n", false, false)) return 10;
    if (!check("[micro-ros]\ndomain_id=65536\n", false, false)) return 11;
    if (!check("[micro-ros]\nagent_address=1. 2.3.4\n", false, false)) return 12;
    std::istringstream input("[micro-ros]\nenable=true\ndevice_name=board_1\nagent_address=1.2.3.4\n"
                             "client_key=0x1234\nagent_port=4444\nlocal_port=1234\n"
                             "domain_id=42\nlease_max_ms=100\nallow_control=true\nallow_motion=true\n");
    auto result = RosConfiguration::parse(input);
    if (!result.valid || !result.configuration.allow_motion || result.configuration.client_key != 0x1234 ||
        result.configuration.agent_port != 4444 || result.configuration.local_port != 1234 ||
        result.configuration.domain_id != 42 || result.configuration.lease_max_ms != 100) return 13;
    if (!check("[micro-ros]\ndevice_name=Bad_Name\n", false, false)) return 14;
    if (!check("[micro-ros]\ndevice_name=1board\n", false, false)) return 15;
    if (!check("[micro-ros]\ndevice_name=_board\n", false, false)) return 16;
    if (!check("[micro-ros output.coolant]\naccess=control\n", false, false)) return 17;
    std::istringstream nonnetwork(valid);
    auto without_network = RosConfiguration::parse(nonnetwork, false);
    if (without_network.valid || without_network.configuration.enabled) return 18;
    std::istringstream failed(valid);
    failed.setstate(std::ios::failbit);
    auto unreadable = RosConfiguration::parse(failed);
    if (unreadable.valid || unreadable.configuration.enabled) return 19;
    std::istringstream oversized("[micro-ros]\n" + std::string(8192, 'x') + "=true\n");
    track_allocations = true;
    auto too_long = RosConfiguration::parse(oversized);
    track_allocations = false;
    if (too_long.valid || largest_allocation > 4096) return 20;
    if (!check("[micro-ros]\nlease_max_ms=2001\n", false, false)) return 21;
    if (!check("[micro-ros]\nlease_max_ms=0\n", false, false)) return 22;
    if (!check("[micro-ros]\nlease_max_ms=2000\n", true, false)) return 23;
    std::istringstream embedded_zero(std::string("[micro-ros]\nagent_port=8888") + '\0' + "garbage\n");
    auto binary_number = RosConfiguration::parse(embedded_zero);
    if (binary_number.valid || binary_number.configuration.enabled) return 24;
    if (!check("[micro-ros]\ndomain_id=\v+1\n", false, false)) return 25;
    if (!check("[micro-ros]\nagent_port=\f+8888\n", false, false)) return 26;
    if (!check("[micro-ros]\nclient_key=\v-4294967295\n", false, false)) return 27;
    if (!check("[micro-ros]\ndomain_id=232\n", true, false)) return 28;
    if (!check("[micro-ros]\ndomain_id=233\n", false, false)) return 29;
    if (!check("[micro-ros]\ndomain_id=32767\n", false, false)) return 30;
    // Per-area permission (T10 finding): each allow_* flag gates its area;
    // requests that only remove energy (stop, cancel, heater off) always pass.
    RosSettings s;
    s.allow_control = true;
    if (!ros_area_allowed(s, RosArea::None, false)) return 31;
    if (ros_area_allowed(s, RosArea::Motion, false) || ros_area_allowed(s, RosArea::Heaters, false)) return 32;
    if (!ros_area_allowed(s, RosArea::Motion, true) || !ros_area_allowed(s, RosArea::Heaters, true)) return 33;
    s.allow_motion = true;
    if (!ros_area_allowed(s, RosArea::Motion, false) || ros_area_allowed(s, RosArea::Heaters, false)) return 34;
    s.allow_heaters = true;
    s.allow_motion = false;
    if (ros_area_allowed(s, RosArea::Motion, false) || !ros_area_allowed(s, RosArea::Heaters, false)) return 35;
    if (ros_area_allowed(s, RosArea::Outputs, false) || ros_area_allowed(s, RosArea::Tools, false) ||
        ros_area_allowed(s, RosArea::Jobs, false) || ros_area_allowed(s, RosArea::Gcode, false)) return 36;
    s.allow_outputs = s.allow_tools = s.allow_jobs = s.allow_gcode = true;
    if (!ros_area_allowed(s, RosArea::Outputs, false) || !ros_area_allowed(s, RosArea::Tools, false) ||
        !ros_area_allowed(s, RosArea::Jobs, false) || !ros_area_allowed(s, RosArea::Gcode, false)) return 37;
    // T11: GPIO allowlist names configured output switches, at most 8, no duplicates.
    {
        std::istringstream in("[micro-ros]\ngpio=led1, aux_out\n");
        auto r = RosConfiguration::parse(in);
        if (!r.valid || r.configuration.gpio_count != 2 || r.configuration.gpio[0] != "led1" ||
            r.configuration.gpio[1] != "aux_out") return 38;
    }
    if (!check("[micro-ros]\ngpio=PA0\n", false, false)) return 39;
    if (!check("[micro-ros]\ngpio=a,a\n", false, false)) return 40;
    if (!check("[micro-ros]\ngpio=a,b,c,d,e,f,g,h,i\n", false, false)) return 41;
    if (!check("[micro-ros]\ngpio=a,,b\n", false, false)) return 42;
    return 0;
}
