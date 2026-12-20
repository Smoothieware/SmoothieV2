#pragma once

#include <cstdint>
#include <istream>
#include <string>

struct RosSettings {
    bool enabled{false};
    bool allow_control{false}, allow_motion{false}, allow_heaters{false};
    bool allow_outputs{false}, allow_tools{false}, allow_jobs{false}, allow_gcode{false}, allow_config{false};
    std::string device_name, agent_address;
    uint16_t agent_port{8888}, local_port{0};
    uint32_t domain_id{0}, client_key{0}, lease_max_ms{1000};
    std::string loss_policy{"fault_halt"};
    // Configured output switches the gpio service may read and write (T11).
    static constexpr unsigned max_gpio = 8;
    std::string gpio[max_gpio];
    uint8_t gpio_count{0};
};

// Area a ROS request acts on; each has its [micro-ros] allow_* flag.
enum class RosArea : uint8_t { None, Motion, Heaters, Outputs, Tools, Jobs, Gcode, Config };
// Whether the configuration permits a request in `area`. A request that
// only removes energy (stop, hold, cancel, heater off, motor disable) always
// passes, so a client can always make the machine safer.
bool ros_area_allowed(const RosSettings &settings, RosArea area, bool reduces_hazard);

struct RosConfigurationResult {
    bool valid{false};
    RosSettings configuration{};
    std::string diagnostic;
};

class RosConfiguration {
public:
    // Parse at startup only. An invalid result always contains disabled settings.
    static RosConfigurationResult parse(std::istream &input, bool network_enabled = true);
};
