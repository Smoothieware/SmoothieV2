#pragma once

#include <cstdint>

struct RosConfigurationResult;

// What the ROS side may do after startup. Decided once, after every module,
// post-configuration hardware setup, configuration override and boot-time
// firmware update step in main.cpp, never from a registered startup function.
enum class RosMode : uint8_t {
    Off,          // no [micro-ros] section or enable = false
    Unavailable,  // ROS cannot start: invalid ROS configuration or no network
    Diagnostics,  // machine configuration incomplete: identity and diagnostics only
    ReadOnly,     // observation only: control not allowed or no boot identity
    Control,      // mutation admissible, still subject to per-request admission
};

struct RosAdmissionInput {
    bool config_valid{false}, enabled{false}, allow_control{false};
    bool network_configured{false};
    bool machine_configured{false};      // main.cpp configuration result
    bool config_errors_reported{false};  // config_error_detected (latched ERROR: output)
    bool firmware_update_failed{false};  // flash-on-boot found an invalid image
    bool discovery_ok{false};            // registry built from the configured machine
    bool identity_ok{false};             // boot id from a healthy hardware RNG

    static RosAdmissionInput from_configuration(const RosConfigurationResult &configuration);
};

struct RosAdmission {
    RosMode mode;
    const char *reason;
    static RosAdmission decide(const RosAdmissionInput &input);
};

const char *ros_mode_name(RosMode mode);
