#include "RosAdmission.h"

#include "RosConfiguration.h"

RosAdmissionInput RosAdmissionInput::from_configuration(const RosConfigurationResult &configuration)
{
    RosAdmissionInput input;
    input.config_valid = configuration.valid;
    // An invalid parse already carries disabled settings; do not trust its flags.
    input.enabled = configuration.valid && configuration.configuration.enabled;
    input.allow_control = input.enabled && configuration.configuration.allow_control;
    return input;
}

RosAdmission RosAdmission::decide(const RosAdmissionInput &in)
{
    if (!in.config_valid) return {RosMode::Unavailable, "invalid [micro-ros] configuration"};
    if (!in.enabled) return {RosMode::Off, "micro-ROS disabled"};
    if (!in.network_configured) return {RosMode::Unavailable, "networking not configured"};
    if (!in.machine_configured) return {RosMode::Diagnostics, "machine configuration failed"};
    if (in.config_errors_reported) return {RosMode::Diagnostics, "configuration reported errors"};
    if (in.firmware_update_failed) return {RosMode::Diagnostics, "boot-time firmware update failed"};
    if (!in.discovery_ok) return {RosMode::Diagnostics, "resource discovery failed"};
    if (!in.identity_ok) return {RosMode::ReadOnly, "no healthy boot id"};
    if (!in.allow_control) return {RosMode::ReadOnly, "control not allowed by configuration"};
    return {RosMode::Control, "control admissible"};
}

const char *ros_mode_name(RosMode mode)
{
    switch (mode) {
        case RosMode::Off: return "off";
        case RosMode::Unavailable: return "unavailable";
        case RosMode::Diagnostics: return "diagnostics";
        case RosMode::ReadOnly: return "read-only";
        case RosMode::Control: return "control";
    }
    return "unknown";
}
