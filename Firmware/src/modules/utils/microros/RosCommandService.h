#pragma once

#ifdef SMOOTHIE_MICROROS
#include <cstdint>

#include "CommandInbox.h"
#include "RosBoardStack.h"

// ROS-task side of the command path for the services that work before any
// module adapter exists: GetInfo (boot identity and capacities), GetRequest
// (retained outcomes) and Control (lease acquire/renew/release through the
// inbox). Every other service still answers NOT_READY.
class RosCommandService {
public:
    struct Info {
        const char *firmware_version;
        const char *board_variant;
        uint32_t registry_generation;
        uint16_t resource_count;
        uint32_t config_generation;
        uint32_t default_lease_ms;  // for a Control request with no duration: min(1000, configured maximum)
    };

    RosCommandService(CommandInbox &inbox, const uint8_t *boot_id, const Info &info, uint64_t (*now_ms)());

    // Installs the handlers; on the ROS task, before the session starts.
    void install(RosBoardStack &stack);

    static constexpr uint16_t interface_major = 1, interface_minor = 0;

private:
    static bool get_info(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool get_request(void *self, rcl_service_t *service, unsigned char *buffer);
    static bool control(void *self, rcl_service_t *service, unsigned char *buffer);

    CommandInbox &inbox_;
    const uint8_t *boot_id_;
    Info info_;
    uint64_t (*now_ms_)();
};
#endif
