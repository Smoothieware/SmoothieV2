#include <cstdint>
#include <limits>
#include "smoothie_ros_clock.h"
#include "modules/utils/microros/RosFreeRtosClock.h"

extern "C" bool smoothie_ros_clock_steady_ns(int64_t *value)
{
    if (value == nullptr) return false;
    uint64_t milliseconds = 0;
    if (!RosFreeRtosClock::monotonic_ms(&milliseconds) ||
        milliseconds > static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000000)) {
        return false;
    }
    *value = static_cast<int64_t>(milliseconds * 1000000);
    return true;
}

extern "C" bool smoothie_ros_clock_epoch_ns(int64_t *value)
{
    /* No UTC source is qualified yet; never label local RTC time as UTC. */
    (void)value;
    return false;
}
