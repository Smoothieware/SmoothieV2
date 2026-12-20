/* ROS-local rcutils time implementation. This does not replace clock_gettime. */
#include <rcutils/error_handling.h>
#include <rcutils/time.h>
#include "include/smoothie_ros_clock.h"

typedef bool (*smoothie_clock_source_t)(int64_t *value);

static rcutils_ret_t read_clock(rcutils_time_point_value_t *now,
                                smoothie_clock_source_t source)
{
    RCUTILS_CHECK_ARGUMENT_FOR_NULL(now, RCUTILS_RET_INVALID_ARGUMENT);
    int64_t value = 0;
    if (!source(&value) || value < 0) {
        RCUTILS_SET_ERROR_MSG("Smoothie ROS clock is unavailable or invalid");
        return RCUTILS_RET_ERROR;
    }
    *now = value;
    return RCUTILS_RET_OK;
}

rcutils_ret_t rcutils_system_time_now(rcutils_time_point_value_t *now)
{
    return read_clock(now, smoothie_ros_clock_epoch_ns);
}

rcutils_ret_t rcutils_steady_time_now(rcutils_time_point_value_t *now)
{
    return read_clock(now, smoothie_ros_clock_steady_ns);
}

rcutils_ret_t rcutils_raw_steady_time_now(rcutils_time_point_value_t *now)
{
    return read_clock(now, smoothie_ros_clock_steady_ns);
}
