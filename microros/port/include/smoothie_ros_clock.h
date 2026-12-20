#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Return false without exposing a value when the source is unavailable.
 * Steady time is independent of synchronization. Epoch time is UTC and must
 * remain unavailable until a synchronization source has been validated. */
bool smoothie_ros_clock_steady_ns(int64_t *value);
bool smoothie_ros_clock_epoch_ns(int64_t *value);

#ifdef __cplusplus
}
#endif
