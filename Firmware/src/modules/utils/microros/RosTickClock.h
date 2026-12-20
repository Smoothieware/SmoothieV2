#pragma once

#include <cstdint>

// Convert a consistent FreeRTOS timeout-state snapshot to milliseconds.
// The board uses 32-bit ticks at 1 kHz. The caller must obtain both fields
// together via the kernel's task-context API and verify that configuration;
// this value is monotonic scheduler time, not a synchronized ROS timestamp.
class RosTickClock {
public:
    static uint64_t milliseconds(uint32_t overflow_count, uint32_t tick)
    {
        return (static_cast<uint64_t>(overflow_count) << 32) | tick;
    }
};
