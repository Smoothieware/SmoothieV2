#pragma once

#include <cstdint>
#include "FreeRTOS.h"
#include "task.h"
#include "RosTickClock.h"

// This adapter is task-context only and does not provide ROS epoch time.
class RosFreeRtosClock {
public:
    static bool monotonic_ms(uint64_t *out)
    {
        static_assert(configTICK_RATE_HZ == 1000, "ROS clock requires 1 kHz ticks");
        static_assert(sizeof(TickType_t) == sizeof(uint32_t), "ROS clock requires 32-bit ticks");
        if (out == nullptr || xPortIsInsideInterrupt() != pdFALSE ||
            xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
            return false;
        }
        TimeOut_t snapshot;
        vTaskSetTimeOutState(&snapshot);
        if (snapshot.xOverflowCount < 0) {
            return false;
        }
        *out = RosTickClock::milliseconds(static_cast<uint32_t>(snapshot.xOverflowCount),
                                         static_cast<uint32_t>(snapshot.xTimeOnEntering));
        return true;
    }
};
