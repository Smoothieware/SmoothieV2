#include <cassert>
#include <cstdint>
#include "smoothie_ros_clock.h"
#include "FreeRTOS.h"
#include "task.h"

BaseType_t fake_in_interrupt = 0;
BaseType_t fake_scheduler_state = taskSCHEDULER_RUNNING;
TimeOut_t fake_snapshot = {1, 5};
unsigned fake_snapshot_calls = 0;

int main()
{
    int64_t value = 77;
    assert(!smoothie_ros_clock_steady_ns(nullptr));
    assert(smoothie_ros_clock_steady_ns(&value));
    assert(value == INT64_C(4294967301) * 1000000);
    fake_in_interrupt = 1;
    value = 77;
    assert(!smoothie_ros_clock_steady_ns(&value) && value == 77);
    fake_in_interrupt = 0;
    fake_snapshot.xOverflowCount = INT32_MAX;
    assert(!smoothie_ros_clock_steady_ns(&value) && value == 77);
    assert(!smoothie_ros_clock_epoch_ns(nullptr));
    assert(!smoothie_ros_clock_epoch_ns(&value) && value == 77);
}
