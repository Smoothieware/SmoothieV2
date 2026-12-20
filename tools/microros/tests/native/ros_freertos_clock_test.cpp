#include <cassert>
#include <cstdint>
#include "modules/utils/microros/RosFreeRtosClock.h"

BaseType_t fake_in_interrupt = 0;
BaseType_t fake_scheduler_state = taskSCHEDULER_RUNNING;
TimeOut_t fake_snapshot = {1, 5};
unsigned fake_snapshot_calls = 0;

int main()
{
    uint64_t value = 77;
    assert(!RosFreeRtosClock::monotonic_ms(nullptr));
    fake_in_interrupt = 1;
    assert(!RosFreeRtosClock::monotonic_ms(&value));
    assert(value == 77 && fake_snapshot_calls == 0);
    fake_in_interrupt = 0;
    fake_scheduler_state = 0;
    assert(!RosFreeRtosClock::monotonic_ms(&value));
    assert(value == 77 && fake_snapshot_calls == 0);
    fake_scheduler_state = taskSCHEDULER_RUNNING;
    assert(RosFreeRtosClock::monotonic_ms(&value));
    assert(value == UINT64_C(0x100000005) && fake_snapshot_calls == 1);
    fake_snapshot.xOverflowCount = -1;
    assert(!RosFreeRtosClock::monotonic_ms(&value));
    assert(value == UINT64_C(0x100000005));
}
