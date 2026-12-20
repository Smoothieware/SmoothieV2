#include <cassert>
#include <cstdint>
#include "modules/utils/microros/RosTickClock.h"

int main()
{
    // Values are milliseconds since scheduler tick zero at the 1 kHz rate.
    assert(RosTickClock::milliseconds(0u, 0u) == 0);
    assert(RosTickClock::milliseconds(0u, 0xffffffffu) == UINT64_C(0xffffffff));
    assert(RosTickClock::milliseconds(1u, 0u) == UINT64_C(0x100000000));
    assert(RosTickClock::milliseconds(1u, 5u) == UINT64_C(0x100000005));
    // Multiple wraps remain visible even with no intermediate observations.
    assert(RosTickClock::milliseconds(2u, 0u) == UINT64_C(0x200000000));
    assert(RosTickClock::milliseconds(3u, 42u) == UINT64_C(0x30000002a));
}
