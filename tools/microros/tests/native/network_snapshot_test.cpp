#include "NetworkState.h"
#include <cstdint>

int main()
{
    using namespace SmoothieNetwork;
    Snapshot current{};
    if (current.up || current.generation || current.ipv4 || current.aborted || current.exhausted) return 1;
    current = observe(current, false, 0);
    if (current.generation) return 2;
    current = observe(current, true, 0x01020304);
    if (!current.up || current.generation != 1 || current.ipv4 != 0x01020304) return 3;
    current = observe(current, true, 0x01020304);
    if (current.generation != 1) return 4;
    current = observe(current, true, 0x05060708);
    if (!current.up || current.generation != 2 || current.ipv4 != 0x05060708) return 5;
    current = observe(current, false, 0x05060708);
    if (current.up || current.ipv4 || current.generation != 3) return 6;
    current = observe(current, false, 0);
    if (current.generation != 3) return 7;
    current = observe(current, true, 0);
    if (current.up || current.generation != 3) return 8;
    current = observe(current, true, 0x01020304);
    if (!current.up || current.generation != 4) return 9;
    current = abort(current);
    if (current.up || current.ipv4 || !current.aborted || current.generation != 5) return 10;
    current = observe(current, true, 0x01020304);
    if (current.up || current.generation != 5 || !current.aborted) return 11;
    current = abort(current);
    if (current.generation != 5) return 12;
    Snapshot last{};
    last.generation = UINT32_MAX;
    last.up = true;
    last.ipv4 = 0x01020304;
    last = observe(last, false, 0);
    if (last.up || last.ipv4 || !last.exhausted || last.generation != UINT32_MAX) return 13;
    last = observe(last, true, 0x01020304);
    if (last.up || !last.exhausted || last.generation != UINT32_MAX) return 14;
    Snapshot invalid{};
    invalid = observe(invalid, true, UINT32_MAX);
    if (invalid.up || invalid.ipv4 || invalid.generation) return 15;
    return 0;
}
