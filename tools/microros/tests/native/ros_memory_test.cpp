#include "RosMemory.h"
#include <cstdint>
#include <cstring>
#include <limits>

int main()
{
    alignas(std::max_align_t) unsigned char storage[256]{};
    RosMemory memory(storage, sizeof storage);
    if(!memory.ready() || memory.allocate(0) != nullptr) return 1;
    auto *a = static_cast<unsigned char *>(memory.allocate(32));
    auto *b = static_cast<unsigned char *>(memory.allocate(32));
    if(a != storage || b != storage + 32 || reinterpret_cast<uintptr_t>(a) % alignof(std::max_align_t)) return 2;
    std::memset(a, 0x5a, 32); std::memset(b, 0xa5, 32);
    if(memory.reset()) return 3;
    auto *grown = static_cast<unsigned char *>(memory.reallocate(a, 64));
    if(!grown || grown == a) return 4;
    for(size_t i = 0; i < 32; ++i) if(grown[i] != 0x5a || b[i] != 0xa5) return 5;
    const auto used = memory.stats().used_bytes;
    if(memory.reallocate(grown, std::numeric_limits<size_t>::max()) || memory.stats().used_bytes != used) return 6;
    if(memory.deallocate(grown + 1) || memory.deallocate(storage + 255)) return 7;
    if(!memory.deallocate(b) || !memory.deallocate(grown) || memory.deallocate(grown)) return 8;
    if(!memory.deallocate(nullptr) || !memory.reset()) return 9;
    auto *whole = memory.allocate(256);
    if(whole != storage || memory.allocate(1) || !memory.deallocate(whole)) return 10;
    auto *zero = static_cast<unsigned char *>(memory.zero_allocate(4, 32));
    if(!zero) return 11;
    for(size_t i = 0; i < 128; ++i) if(zero[i] != 0) return 12;
    if(memory.zero_allocate(std::numeric_limits<size_t>::max(), 2) || memory.zero_allocate(0, 8)) return 13;
    auto *same = memory.reallocate(zero, 192);
    if(same != zero || memory.reallocate(same, 16) != same) return 14;
    if(memory.reallocate(same, 0) || memory.stats().used_bytes || memory.stats().active_allocations) return 15;
    RosMemory unaligned(storage + 1, 255);
    if(unaligned.ready() || unaligned.allocate(1)) return 16;
    RosMemory invalid(nullptr, 256);
    if(invalid.ready() || invalid.allocate(1)) return 17;
    if(memory.stats().high_water_bytes != 256 || memory.stats().allocation_failures < 3 || memory.stats().invalid_pointers != 3) return 18;
    {
        alignas(std::max_align_t) unsigned char large[RosMemory::max_segments * alignof(std::max_align_t) * 2]{};
        RosMemory bounded(large, sizeof large);
        void *pointers[RosMemory::max_segments]{};
        size_t count = 0;
        while(count < RosMemory::max_segments && (pointers[count] = bounded.allocate(1))) ++count;
        if(count < 2 || count == RosMemory::max_segments || bounded.stats().used_bytes >= sizeof large / 2) return 19;
        if(bounded.stats().peak_segments != RosMemory::max_segments) return 22;
        if(!bounded.deallocate(pointers[0]) || !bounded.deallocate(pointers[1])) return 20;
        if(bounded.allocate(2 * alignof(std::max_align_t)) != pointers[0]) return 21;
    }
    // The graph fixture uses 64 KiB. Exercise a split at its upper edge,
    // a shrink into the adjacent hole and an exact in-place expansion.
    alignas(std::max_align_t) static unsigned char graph[65536];
    RosMemory pool(graph, sizeof graph);
    const size_t last = sizeof graph - RosMemory::alignment;
    if(pool.allocate(last) != graph || pool.allocate(1) != graph + last) return 23;
    if(!pool.deallocate(graph + last) || pool.reallocate(graph, 1) != graph) return 24;
    if(pool.reallocate(graph, sizeof graph) != graph || pool.stats().used_bytes != sizeof graph) return 25;
    if(!pool.deallocate(graph) || pool.allocate(sizeof graph) != graph) return 26;
    if(sizeof(RosMemory) > (2 * RosMemory::max_segments + 12) * sizeof(size_t)) return 27;
    return 0;
}
