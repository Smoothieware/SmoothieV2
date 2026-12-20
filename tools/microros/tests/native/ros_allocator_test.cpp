#include "RosAllocator.h"
#include "RosMemory.h"
#include <rcutils/allocator.h>
#include <cstring>
#include <limits>

// Use the actual pinned rcutils consumer, not a copy of its callback ABI.
// Incorrect state forwarding, calloc binding or resize failure behavior must
// fail through this consumer while leaving the owning pool recoverable.
int main()
{
    alignas(std::max_align_t) unsigned char storage[256];
    std::memset(storage, 0xa5, sizeof storage);
    RosMemory memory(storage, sizeof storage);
    auto allocator = RosAllocator::for_memory(memory);
    if(!rcutils_allocator_is_valid(&allocator)) return 1;
    auto copied = allocator;
    auto *bytes = static_cast<unsigned char *>(copied.zero_allocate(4, 16, copied.state));
    if(!bytes || memory.stats().active_allocations != 1) return 2;
    for(size_t i = 0; i < 64; ++i) if(bytes[i] != 0) return 3;
    std::memset(bytes, 0x5a, 64);
    if(copied.reallocate(bytes, 512, copied.state) != nullptr) return 4;
    for(size_t i = 0; i < 64; ++i) if(bytes[i] != 0x5a) return 5;
    if(memory.stats().active_allocations != 1 || memory.reset()) return 6;
    // rcutils_reallocf frees on failure, unlike the allocator callback itself.
    if(rcutils_reallocf(bytes, 512, &copied) != nullptr) return 7;
    if(memory.stats().active_allocations || !memory.reset()) return 8;
    auto *whole = rcutils_reallocf(nullptr, 256, &copied);
    if(whole != storage || copied.allocate(1, copied.state)) return 9;
    copied.deallocate(whole, copied.state);
    if(memory.stats().used_bytes || memory.stats().invalid_pointers) return 10;
    if(copied.zero_allocate(std::numeric_limits<size_t>::max(), 2, copied.state)) return 11;
    copied.deallocate(nullptr, copied.state);
    const auto original = rcutils_get_default_allocator();
    if(!rcutils_set_default_allocator(&copied)) return 13;
    auto installed = rcutils_get_default_allocator();
    if(installed.state != &memory) return 14;
    auto *from_default = installed.allocate(256, installed.state);
    if(from_default != storage || memory.stats().active_allocations != 1) return 15;
    installed.deallocate(from_default, installed.state);
    auto restore = original;
    if(!rcutils_set_default_allocator(&restore)) return 16;
    return memory.stats().active_allocations ? 12 : 0;
}
