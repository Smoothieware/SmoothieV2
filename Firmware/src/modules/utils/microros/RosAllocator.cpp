#include "RosAllocator.h"
#ifdef SMOOTHIE_MICROROS
#include "RosMemory.h"

namespace {
void *allocate(size_t size, void *state)
{
    return static_cast<RosMemory *>(state)->allocate(size);
}
void deallocate(void *pointer, void *state)
{
    static_cast<RosMemory *>(state)->deallocate(pointer);
}
void *reallocate(void *pointer, size_t size, void *state)
{
    return static_cast<RosMemory *>(state)->reallocate(pointer, size);
}
void *zero_allocate(size_t count, size_t size, void *state)
{
    return static_cast<RosMemory *>(state)->zero_allocate(count, size);
}
}

rcutils_allocator_t RosAllocator::for_memory(RosMemory &memory) noexcept
{
    if(!memory.ready()) return {};
    return {allocate, deallocate, reallocate, zero_allocate, &memory};
}
#endif
