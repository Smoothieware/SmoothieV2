#pragma once
#ifdef SMOOTHIE_MICROROS
#include <rcutils/allocator.h>
class RosMemory;

namespace RosAllocator {
// Pass this allocator explicitly to ROS initialization. Copies borrow memory;
// the pool and its storage must outlive all entities using any copy. Calls
// belong exclusively to the ROS task, including teardown. No global heap or
// default allocator is changed here. Installing it as the default requires the
// candidate rcutils-default-allocator-state patch: upstream drops state. The
// runtime must install/restore defaults only while middleware use is quiescent.
rcutils_allocator_t for_memory(RosMemory &memory) noexcept;
}
#endif
