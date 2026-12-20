#pragma once
// Per-call work buffers of the ROS task's topic publishers and service
// handlers. Only one runs at a time and none calls another, so they share this
// storage instead of each keeping its own static (about 15 KB before).
// Startup discovery also uses it, before the ROS task exists.
#include <cstddef>
#include <new>

namespace RosScratch {
// Includes the operation event scan (48 records) and one topic at a time.
constexpr size_t bytes = 2048;

inline unsigned char *storage()
{
    alignas(std::max_align_t) static unsigned char buffer[bytes];
    return buffer;
}

// Value-initialized on each call: nothing persists between calls.
template <typename T> T &take()
{
    static_assert(sizeof(T) <= bytes, "ROS scratch buffer too small");
    static_assert(alignof(T) <= alignof(std::max_align_t), "ROS scratch alignment");
    return *new (storage()) T();
}
}  // namespace RosScratch
