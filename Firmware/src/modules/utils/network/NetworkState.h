#pragma once
#include <cstdint>

// Value transitions are independent of the network stack. Network.cpp owns
// serialization around its shared instance; consumers receive copies.
namespace SmoothieNetwork {
struct Snapshot {
    uint32_t generation{0}, ipv4{0};
    bool up{false}, aborted{false}, exhausted{false};
};

inline Snapshot observe(Snapshot previous, bool up, uint32_t ipv4)
{
    if (previous.aborted || previous.exhausted) return previous;
    up = up && ipv4 != 0 && ipv4 != UINT32_MAX;
    if (!up) ipv4 = 0;
    if (previous.up == up && previous.ipv4 == ipv4) return previous;
    if (previous.generation == UINT32_MAX) {
        previous.up = false;
        previous.ipv4 = 0;
        previous.exhausted = true;
        return previous;
    }
    ++previous.generation;
    previous.up = up;
    previous.ipv4 = ipv4;
    return previous;
}

inline Snapshot abort(Snapshot previous)
{
    previous = observe(previous, false, 0);
    previous.aborted = true;
    return previous;
}

// The current network state for the ROS task (Network.cpp; unit-test images,
// which leave out the network module, link a test double).
Snapshot current_snapshot();
}
