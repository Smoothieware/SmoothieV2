#pragma once

#include <cstddef>
#include <cstdint>

// Where a reported position comes from. Commanded values are never reported as
// measured feedback: Smoothie has no encoders, so "current" is a step estimate.
enum class FeedbackProvenance : uint8_t { None, Command, StepEstimate, Encoder };

// Fixed-size machine state copied as one unit. Preallocated, no names or
// pointers: ids live in the ResourceRegistry, indexes match the axis order.
struct MachineState {
    static constexpr size_t max_axes = 6;
    uint32_t sequence{0};      // set by MachineSnapshot::publish
    uint64_t stamp_ms{0};      // monotonic milliseconds at capture
    uint8_t axis_count{0};
    float requested[max_axes]{};  // last requested machine position (planner target)
    float current[max_axes]{};    // actuator position derived from executed steps
    FeedbackProvenance current_provenance[max_axes]{};
    bool requested_valid{false}, current_valid{false};
};

enum class SnapshotStatus : uint8_t { Empty, Ok };
struct SnapshotResult {
    SnapshotStatus status;
    uint32_t sequence;
};

// Single writer (command context), any reader (ROS task). Lock is an RAII type:
// a FreeRTOS critical section on the board, a mutex in native tests. The copy
// under the lock is a fixed-size struct assignment, with no allocation.
template <typename Lock>
class MachineSnapshot {
public:
    void publish(const MachineState &state)
    {
        Lock lock;
        latest_ = state;
        latest_.sequence = ++sequence_;
        has_ = true;
    }

    SnapshotResult copy_latest(MachineState &out) const
    {
        Lock lock;
        if (!has_) return {SnapshotStatus::Empty, 0};
        out = latest_;
        return {SnapshotStatus::Ok, latest_.sequence};
    }

private:
    MachineState latest_{};
    uint32_t sequence_{0};
    bool has_{false};
};
