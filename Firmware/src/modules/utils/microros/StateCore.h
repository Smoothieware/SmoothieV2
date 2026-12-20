#pragma once

#include <cstddef>
#include <cstdint>

#include "MotionCore.h"

// Machine, session and motion state for the state topics (T16), free of
// firmware types. The command thread fills a Snapshot; the ROS task turns it
// into state, motion/state, joint_states and joint_quality. EventLog finds
// operation records that changed since they were last published on
// operations/events and counts records lost before publication.
namespace StateCore {
constexpr unsigned max_axes = MotionCore::max_axes;

// MachineState.machine_state (documentation/micro-ros/topics.md).
enum Machine : uint8_t { config_error = 0, fault = 1, inactive = 2, ready = 3, running = 4, holding = 5, held = 6, stopping = 7 };
// MachineState.session_state: the lifecycle numbering; a published sample is
// always from a connected session.
enum Session : uint8_t { connected_inactive = 5, connected_active = 6 };
// MachineState.owner_class, as OutputState.owner_class.
enum Owner : uint8_t { owner_none = 0, owner_ros = 1, owner_local = 2 };

struct Inputs {
    bool config_ok;       // configuration and registry loaded
    bool halted;          // Smoothieware halt (any source)
    bool fault_latched;   // safety supervisor fault
    bool lease_live;      // a ROS client holds control
    bool deactivated;     // lifecycle DEACTIVATE for the current lease
    bool local_job;       // Player or a shell stream owns the machine
    bool machine_active;  // local motion or heating
    bool ros_busy;        // a ROS operation is live
    bool held, holding, stopping;  // ROS motion: held, decelerating to a hold, stopping
};
uint8_t machine_state(const Inputs &in);
uint8_t session_state(const Inputs &in);
uint8_t owner_class(const Inputs &in);

// Native machine units to SI: mm -> m, degrees -> rad.
double to_si(float native, bool rotary);

struct Snapshot {
    uint64_t sequence, monotonic_ms;
    uint32_t config_generation;  // settings repository
    uint8_t machine, session, owner;
    uint64_t lease_expiry_ms;  // board monotonic; 0 without a lease
    uint64_t active_op;        // latest live ROS operation, 0 none
    uint32_t fault_id;         // latched supervisor fault, 0 none
    bool control_permitted;    // allow_control and not deactivated
    uint8_t axes, rotary, homed, known;  // axis masks (x y z a b c)
    float requested[max_axes];           // native, last requested machine position
    uint8_t actuators;                   // non-extruder actuators sampled
    float steps[max_axes];               // native, actuator position from the step count
    uint16_t queued, active;             // ROS moves accepted but not appended / planner busy
    uint64_t accepted_fence, completed_fence;
    float feedrate;                      // native units per second (G-code modal), 0 unknown
    float feed_override;                 // percent of the programmed feed (M220), 100 = as programmed
    bool held, stopping, relative, inches;
};

// diagnostics: sampled on the ROS task.
struct Health {
    uint32_t heap_free, heap_min;  // bytes (newlib heap through the FreeRTOS port)
    uint32_t ros_stack_free;       // bytes, ROS task high-water mark
};

class EventLog {
public:
    static constexpr unsigned capacity = 48;  // >= operation mirror size
    // Writes up to max_out slots whose record changed since it was last
    // emitted (new record or new state). A record replaced before its last
    // state was emitted, while not terminal, counts as one overflow.
    unsigned scan(const MotionCore::Op *ops, unsigned count, unsigned *out, unsigned max_out);
    // Marks slot's current state as published and returns its event sequence.
    uint64_t emitted(const MotionCore::Op *ops, unsigned slot);
    uint64_t overflow() const { return overflow_; }

private:
    struct Seen {
        uint64_t id;
        uint8_t state;  // 0xff: not emitted yet
    };
    Seen seen_[capacity]{};
    uint64_t sequence_{0};
    uint64_t overflow_{0};
};
}  // namespace StateCore
