#pragma once

#include <cstdint>

#include "CommandContracts.h"
#include "OperationState.h"

// ROS motion adapter core (T07). Pure: no FreeRTOS, ROS or Robot headers; the
// firmware binding (MotionBinding.cpp) implements Machine over Robot,
// Conveyor, StepTicker and Endstops. Runs in the command context only.
//
// Moves are absolute machine coordinates in SI (metres, radians), converted
// to the machine's native units (millimetres, degrees) and appended as
// segments through the shared planner without touching G-code modal state.
// The adapter never blocks: segments are appended from step() while the
// planner has room. Completion is reported only after the machine is idle
// with every segment of the operation appended, so it never precedes the
// final step (a later queued move can delay an earlier move's report).
namespace MotionCore {

constexpr unsigned max_axes = 6;
constexpr unsigned op_capacity = 16;    // operation history (ring)
constexpr unsigned queue_capacity = 8;  // accepted moves not yet fully appended

struct AxisInfo {
    bool present;
    bool rotary;           // native unit degrees, SI radians; else mm / metres
    float max_rate;        // native units per second, <= 0: no limit known
    float min_pos, max_pos;  // native travel; min > max: no limit configured
};

// Machine boundary. Positions are native machine coordinates (after the
// origin convention, before compensation and kinematics).
class Machine {
public:
    virtual ~Machine() = default;
    virtual const AxisInfo &axis(unsigned i) const = 0;
    virtual void position(float *native) const = 0;   // last requested, max_axes entries
    virtual bool must_home() const = 0;               // configured must-home and not homed
    virtual bool halted() const = 0;
    virtual bool room() const = 0;                    // planner can take one segment now
    virtual unsigned segments(const float *from, const float *to, float rate) const = 0;  // >= 1
    // Appends one segment; NaN entries keep that axis. False: not appended.
    virtual bool append(const float *delta, float rate) = 0;
    virtual bool idle() const = 0;                    // queue empty and no motor moving
    virtual void feed_hold(bool on) = 0;
    virtual bool holding() const = 0;                 // decelerated and stopped mid-block
    virtual void discard() = 0;                       // drop held block and queue, resync position
    // Configured homing for the axis mask; blocks the command context
    // cooperatively. Returns the mask of axes homed afterwards.
    virtual uint8_t home(uint8_t mask) = 0;
    virtual uint8_t homed_mask() const = 0;
    virtual void arm(bool on) = 0;                    // ROS-owned motion live (safety supervisor)
    virtual float feed_override() const = 0;          // percent of the programmed feed, 100 = as programmed
    virtual void set_feed_override(float percent) = 0;  // M220 S<percent>
    // Redefines one axis position without moving (G92.4 for X Y Z, the
    // actuator reset for A B C); native units, machine coordinates.
    virtual void set_position(unsigned axis, float native) = 0;
};

// Bounds of the ROS feed override: tighter than M220, which accepts 10 to
// 1000 percent, so a faulty client cannot multiply every feed by ten.
constexpr double min_feed_override_percent = 10.0, max_feed_override_percent = 200.0;

enum class Family : uint8_t { Move = 1, Home = 2, HeaterWait = 3, HeaterAutotune = 4, Probe = 5, Level = 6, Extruder = 7, Cycle = 8, Job = 9, Gcode = 10 };  // shared operation record (T09: HeaterCore)

struct Op {
    uint64_t id;            // 0 = unused
    Family family;
    OperationState::State state;
    SmoothieCommand::Status result;
    uint64_t started_ms, ended_ms;
    uint8_t axes;           // targeted / requested axis mask
    uint8_t homed;          // Home: axes homed afterwards
    bool position_known;
    uint8_t detail;         // family-specific outcome code (ProbeCore::Detail)
    float value;            // family-specific result (probe: distance moved to contact, mm)
};

struct Target {
    uint8_t axis;           // index 0..5 (x y z a b c)
    double position;        // SI
};

struct MoveRequest {
    Target targets[max_axes];
    double linear_speed;    // m/s
    double angular_speed;   // rad/s
    // Arc in the X-Y plane (G17) ending at the x and y targets, which must both
    // be given. 0: straight line; 1 clockwise, 2 counter-clockwise (seen from +Z).
    // The centre is absolute, machine frame, metres. Other axes are linear
    // (helix). Start and end equal: a full circle.
    double center_x, center_y;
    uint32_t max_duration_ms;  // 0: none; else the planned duration must fit
    uint8_t count;
    uint8_t arc_direction;
};
constexpr uint8_t arc_none = 0, arc_clockwise = 1, arc_counterclockwise = 2;

struct PositionRequest {
    Target targets[max_axes];
    uint8_t count;
};

struct Snapshot {
    float requested[max_axes];  // native
    uint64_t accepted_fence, completed_fence;
    bool held, stopping;
    uint8_t homed;
};

class Core {
public:
    explicit Core(Machine &machine) : m_(machine) {}

    // Validates everything before any side effect; on Ok the operation is
    // Accepted and *op_id set. Nothing is appended here.
    SmoothieCommand::Status submit_move(const MoveRequest &r, uint64_t op_id, uint64_t now_ms);
    SmoothieCommand::Status submit_home(uint8_t mask, uint64_t op_id, uint64_t now_ms);
    // HOLD / RESUME / STOP for a live operation of this core. A finished or
    // unknown operation is Conflict / Invalid: an old cancel never touches
    // another operation.
    SmoothieCommand::Status hold(uint64_t op_id);
    SmoothieCommand::Status resume(uint64_t op_id);
    SmoothieCommand::Status stop(uint64_t op_id);
    // Immediate, no operation record. Feed override works while moving or
    // held; set_position needs an idle planner and no live ROS operation
    // (Busy otherwise). Neither marks any axis homed.
    SmoothieCommand::Status set_feed_override(double percent);
    SmoothieCommand::Status set_position(const PositionRequest &r);

    // Command context, every pass: appends segments, advances hold/stop and
    // completion. A pending home runs here (blocking, cooperative).
    void step(uint64_t now_ms);
    // Any halt (local or supervisor): every live operation is aborted and
    // nothing more is appended, also after M999.
    void on_halt(uint64_t now_ms);

    const Op *find(uint64_t op_id) const;
    Snapshot snapshot() const;
    bool busy() const { return live_count() != 0; }
    const Op *history() const { return ops_; }  // op_capacity entries

private:
    struct Pending {
        uint64_t op;
        float target[max_axes];  // native end point (untargeted axes keep their start)
        float from[max_axes];    // native start point
        float rate;              // native units per second along the move
        uint16_t segments, done;
        // Arc: X-Y point k of n is centre + radius(k) * (cos, sin)(a0 + sweep * k / n),
        // the radius running linearly from the start's to the end's.
        bool arc;
        float cx, cy, r0, r1, a0, sweep;
    };

    Op *slot(uint64_t op_id);
    Op &record(uint64_t op_id, Family f, uint8_t axes, uint64_t now_ms);
    unsigned live_count() const;
    void finish(Op &op, OperationState::Event e, SmoothieCommand::Status s, uint64_t now_ms);
    void finish_all(OperationState::Event e, SmoothieCommand::Status s, uint64_t now_ms);

    Machine &m_;
    Op ops_[op_capacity]{};
    unsigned next_slot_{0};
    Pending queue_[queue_capacity]{};
    unsigned q_head_{0}, q_count_{0};
    uint64_t home_op_{0};
    uint8_t home_mask_{0};
    uint64_t accepted_fence_{0}, completed_fence_{0};
    bool hold_{false}, stopping_{false};
};

// SI <-> native conversion (metres <-> millimetres, radians <-> degrees).
double to_native(double si, bool rotary);
double to_si(double native, bool rotary);

}  // namespace MotionCore
