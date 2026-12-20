#pragma once

#include <cstddef>
#include <cstdint>

#include "CommandContracts.h"
#include "MotionCore.h"
#include "OperationState.h"

// ROS extruders, tools and machine cycles (T12), free of firmware types so it
// is tested natively. A request becomes one legacy G-code line (or a direct
// owner write) given to the Hardware binding; retract, unretract and drilling
// cycles are tracked operations that end when the planner is idle.
namespace ToolCore {
using SmoothieCommand::Status;
using MotionCore::Op;

constexpr unsigned op_capacity = 4;
constexpr unsigned max_extruders = 4;
constexpr unsigned max_values = 7;
constexpr uint32_t min_timeout_ms = 1000, max_timeout_ms = 600000, default_timeout_ms = 120000;
constexpr float hot_margin_c = 10.0F;  // RETRACT/UNRETRACT need the hotend within this of its target

enum class Service : uint8_t { Extruder = 1, Tool = 2, Cycle = 3 };
enum class Target : uint8_t { Extruder = 1, Laser = 2, Lathe = 3, Els = 4, Drilling = 5 };
// ExtruderControl.operation
constexpr uint8_t set_factor = 1, retract = 2, unretract = 3;
// ToolControl.operation
constexpr uint8_t select = 1, arm = 2, disarm = 3, set_power = 4, set_speed = 5, set_options = 6;
// Option slots: SET_FACTOR and RunCycle (drilling).
constexpr uint8_t opt_flow_percent = 0, opt_filament_diameter = 1;
constexpr uint8_t opt_x = 0, opt_y = 1, opt_z = 2, opt_r = 3, opt_f = 4, opt_q = 5, opt_p = 6;
// The option slot of `name` for a service, or -1 (not on the allowlist).
int option_slot(Service s, const char *name);

// Op.detail values.
enum Detail : uint8_t { detail_none, detail_done, detail_halted, detail_cancelled, detail_timeout };

struct ExtruderInfo {
    bool present;
    bool selected;
    uint8_t tool_id;
    bool has_hotend;
    float hotend_c, hotend_target_c;
};

class Hardware {
public:
    virtual unsigned extruder_count() const = 0;
    virtual const ExtruderInfo &extruder(unsigned i) const = 0;
    virtual bool laser_present() const = 0;
    virtual bool cycles_present() const = 0;
    virtual bool halted() const = 0;
    virtual bool idle() const = 0;          // planner empty, no other operation running
    virtual bool homed_xyz() const = 0;
    virtual bool dispatch(const char *line) = 0;  // one legacy G-code line
    virtual void hold(bool on) = 0;         // feed hold (cancel, timeout)
    virtual bool holding() const = 0;       // decelerated and held
    virtual void discard() = 0;             // drop queued motion, only once held or idle
    virtual void set_flow(unsigned extruder, float fraction) = 0;  // extruder multiplier
    virtual void set_laser_scale(float fraction) = 0;
    virtual bool dwell_in_seconds() const { return true; }  // drilling dwell_units S (P: milliseconds)

protected:
    ~Hardware() = default;
};

struct Request {
    Service service;
    Target target;
    uint8_t index;       // extruder index
    uint8_t operation;
    float power;         // ToolControl.power
    uint8_t have;        // bit n: values[n] given
    float values[max_values];
    uint32_t timeout_ms; // RunCycle; 0: default
};

class Core {
public:
    explicit Core(Hardware &hw) : hw_(hw) {}
    // op_id is set for tracked operations (retract, unretract, cycle).
    Status apply(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    void step(uint64_t now_ms);  // completes, times out or aborts the running operation
    Status cancel(uint64_t op_id, uint64_t now_ms);
    const Op *find(uint64_t op_id) const;
    const Op *history() const { return ops_; }  // op_capacity entries
    bool active() const;
    bool retracted(unsigned extruder) const { return extruder < max_extruders && retracted_[extruder]; }
    float laser_scale() const { return laser_scale_; }
    float flow(unsigned extruder) const { return extruder < max_extruders ? flow_[extruder] : 1.0F; }

private:
    Status extruder(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    Status tool(const Request &r);
    Status cycle(const Request &r, uint64_t &next_op, uint64_t now_ms, uint64_t &op_id);
    Status start(MotionCore::Family f, uint64_t &next_op, uint64_t now_ms, uint32_t timeout_ms, uint64_t &op_id);
    Op *slot(uint64_t op_id);
    void finish_stop(uint64_t now_ms);
    void end(Op &op, OperationState::Event e, Status result, uint8_t detail, uint64_t now_ms);
    Hardware &hw_;
    Op ops_[op_capacity]{};
    unsigned next_slot_{0};
    uint64_t running_{0};
    uint64_t deadline_ms_{0};
    uint8_t stopping_{0};  // 1 cancel, 2 timeout: held, then discarded
    int retract_target_{-1};
    bool retract_value_{false};
    bool retracted_[max_extruders]{};
    float flow_[max_extruders]{1.0F, 1.0F, 1.0F, 1.0F};
    float laser_scale_{1.0F};
    char line_[96]{};
};
}  // namespace ToolCore
