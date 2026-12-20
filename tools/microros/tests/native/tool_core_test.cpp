// T12: extruder factors, retract, tool selection, laser power, drilling cycles (native, fake hardware).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ToolCore.h"

namespace {
int failures = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::printf("FAIL %s:%d %s\n", __func__, __LINE__, #c);      \
            ++failures;                                                  \
        }                                                                \
    } while (0)

using ToolCore::Service;
using ToolCore::Status;
using ToolCore::Target;
using State = OperationState::State;

struct Fake : ToolCore::Hardware {
    ToolCore::ExtruderInfo ex[2] = {{true, true, 0, true, 210.0F, 210.0F}, {true, false, 1, false, 0, 0}};
    bool laser = true, cycles = true, halt = false, is_idle = true, homed = true;
    std::vector<std::string> lines;
    int discards = 0;
    float flow_set = -1, scale_set = -1;
    unsigned extruder_count() const override { return 2; }
    const ToolCore::ExtruderInfo &extruder(unsigned i) const override { return ex[i]; }
    bool laser_present() const override { return laser; }
    bool cycles_present() const override { return cycles; }
    bool halted() const override { return halt; }
    bool idle() const override { return is_idle; }
    bool homed_xyz() const override { return homed; }
    bool dispatch(const char *line) override { lines.emplace_back(line); is_idle = false; return true; }
    bool held = false;
    void hold(bool on) override { held = on; }
    bool holding() const override { return held; }
    void discard() override { ++discards; is_idle = true; }
    void set_flow(unsigned, float f) override { flow_set = f; }
    void set_laser_scale(float f) override { scale_set = f; }
};

ToolCore::Request ext(uint8_t op, uint8_t index) { return {Service::Extruder, Target::Extruder, index, op, 0, 0, {}, 0}; }
ToolCore::Request tool(Target t, uint8_t op, float power, uint8_t index = 0)
{
    return {Service::Tool, t, index, op, power, 0, {}, 0};
}
ToolCore::Request drill() { return {Service::Cycle, Target::Drilling, 0, 0, 0, 0, {}, 0}; }
void put(ToolCore::Request &r, uint8_t slot, float v)
{
    r.values[slot] = v;
    r.have = static_cast<uint8_t>(r.have | (1u << slot));
}

void options()
{
    CHECK(ToolCore::option_slot(Service::Extruder, "flow_percent") == ToolCore::opt_flow_percent);
    CHECK(ToolCore::option_slot(Service::Extruder, "filament_diameter_mm") == ToolCore::opt_filament_diameter);
    CHECK(ToolCore::option_slot(Service::Extruder, "z") == -1);
    CHECK(ToolCore::option_slot(Service::Cycle, "q") == ToolCore::opt_q);
    CHECK(ToolCore::option_slot(Service::Cycle, "flow_percent") == -1);
    CHECK(ToolCore::option_slot(Service::Tool, "x") == -1);
}

void factors()
{
    Fake f;
    ToolCore::Core c(f);
    uint64_t next = 10, op = 0;
    auto r = ext(ToolCore::set_factor, 0);
    put(r, ToolCore::opt_flow_percent, 95.0F);
    CHECK(c.apply(r, next, 0, op) == Status::Ok && f.flow_set == 0.95F && op == 0 && c.flow(0) == 0.95F);
    r = ext(ToolCore::set_factor, 1);
    put(r, ToolCore::opt_flow_percent, 95.0F);
    CHECK(c.apply(r, next, 0, op) == Status::Conflict && c.flow(1) == 1.0F);  // not the selected extruder
    // Volumetric: M200 for that tool, never M221 (the laser also takes M221).
    r = ext(ToolCore::set_factor, 1);
    put(r, ToolCore::opt_filament_diameter, 1.75F);
    CHECK(c.apply(r, next, 0, op) == Status::Ok && f.lines.back() == "M200 D1.7500 P1");
    f.is_idle = true;  // the fake marks every dispatched line as motion
    r = ext(ToolCore::set_factor, 0);
    put(r, ToolCore::opt_filament_diameter, 0.0F);  // 0 turns volumetric off
    CHECK(c.apply(r, next, 0, op) == Status::Ok && f.lines.back() == "M200 D0.0000 P0");
    const size_t n = f.lines.size();
    f.is_idle = true;
    r = ext(ToolCore::set_factor, 0);
    CHECK(c.apply(r, next, 0, op) == Status::Invalid);  // nothing to set
    put(r, ToolCore::opt_flow_percent, 0.5F);
    CHECK(c.apply(r, next, 0, op) == Status::Invalid);
    r = ext(ToolCore::set_factor, 0);
    put(r, ToolCore::opt_flow_percent, NAN);
    CHECK(c.apply(r, next, 0, op) == Status::Invalid);
    r = ext(ToolCore::set_factor, 0);
    put(r, ToolCore::opt_filament_diameter, 9.0F);
    CHECK(c.apply(r, next, 0, op) == Status::Invalid);
    r = ext(ToolCore::set_factor, 3);
    put(r, ToolCore::opt_flow_percent, 100.0F);
    CHECK(c.apply(r, next, 0, op) == Status::NotConfigured);
    // Factors change only at a safe point: planner idle.
    f.is_idle = false;
    r = ext(ToolCore::set_factor, 0);
    put(r, ToolCore::opt_flow_percent, 100.0F);
    CHECK(c.apply(r, next, 0, op) == Status::Busy);
    CHECK(f.lines.size() == n);
}

void retract_cycle()
{
    Fake f;
    ToolCore::Core c(f);
    uint64_t next = 10, op = 0;
    CHECK(c.apply(ext(ToolCore::retract, 0), next, 100, op) == Status::Ok && op == 10 && next == 11);
    CHECK(f.lines.back() == "G10" && c.active());
    CHECK(c.find(10) != nullptr && c.find(10)->state == State::Running);
    uint64_t op2 = 0;
    CHECK(c.apply(ext(ToolCore::unretract, 0), next, 100, op2) == Status::Busy);  // one at a time
    f.is_idle = true;
    c.step(200);
    CHECK(c.find(10)->state == State::Succeeded && c.retracted(0) && !c.active());
    CHECK(c.apply(ext(ToolCore::unretract, 0), next, 300, op) == Status::Ok && f.lines.back() == "G11");
    // Cancel holds first; the queue is dropped only once the hold is reached.
    struct Slow final : Fake {
        void hold(bool on) override { held = false; asked = on; }
        bool asked = false;
    };
    {
        Slow s;
        ToolCore::Core d(s);
        uint64_t n2 = 1, o2 = 0;
        CHECK(d.apply(ext(ToolCore::retract, 0), n2, 0, o2) == Status::Ok);
        CHECK(d.cancel(o2, 1) == Status::Ok && s.asked && s.discards == 0 && d.find(o2)->state == State::Cancelling);
        s.held = true;
        d.step(2);
        CHECK(s.discards == 1 && d.find(o2)->state == State::Cancelled && !d.retracted(0) && !d.active());
    }
    // Cancelled unretract: state unknown, so still marked retracted.
    CHECK(c.cancel(op, 350) == Status::Ok && f.discards == 1 && c.find(op)->state == State::Cancelled && c.retracted(0));
    // Only the selected extruder retracts (G10 acts on the selected one).
    CHECK(c.apply(ext(ToolCore::retract, 1), next, 400, op) == Status::Conflict);
    // Cold hotend: refused.
    f.ex[0].hotend_c = 150.0F;
    CHECK(c.apply(ext(ToolCore::retract, 0), next, 400, op) == Status::Conflict);
    f.ex[0].hotend_target_c = 0.0F;
    CHECK(c.apply(ext(ToolCore::retract, 0), next, 400, op) == Status::Conflict);
    // No hotend mapped: allowed.
    f.ex[0] = {true, true, 0, false, 0, 0};
    f.is_idle = true;
    CHECK(c.apply(ext(ToolCore::retract, 0), next, 500, op) == Status::Ok);
    // Halt while running: aborted.
    f.halt = true;
    c.step(600);
    CHECK(c.find(op)->state == State::Aborted);
    f.halt = false;
    f.is_idle = true;
    // Timeout: discarded and failed.
    CHECK(c.apply(ext(ToolCore::unretract, 0), next, 1000, op) == Status::Ok);
    c.step(1000 + ToolCore::default_timeout_ms + 1);
    CHECK(c.find(op)->state == State::Failed && c.find(op)->result == Status::Timeout);
    CHECK(c.apply(ext(9, 0), next, 0, op) == Status::Invalid);
}

void tools()
{
    Fake f;
    ToolCore::Core c(f);
    uint64_t next = 10, op = 0;
    // Logical tool selection only: T<tool_id>.
    CHECK(c.apply(tool(Target::Extruder, ToolCore::select, 0, 1), next, 0, op) == Status::Ok &&
          f.lines.back() == "T1" && op == 0);
    CHECK(c.apply(tool(Target::Laser, ToolCore::set_power, 0.4F), next, 0, op) == Status::Ok && f.scale_set == 0.4F &&
          c.laser_scale() == 0.4F);
    const size_t n = f.lines.size();
    CHECK(c.apply(tool(Target::Laser, ToolCore::set_power, 1.5F), next, 0, op) == Status::Invalid);
    CHECK(c.apply(tool(Target::Laser, ToolCore::set_power, NAN), next, 0, op) == Status::Invalid);
    // No arm state, no manual fire, no lathe/ELS remote control in this firmware.
    CHECK(c.apply(tool(Target::Laser, ToolCore::arm, 0), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(tool(Target::Laser, ToolCore::disarm, 0), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(tool(Target::Lathe, ToolCore::set_speed, 0), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(tool(Target::Els, ToolCore::select, 0), next, 0, op) == Status::Unsupported);
    CHECK(c.apply(tool(Target::Laser, ToolCore::select, 0), next, 0, op) == Status::Unsupported);
    f.laser = false;
    CHECK(c.apply(tool(Target::Laser, ToolCore::set_power, 0.5F), next, 0, op) == Status::NotConfigured);
    f.is_idle = false;
    CHECK(c.apply(tool(Target::Extruder, ToolCore::select, 0, 0), next, 0, op) == Status::Busy);
    CHECK(f.lines.size() == n);
}

void cycles()
{
    Fake f;
    ToolCore::Core c(f);
    uint64_t next = 10, op = 0;
    auto r = drill();
    put(r, ToolCore::opt_x, 10.0F);
    put(r, ToolCore::opt_y, 5.0F);
    put(r, ToolCore::opt_z, -3.0F);
    put(r, ToolCore::opt_r, 2.0F);
    put(r, ToolCore::opt_f, 5.0F);  // mm/s
    CHECK(c.apply(r, next, 0, op) == Status::Ok && op == 10);
    CHECK(f.lines.size() == 2 && f.lines[0] == "G81 X10.0000 Y5.0000 Z-3.0000 R2.0000 F300.0000" && f.lines[1] == "G80");
    f.is_idle = true;
    c.step(10);
    CHECK(c.find(10)->state == State::Succeeded);
    put(r, ToolCore::opt_q, 1.0F);  // peck
    CHECK(c.apply(r, next, 20, op) == Status::Ok && f.lines[2].compare(0, 3, "G83") == 0 &&
          f.lines[2].find(" Q1.0000") != std::string::npos);
    CHECK(c.cancel(op, 30) == Status::Ok && f.discards == 1 && !f.held);
    auto bad = drill();  // missing depth, retract plane and feed
    CHECK(c.apply(bad, next, 40, op) == Status::Invalid);
    auto d = r;
    d.have = static_cast<uint8_t>(d.have & ~(1u << ToolCore::opt_q));
    put(d, ToolCore::opt_p, 0.5F);  // dwell
    CHECK(c.apply(d, next, 40, op) == Status::Ok && f.lines.back() == "G80" &&
          f.lines[f.lines.size() - 2].compare(0, 3, "G82") == 0);
    f.is_idle = true;
    c.step(41);
    auto e = r;
    put(e, ToolCore::opt_r, -4.0F);  // retract plane below the depth
    CHECK(c.apply(e, next, 50, op) == Status::Invalid);
    e = r;
    put(e, ToolCore::opt_f, 0.0F);
    CHECK(c.apply(e, next, 50, op) == Status::Invalid);
    e = r;
    put(e, ToolCore::opt_q, -1.0F);
    CHECK(c.apply(e, next, 50, op) == Status::Invalid);
    e = r;
    put(e, ToolCore::opt_p, 0.5F);  // peck and dwell together: not one cycle
    CHECK(c.apply(e, next, 50, op) == Status::Invalid);
    e = r;
    e.timeout_ms = 10;
    CHECK(c.apply(e, next, 50, op) == Status::Invalid);
    f.homed = false;
    CHECK(c.apply(r, next, 50, op) == Status::PositionUnknown);
    f.homed = true;
    f.cycles = false;
    CHECK(c.apply(r, next, 50, op) == Status::NotConfigured);
    f.cycles = true;
    f.halt = true;
    CHECK(c.apply(r, next, 50, op) == Status::Faulted);
}
}  // namespace

int main()
{
    options();
    factors();
    retract_cycle();
    tools();
    cycles();
    std::printf("tool core: %d failed checks\n", failures);
    return failures == 0 ? 0 : 1;
}
