#include "MotionBinding.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "Conveyor.h"
#include "Dispatcher.h"
#include "Endstops.h"
#include "Module.h"
#include "OutputStream.h"
#include "Robot.h"
#include "StepTicker.h"
#include "StepperMotor.h"
#include "tmr-setup.h"

#include "FreeRTOS.h"
#include "stm32h7xx_hal.h"  // __disable_irq

namespace {
Robot *robot() { return Robot::getInstance(); }
unsigned axis_slots() // native coordinates Robot keeps for axes x..c
{
    const unsigned n = robot() ? robot()->get_number_registered_motors() : 0;
    return n < MotionCore::max_axes ? n : MotionCore::max_axes;
}
}  // namespace

void MotionBinding::configure(uint8_t axis_mask)
{
    Robot *r = robot();
    const unsigned n = axis_slots();
    for (unsigned i = 0; i < MotionCore::max_axes; ++i) {
        MotionCore::AxisInfo &a = axes_[i];
        a = MotionCore::AxisInfo{};
        a.min_pos = 1.0F;  // no travel limit configured (min > max)
        a.max_pos = 0.0F;
        if (r == nullptr || i >= n || !(axis_mask & (1u << i))) continue;
        a.present = true;
        // A, B and C are rotary axes in degrees (assumption, documented).
        a.rotary = i >= 3;
        float limit = r->actuators[i]->get_max_rate();
        // Cartesian XYZ: the robot's per-axis speed limit also applies. A
        // nonlinear arm's actuator rate is not an axis rate: use only the axis limit.
        const bool linear_kinematics = !(r->is_delta || r->is_rdelta);
        if (i < 3) {
            const float axis_limit = r->max_speeds[i];
            if (!linear_kinematics || (axis_limit > 0 && axis_limit < limit)) limit = axis_limit;
        }
        a.max_rate = limit;
    }
}

void MotionBinding::position(float *native) const
{
    for (unsigned i = 0; i < MotionCore::max_axes; ++i) native[i] = 0.0F;
    if (robot()) robot()->get_axis_position(native, axis_slots());
}

bool MotionBinding::must_home() const { return robot() == nullptr || robot()->is_must_be_homed(); }

bool MotionBinding::halted() const { return Module::is_halted(); }

bool MotionBinding::room() const { return Conveyor::getInstance()->is_there_room(); }

// Same segmentation rule as the G-code line path for a straight move.
unsigned MotionBinding::segments(const float *from, const float *to, float rate) const
{
    Robot *r = robot();
    const float dx = to[0] - from[0], dy = to[1] - from[1], dz = to[2] - from[2];
    const float mm = sqrtf(dx * dx + dy * dy + dz * dz);
    if (r == nullptr || mm < 0.00001F || r->disable_segmentation || (!r->segment_z_moves && dx == 0 && dy == 0))
        return 1;
    float n = 1;
    if (r->delta_segments_per_second > 1.0F) n = ceilf(r->delta_segments_per_second * (mm / rate));
    else if (r->mm_per_line_segment >= 0.0001F) n = ceilf(mm / r->mm_per_line_segment);
    return n < 1 ? 1u : n > 65535 ? 65535u : static_cast<unsigned>(n);
}

bool MotionBinding::append(const float *delta, float rate)
{
    // Typed absolute machine boundary: no G-code, no modal state change.
    return robot() != nullptr && robot()->delta_move(delta, rate, static_cast<uint8_t>(axis_slots()));
}

bool MotionBinding::idle() const { return Conveyor::getInstance()->is_idle(); }

void MotionBinding::feed_hold(bool on)
{
    StepTicker *st = StepTicker::getInstance();
    if (on != st->get_feed_hold()) st->set_feed_hold(on);
}

bool MotionBinding::holding() const { return StepTicker::getInstance()->get_feed_holding(); }

void MotionBinding::discard()
{
    // Called only once the step ticker has decelerated and holds mid-block
    // (or the queue is idle): no step is issued while the held block is
    // dropped. The interrupt is masked for a few stores only.
    StepTicker *st = StepTicker::getInstance();
    __disable_irq();
    for (uint8_t m = 0; m < st->num_motors; ++m) st->motor[m]->stop_moving();
    st->current_block = nullptr;
    st->running = false;
    st->current_tick = 0;
    if (st->feed_hold_state != 0) {
        steptimer_change_frequency(st->frequency);
        st->feed_hold_state = 0;
    }
    __enable_irq();
    // The ticker now sees no block: the conveyor flush releases the queue at
    // the next tick, then the position follows the actuators again.
    Conveyor::getInstance()->flush_queue();
    robot()->reset_position_from_current_actuator_position();
}

uint8_t MotionBinding::home(uint8_t mask)
{
    static const char letters[] = "XYZABC";
    char line[32] = "G28";
    size_t at = 3;
    for (unsigned i = 0; i < MotionCore::max_axes; ++i) {
        if (!(mask & (1u << i))) continue;
        line[at++] = ' ';
        line[at++] = letters[i];
        line[at++] = '0';
    }
    line[at] = '\0';
    static OutputStream quiet;  // homing errors are reported through the per-axis result
    (void)THEDISPATCHER->dispatch(line, quiet);
    return homed_mask();
}

// Percent of the programmed feed (M220). It scales the G-code line path (jobs
// and gcode/send); typed motion/move speeds are the client's own.
float MotionBinding::feed_override() const
{
    return robot() != nullptr ? 6000.0F / robot()->get_seconds_per_minute() : 100.0F;
}

void MotionBinding::set_feed_override(float percent)
{
    char line[24];
    std::snprintf(line, sizeof line, "M220 S%.6g", static_cast<double>(percent));
    static OutputStream quiet;
    (void)THEDISPATCHER->dispatch(line, quiet);
}

// Machine position only: no motion, no homed flag (G92.4 behaviour).
void MotionBinding::set_position(unsigned axis, float native)
{
    if (robot() != nullptr && axis < axis_slots()) robot()->reset_axis_position(native, static_cast<int>(axis));
}

uint8_t MotionBinding::homed_mask() const
{
    auto *e = static_cast<Endstops *>(Module::lookup("endstops"));
    if (e == nullptr) return 0;
    uint8_t mask = 0;
    for (const auto &p : e->homing_axis)
        if (p.pin_info != nullptr && p.homed && p.axis_index < MotionCore::max_axes)
            mask |= static_cast<uint8_t>(1u << p.axis_index);
    return mask;
}
