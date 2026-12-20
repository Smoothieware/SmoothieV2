#include "ProbeBinding.h"

#include <cmath>
#include <tuple>

#include "Conveyor.h"
#include "Dispatcher.h"
#include "Module.h"
#include "OutputStream.h"
#include "Robot.h"
#include "StepperMotor.h"
#include "ZProbe.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"  // __disable_irq

void ProbeBinding::configure()
{
    probe_ = static_cast<ZProbe *>(Module::lookup("zprobe"));
    info_ = ProbeCore::Info{};
    if (probe_ == nullptr) return;
    info_.present = true;
    info_.calibration = probe_->leveling_strategy != nullptr || probe_->calibration_strategy != nullptr;
    info_.max_travel_mm = probe_->max_travel;
    info_.max_speed_mm_s = probe_->fast_feedrate;  // mm/s, like the G30 F limit
}

bool ProbeBinding::triggered() const { return probe_ != nullptr && probe_->pin.get(); }

void ProbeBinding::sample(TopicCore::InputSample &out) const
{
    out = TopicCore::InputSample{};
    if (probe_ == nullptr) return;
    out.present = true;
    out.active = probe_->pin.get();
    out.inverted = probe_->pin.is_inverting();
    out.debounce_ms = probe_->debounce_ms;
    out.role = TopicCore::role_probe;
}

bool ProbeBinding::halted() const { return Module::is_halted(); }

bool ProbeBinding::position_known() const
{
    Robot *r = Robot::getInstance();
    return r != nullptr && !r->is_must_be_homed();
}

bool ProbeBinding::expired() const { return ticks_ != 0 && xTaskGetTickCount() - started_ >= ticks_; }

void ProbeBinding::stop_motors()
{
    // What ZProbe::read_probe does on contact: the step ticker ends the
    // current block, the conveyor drains, the probe move returns.
    __disable_irq();
    for (auto *a : Robot::getInstance()->actuators) a->stop_moving();
    __enable_irq();
}

void ProbeBinding::poll()
{
    if (cancel_ == nullptr || stopped_ || probe_ == nullptr || !probe_->probing) return;
    if (!*cancel_ && !(timed_out_ = expired())) return;
    stopped_ = true;
    stop_motors();
}

ProbeCore::End ProbeBinding::probe(uint8_t axis, bool reverse, float speed, float travel, uint32_t timeout_ms,
                                   const volatile bool &cancel, float &moved_mm)
{
    moved_mm = 0.0F;
    if (probe_ == nullptr) return ProbeCore::End::NoContact;
    Robot *r = Robot::getInstance();
    axis_ = axis;
    start_ = r->get_axis_position(axis);
    const float actuator_start = r->actuators[axis]->get_current_position();
    started_ = xTaskGetTickCount();
    ticks_ = pdMS_TO_TICKS(timeout_ms);
    stopped_ = timed_out_ = false;
    cancel_ = &cancel;

    probe_->probing = true;
    probe_->probe_detected = false;
    probe_->debounce = 0;
    if (probe_->dwell_before_probing > .0001F) safe_sleep(probe_->dwell_before_probing * 1000);
    float delta[3] = {0, 0, 0};
    if (!cancel && !Module::is_halted()) {
        // Z toward the bed as G30 (reverse_z flips it); X/Y toward minus, as G38.
        const bool down = axis == 2 ? (!probe_->reverse_z != reverse) : !reverse;
        delta[axis] = down ? -travel : travel;
        r->delta_move(delta, speed, 3);
        Conveyor::getInstance()->wait_for_idle();
    }
    probe_->probing = false;
    cancel_ = nullptr;

    if (Module::is_halted()) return ProbeCore::End::Halted;
    // Distance from the step-derived actuator position, before any retract
    // (Z on a delta: every tower moves the same amount, as in run_probe).
    moved_mm = std::fabs(actuator_start - r->actuators[axis]->get_current_position());
    const bool contact = probe_->probe_detected;
    r->set_last_probe_position(std::make_tuple(0, 0, moved_mm, contact ? 1 : 0));
    // A stopped move did not reach where the planner thought.
    if (contact || stopped_) r->reset_position_from_current_actuator_position();
    if (contact && !stopped_) return ProbeCore::End::Contact;
    if (stopped_) return timed_out_ ? ProbeCore::End::Timeout : ProbeCore::End::Cancelled;
    return ProbeCore::End::NoContact;
}

bool ProbeBinding::retract()
{
    if (probe_ == nullptr || Module::is_halted()) return false;
    // The run_probe_return speed rule.
    float fr = probe_->return_feedrate;
    if (fr == 0) {
        fr = probe_->slow_feedrate * 2;
        if (fr > probe_->fast_feedrate) fr = probe_->fast_feedrate;
    }
    // Absolute machine move back to the start: bounded, never further.
    if (axis_ == 0) probe_->move_x(start_, fr, false);
    else if (axis_ == 1) probe_->move_y(start_, fr, false);
    else probe_->move_z(start_, fr, false);
    return !Module::is_halted();
}

ProbeCore::End ProbeBinding::calibrate(uint32_t timeout_ms, const volatile bool &cancel)
{
    if (probe_ == nullptr) return ProbeCore::End::NoContact;
    started_ = xTaskGetTickCount();
    ticks_ = pdMS_TO_TICKS(timeout_ms);
    stopped_ = timed_out_ = false;
    cancel_ = &cancel;
    Robot::getInstance()->set_last_probe_position(std::make_tuple(0, 0, 0, 0));
    // The configured strategy's own G32: each of its probes is a run_probe,
    // so poll() can stop it; a stopped probe makes the strategy give up.
    static OutputStream quiet;
    (void)THEDISPATCHER->dispatch("G32", quiet);
    cancel_ = nullptr;
    if (Module::is_halted()) return ProbeCore::End::Halted;
    if (stopped_) return timed_out_ ? ProbeCore::End::Timeout : ProbeCore::End::Cancelled;
    // A strategy stops at the first missed contact: the last probe tells.
    return std::get<3>(Robot::getInstance()->get_last_probe_position()) == 1 ? ProbeCore::End::Contact
                                                                             : ProbeCore::End::NoContact;
}
