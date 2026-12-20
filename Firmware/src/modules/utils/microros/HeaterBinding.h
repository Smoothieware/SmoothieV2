#pragma once

#include <memory>

#include "HeaterCore.h"

class TemperatureControl;
class ResourceRegistry;

// Firmware side of the ROS heater service (T09): HeaterCore::Hardware over
// the configured TemperatureControl modules, in registry order. A friend of
// TemperatureControl and PID_Autotuner (declared on existing lines): a ROS
// target is written literally (no preset shortcut, no clamp) and a tune can
// be cancelled without halting the machine. Command context only, except
// index() and cancel_requested(), which read data fixed at configure().
class HeaterBinding final : public HeaterCore::Hardware {
public:
    // After the modules are configured, before the ROS task starts.
    void configure(const ResourceRegistry &registry, uint32_t generation);
    int index(const char *id) const;  // -1 if not a configured temperature
    unsigned count() const { return count_; }
    const char *id(unsigned i) const { return i < count_ ? slots_[i].id : ""; }
    static bool cancel_requested();  // PID_Autotuner hook

    const HeaterCore::Info &info(unsigned i) const override { return i < count_ ? slots_[i].info : absent_; }
    float temperature(unsigned i) const override;
    float target(unsigned i) const override;
    void write_target(unsigned i, float celsius) override;
    void write_off(unsigned i) override;
    bool halted() const override;
    HeaterCore::Gains gains(unsigned i) const override;
    void write_gains(unsigned i, const HeaterCore::Gains &g) override;
    HeaterCore::Gains pid(unsigned i) const override;
    void write_pid(unsigned i, const HeaterCore::Gains &g) override;
    HeaterCore::TuneEnd tune(unsigned i, float target, unsigned cycles, uint32_t timeout_ms,
                             const volatile bool &cancel) override;

    // Extra state for temperatures/state.
    float output_fraction(unsigned i) const;
    uint8_t runaway_state(unsigned i) const;

private:
    TemperatureControl *tc(unsigned i) const { return i < count_ ? slots_[i].control : nullptr; }
    struct Slot {
        HeaterCore::Info info;
        TemperatureControl *control;
        char id[33];
    };
    static const HeaterCore::Info absent_;
    std::unique_ptr<Slot[]> slots_;  // one per temperature record, allocated once at configure()
    unsigned count_{0};
};
