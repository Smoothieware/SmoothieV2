#pragma once

#include <memory>

#include "OutputCore.h"

class Switch;
class ResourceRegistry;

// Firmware side of the ROS outputs and gpio services (T11):
// OutputCore::Hardware over the configured output switches, in registry
// order. A friend of Switch and TemperatureSwitch (declared on existing
// lines): writes set the pin and the switch state together, so legacy
// M-codes and the switch command see the same state; OFF writes zero
// physical output on every kind, including hardware PWM. Command context
// only, except index() and the read-only accessors, which read data fixed
// at configure() or single pin registers.
class OutputBinding final : public OutputCore::Hardware {
public:
    // After the modules are configured, before the ROS task starts.
    void configure(const ResourceRegistry &registry, uint32_t generation);
    int index(const char *id) const;  // -1 if not a configured output switch
    unsigned count() const { return count_; }
    const char *id(unsigned i) const { return i < count_ ? slots_[i].id : ""; }

    const OutputCore::Info &info(unsigned i) const override;
    bool halted() const override;
    void write(unsigned i, bool on, float power) override;
    bool commanded(unsigned i, float &power) const override;
    // Port letter and pin of a digital output; false for other kinds.
    bool digital_pin(unsigned i, char &port, uint8_t &pin) const;

private:
    struct Slot {
        OutputCore::Info info;
        Switch *module;
        char id[33];
    };
    std::unique_ptr<Slot[]> slots_;  // one per output record, allocated once at configure()
    unsigned count_{0};
};
