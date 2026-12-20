#pragma once

#include "ProbeCore.h"
#include "TopicCore.h"

class ZProbe;

// Firmware side of probe/run and leveling/run (T10): ProbeCore::Hardware over
// the configured ZProbe (a friend, declared on an existing line). The probe
// move is the legacy one (delta move stopped by ZProbe::read_probe on
// contact); poll() stops it the same way on a ROS cancel or the deadline.
// Command context only.
class ProbeBinding final : public ProbeCore::Hardware {
public:
    void configure();  // after the modules are configured
    // From every command-context pump pass (also inside the probe's own
    // wait): stops a running probe move on cancel or deadline.
    void poll();
    void sample(TopicCore::InputSample &out) const;  // inputs/state probe slot

    const ProbeCore::Info &info() const override { return info_; }
    bool triggered() const override;
    bool halted() const override;
    bool position_known() const override;
    ProbeCore::End probe(uint8_t axis, bool reverse, float speed, float travel, uint32_t timeout_ms,
                         const volatile bool &cancel, float &moved_mm) override;
    bool retract() override;
    ProbeCore::End calibrate(uint32_t timeout_ms, const volatile bool &cancel) override;

private:
    void stop_motors();
    bool expired() const;
    ZProbe *probe_{nullptr};
    ProbeCore::Info info_{};
    const volatile bool *cancel_{nullptr};  // set while a probe or strategy runs
    uint32_t started_{0}, ticks_{0};
    bool stopped_{false}, timed_out_{false};
    uint8_t axis_{2};
    float start_{0};  // axis position (machine) before the last probe move
};
