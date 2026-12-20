#pragma once

#include "GcodeCore.h"

// gcode/send on the firmware (T14): the line goes straight to the
// dispatcher on the command thread (no message queue), with a stream that
// lives for the whole run and copies output into the core's tail.
class GcodeBinding final : public GcodeCore::Hardware {
public:
    using Busy = bool (*)();  // a ROS operation or job runs
    explicit GcodeBinding(Busy is_busy) : busy_(is_busy) {}
    void attach(GcodeCore::Core &core) { core_ = &core; }
    bool halted() const override;
    bool busy() const override { return busy_ != nullptr && busy_(); }
    bool dispatch(const char *line) override;

private:
    Busy busy_;
    static GcodeCore::Core *core_;
};
