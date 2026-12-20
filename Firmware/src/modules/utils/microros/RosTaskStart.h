#pragma once

#include "RosAdmission.h"

// Starts the ROS task at most once per boot, only for read-only or control
// mode. "Started" is set only after creation succeeds; a failed creation is
// never retried, because the FreeRTOS heap does not grow after startup.
class RosTaskStart {
public:
    enum class Result : uint8_t { Started, NotAdmitted, AlreadyStarted, CreateFailed };
    using Create = bool (*)(void *context);

    Result start(RosMode mode, Create create, void *context)
    {
        if (started_) return Result::AlreadyStarted;
        if (attempted_) return Result::CreateFailed;
        if (mode != RosMode::ReadOnly && mode != RosMode::Control) return Result::NotAdmitted;
        attempted_ = true;
        if (!create(context)) return Result::CreateFailed;
        started_ = true;
        return Result::Started;
    }
    bool started() const { return started_; }

private:
    bool attempted_{false}, started_{false};
};
