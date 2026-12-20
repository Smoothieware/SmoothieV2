#pragma once
#include <cstdint>

// ROS-task-owned retry timing only. The session may consult ready() only
// after every middleware owner and queued socket-close request is released.
// No network callback may advance this object or bypass pending cleanup.
class RosReconnectSchedule {
public:
    explicit RosReconnectSchedule(uint32_t client_key) noexcept
        : jitter_ms_(client_key % 51) {}

    bool ready(uint64_t now_ms) const noexcept
    {
        return !connected_ && now_ms >= deadline_ms_;
    }

    void failed(uint64_t now_ms) noexcept
    {
        static constexpr uint32_t delays[] = {250, 500, 1000, 2000, 5000};
        uint32_t delay = delays[step_] + jitter_ms_;
        if(delay > 5000) delay = 5000;
        deadline_ms_ = now_ms > UINT64_MAX - delay ? UINT64_MAX : now_ms + delay;
        if(step_ < 4) ++step_;
        connected_ = false;
    }

    void connected(uint64_t now_ms) noexcept
    {
        connected_ = true;
        connected_at_ms_ = now_ms;
    }

    void disconnected(uint64_t now_ms) noexcept
    {
        // Guard subtraction even though the production clock is monotonic:
        // a clock fault must not turn a short connection into a stable one.
        if(connected_ && now_ms >= connected_at_ms_ &&
           now_ms - connected_at_ms_ >= 30000) step_ = 0;
        failed(now_ms);
    }

private:
    const uint32_t jitter_ms_;
    uint64_t deadline_ms_{0}, connected_at_ms_{0};
    unsigned step_{0};
    bool connected_{false};
};
