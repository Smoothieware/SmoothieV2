#pragma once
#ifdef SMOOTHIE_MICROROS
#include <cstddef>
#include <cstdint>
#include <rcl/wait.h>

class RosContext;
class RosEntities;

// One ROS-task owner; stop before its borrowed graph/context/allocator. This
// reports service readiness only, never takes a request or calls machine code.
// Failed cleanup quarantines ownership: no retry, pool reset or parent teardown.
class RosWaitSet {
public:
    enum class Result { Ready, Idle, ReadyServices, Stopped, Busy, InvalidContext,
                        InvalidTimeout, InitializationFailed, WaitFailed, CleanupFailed };
    enum class Stage { None, Initialization, Wait, Cleanup };
    RosWaitSet() = default;
    RosWaitSet(const RosWaitSet &) = delete;
    RosWaitSet &operator=(const RosWaitSet &) = delete;
    Result start(RosContext &context, RosEntities &entities);
    // Finite requested timeout, at most 10 ms. This is not a scheduling or
    // physical safety deadline; the independent safety supervisor remains vital.
    Result wait(uint32_t timeout_ms);
    bool service_ready(size_t index) const noexcept;
    Result stop();
    Stage failure_stage() const noexcept { return stage_; }
    int status() const noexcept { return status_; }

private:
    Result failure(Stage stage, int status, Result result);
    rcl_wait_set_t wait_set_{};
    RosContext *context_{nullptr};
    RosEntities *entities_{nullptr};
    size_t service_count_{0};
    bool live_{false}, quarantined_{false}, result_live_{false};
    Stage stage_{Stage::None};
    int status_{0};
};
#endif
