#pragma once
#ifdef SMOOTHIE_MICROROS
#include <cstddef>
#include <rcl/publisher.h>
#include <rcl/service.h>
#include <rmw_microxrcedds_c/config.h>

class RosContext;

// One ROS-task owner. These are graph handles only: executor/message buffers
// and machine callbacks belong to the session/adapters. Finalize this set before
// its context, transport or allocator. No destructor attempts uncertain cleanup.
class RosEntities {
public:
    enum class Result { Ready, Stopped, Busy, InvalidContext, InitializationFailed, CleanupFailed };
    enum class Stage { None, Publisher, Service, Cleanup };
    RosEntities() = default;
    RosEntities(const RosEntities &) = delete;
    RosEntities &operator=(const RosEntities &) = delete;
    Result start(RosContext &context);
    Result stop();
    bool ready() const noexcept { return ready_; }
    bool uses_context(const RosContext &context) const noexcept
    { return ready_ && context_ == &context; }
    size_t publisher_count() const noexcept { return ready_ ? publishers_live_ : 0; }
    // Publishers in the generated endpoint table (the interface's set).
    static size_t defined_publishers() noexcept;
    // Requests the Control service holds between two drains (see serve()).
    static constexpr size_t control_input_depth = 2;
    // Requests any other service holds: all the shared buffers Control does
    // not reserve. A request with no buffer is dropped without a reply.
    static constexpr size_t request_input_depth = RMW_UXRCE_MAX_HISTORY - control_input_depth;
    size_t service_count() const noexcept { return ready_ ? services_live_ : 0; }
    rcl_publisher_t *publisher(size_t index) noexcept;
    rcl_service_t *service(size_t index) noexcept;
    Stage failure_stage() const noexcept { return failure_stage_; }
    size_t failure_index() const noexcept { return failure_index_; }
    int status() const noexcept { return status_; }

private:
    Result fail(Stage stage, size_t index, int status);
    Result cleanup_failed(size_t index, int status);
    // Candidate middleware capacities, not assertions about board memory fit.
    static constexpr size_t publisher_capacity = RMW_UXRCE_MAX_PUBLISHERS;
    static constexpr size_t service_capacity = RMW_UXRCE_MAX_SERVICES;
    rcl_publisher_t publishers_[publisher_capacity]{};
    rcl_service_t services_[service_capacity]{};
    RosContext *context_{nullptr};
    size_t publishers_live_{0}, services_live_{0}, failure_index_{0};
    bool ready_{false}, quarantined_{false};
    Stage failure_stage_{Stage::None};
    int status_{0};
};
#endif
