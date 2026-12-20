#include "RosEntities.h"
#ifdef SMOOTHIE_MICROROS
#include "RosContext.h"
#include <rcl/error_handling.h>
#include <rmw_microxrcedds_c/config.h>
#include <cstring>

// microros/patches/rmw-reserve-control-input.patch: the middleware keeps this
// many shared input buffers free for the lease Control service, so requests
// to other services cannot crowd out an owner's renewal.
extern "C" void rmw_uxrce_reserve_static_input_buffers(const void *entity, size_t count);
static_assert(RMW_UXRCE_MAX_HISTORY >= RosEntities::control_input_depth + 3,
              "shared input pool must hold the Control reservation plus three other requests");

namespace {
struct PublisherDefinition {
    const char *name;
    const rosidl_message_type_support_t *(*type)();
    rmw_qos_reliability_policy_t reliability;
    size_t depth;
};
struct ServiceDefinition {
    const char *name;
    const rosidl_service_type_support_t *(*type)();
};
}
// Generated from the canonical endpoint inventory. No fallback table: an
// enabled build without its reviewed metadata must fail rather than omit APIs.
// Tables retain getter functions, not their results: no dynamic initialization
// is required before startup, and type support resolves in the owning task.
#include "RosEndpointTable.inc"

RosEntities::Result RosEntities::start(RosContext &context)
{
    constexpr size_t publisher_total = sizeof publisher_definitions / sizeof *publisher_definitions;
    constexpr size_t service_total = sizeof service_definitions / sizeof *service_definitions;
    static_assert(publisher_total <= publisher_capacity, "ROS publisher capacity exceeded");
    static_assert(service_total <= service_capacity, "ROS service capacity exceeded");
    if(quarantined_) return Result::CleanupFailed;
    if(context_) return Result::Busy;
    if(!context.ready() || !context.node()) return Result::InvalidContext;
    context_ = &context;
    failure_stage_ = Stage::None;
    failure_index_ = 0;
    status_ = 0;
    rcl_reset_error();
    auto pub_options = rcl_publisher_get_default_options();
    pub_options.allocator = *context.allocator();
    for(size_t i = 0; i < publisher_total; ++i) {
        const auto &definition = publisher_definitions[i];
        pub_options.qos.reliability = definition.reliability;
        pub_options.qos.depth = definition.depth;
        publishers_[i] = rcl_get_zero_initialized_publisher();
        const auto code = rcl_publisher_init(&publishers_[i], context.node(),
            definition.type(), definition.name, &pub_options);
        if(code != RCL_RET_OK) return fail(Stage::Publisher, i, code);
        ++publishers_live_;
    }
    auto srv_options = rcl_service_get_default_options();
    srv_options.allocator = *context.allocator();
    for(size_t i = 0; i < service_total; ++i) {
        const auto &definition = service_definitions[i];
        // Keep-last: each service keeps its newest requests up to its depth;
        // with depth 1, two clients of one service overwrote each other.
        const bool control = std::strcmp(definition.name, "control") == 0;
        srv_options.qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
        srv_options.qos.depth = control ? control_input_depth : request_input_depth;
        services_[i] = rcl_get_zero_initialized_service();
        const auto code = rcl_service_init(&services_[i], context.node(),
            definition.type(), definition.name, &srv_options);
        if(code != RCL_RET_OK) return fail(Stage::Service, i, code);
        ++services_live_;
        if(control) rmw_uxrce_reserve_static_input_buffers(rcl_service_get_rmw_handle(&services_[i])->data, control_input_depth);
    }
    ready_ = true;
    return Result::Ready;
}

RosEntities::Result RosEntities::fail(Stage stage, size_t index, int status)
{
    failure_stage_ = stage;
    failure_index_ = index;
    status_ = status;
    rcl_reset_error();
    return stop() == Result::Stopped ? Result::InitializationFailed : Result::CleanupFailed;
}

RosEntities::Result RosEntities::cleanup_failed(size_t index, int status)
{
    quarantined_ = true;
    failure_stage_ = Stage::Cleanup;
    failure_index_ = index;
    status_ = status;
    rcl_reset_error();
    return Result::CleanupFailed;
}

RosEntities::Result RosEntities::stop()
{
    ready_ = false;
    if(quarantined_) return Result::CleanupFailed;
    if(!context_) return Result::Stopped;
    rmw_uxrce_reserve_static_input_buffers(nullptr, 0);  // its service is about to go
    while(services_live_) {
        const auto index = services_live_ - 1;
        const auto code = rcl_service_fini(&services_[index], context_->node());
        if(code != RCL_RET_OK) return cleanup_failed(index, code);
        services_[index] = rcl_get_zero_initialized_service();
        --services_live_;
    }
    while(publishers_live_) {
        const auto index = publishers_live_ - 1;
        const auto code = rcl_publisher_fini(&publishers_[index], context_->node());
        if(code != RCL_RET_OK) return cleanup_failed(index, code);
        publishers_[index] = rcl_get_zero_initialized_publisher();
        --publishers_live_;
    }
    context_ = nullptr;
    return Result::Stopped;
}

rcl_publisher_t *RosEntities::publisher(size_t index) noexcept
{
    return ready_ && index < publishers_live_ ? &publishers_[index] : nullptr;
}

rcl_service_t *RosEntities::service(size_t index) noexcept
{
    return ready_ && index < services_live_ ? &services_[index] : nullptr;
}
#endif

size_t RosEntities::defined_publishers() noexcept
{
    return sizeof publisher_definitions / sizeof *publisher_definitions;
}
