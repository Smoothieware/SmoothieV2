#include "RosContext.h"
#ifdef SMOOTHIE_MICROROS
#include "RosMemory.h"
#include "RosDomain.h"
#include "RosTrace.h"
#include <rcl/error_handling.h>
#include <rcl/init.h>
#include <rmw_microros/init_options.h>

RosContext::RosContext(RosMemory &memory) noexcept
    : allocator_(RosAllocator::for_memory(memory)),
      options_(rcl_get_zero_initialized_init_options()),
      context_(rcl_get_zero_initialized_context()), node_(rcl_get_zero_initialized_node())
{
}

bool RosContext::default_allocator_matches() const
{
    const auto current = rcutils_get_default_allocator();
    return rcutils_allocator_is_valid(&allocator_) && current.state == allocator_.state &&
           current.allocate == allocator_.allocate && current.deallocate == allocator_.deallocate &&
           current.reallocate == allocator_.reallocate && current.zero_allocate == allocator_.zero_allocate;
}

RosContext::Result RosContext::start(const Configuration &configuration)
{
    ros_trace().step = 10;
    if(quarantined_) return Result::CleanupFailed;
    if(options_live_ || context_live_ || clock_live_ || node_live_) return Result::Busy;
    if(configuration.domain_id > RosDomain::maximum_id || !configuration.client_key ||
       !configuration.node_name || !*configuration.node_name ||
       !configuration.node_namespace || configuration.node_namespace[0] != '/' ||
       !configuration.transport_args || !configuration.open || !configuration.close ||
       !configuration.write || !configuration.read) { ros_trace().step = 11; return Result::InvalidConfiguration; }
    // Install the pool as the middleware default while nothing is live (found on the first board run: nothing did, so every start was refused).
    if(!rcutils_set_default_allocator(&allocator_)) { ros_trace().step = 13; return Result::AllocatorMismatch; }
    if(!default_allocator_matches()) { ros_trace().step = 12; return Result::AllocatorMismatch; }
    failure_stage_ = Stage::None;
    status_ = 0;
    rcl_reset_error();
    ros_trace().step = 1;
    auto code = rcl_init_options_init(&options_, allocator_);
    if(code != RCL_RET_OK) return fail(Stage::Options, code);
    options_live_ = true;
    ros_trace().step = 2;
    code = rcl_init_options_set_domain_id(&options_, configuration.domain_id);
    if(code != RCL_RET_OK) return fail(Stage::Configuration, code);
    auto *rmw_options = rcl_init_options_get_rmw_init_options(&options_);
    ros_trace().step = 3;
    auto middleware_code = rmw_uros_options_set_client_key(configuration.client_key, rmw_options);
    if(middleware_code != RMW_RET_OK) return fail(Stage::Configuration, middleware_code);
    ros_trace().step = 4;
    middleware_code = rmw_uros_options_set_custom_transport(false, configuration.transport_args,
        configuration.open, configuration.close, configuration.write, configuration.read, rmw_options);
    if(middleware_code != RMW_RET_OK) return fail(Stage::Configuration, middleware_code);
    ros_trace().step = 5;  // rcl_init opens the transport and creates the XRCE session
    code = rcl_init(0, nullptr, &options_, &context_);
    if(code != RCL_RET_OK) return fail(Stage::Context, code);
    context_live_ = true;
    code = rcl_init_options_fini(&options_);
    if(code != RCL_RET_OK) return cleanup_failed(code);
    options_live_ = false;
    ros_trace().step = 6;
    code = rcl_clock_init(RCL_STEADY_TIME, &clock_, &allocator_);
    if(code != RCL_RET_OK) return fail(Stage::Clock, code);
    clock_live_ = true;
    auto node_options = rcl_node_get_default_options();
    node_options.allocator = allocator_;
    node_options.enable_rosout = false;
    node_options.use_global_arguments = false;
    ros_trace().step = 7;
    code = rcl_node_init(&node_, configuration.node_name, configuration.node_namespace,
                         &context_, &node_options);
    if(code != RCL_RET_OK) return fail(Stage::Node, code);
    node_live_ = true;
    ready_ = true;
    ros_trace().step = 8;
    return Result::Ready;
}

RosContext::Result RosContext::cleanup_failed(int status)
{
    // A failed finalizer may have released only part of an object. Never retry
    // it or reuse its storage blindly. Keep all remaining ownership quarantined
    // for session diagnostics; the machine safety path must stay independent.
    quarantined_ = true;
    ready_ = false;
    failure_stage_ = Stage::Cleanup;
    status_ = status;
    rcl_reset_error();
    return Result::CleanupFailed;
}

RosContext::Result RosContext::fail(Stage stage, int status)
{
    failure_stage_ = stage;
    status_ = status;
    ros_trace().last_status = status;
    ros_trace().step = 100 + static_cast<uint32_t>(stage);
    rcl_reset_error();
    return stop() == Result::Stopped ? Result::InitializationFailed : Result::CleanupFailed;
}

RosContext::Result RosContext::stop()
{
    ready_ = false;
    if(quarantined_) return Result::CleanupFailed;
    if(node_live_) {
        const auto code = rcl_node_fini(&node_);
        if(code != RCL_RET_OK) return cleanup_failed(code);
        node_live_ = false;
    }
    if(clock_live_) {
        const auto code = rcl_clock_fini(&clock_);
        if(code != RCL_RET_OK) return cleanup_failed(code);
        clock_live_ = false;
        clock_ = {};
    }
    if(context_live_) {
        if(rcl_context_is_valid(&context_)) {
            const auto code = rcl_shutdown(&context_);
            if(code != RCL_RET_OK) return cleanup_failed(code);
        }
        const auto code = rcl_context_fini(&context_);
        if(code != RCL_RET_OK) return cleanup_failed(code);
        context_live_ = false;
    }
    if(options_live_) {
        const auto code = rcl_init_options_fini(&options_);
        if(code != RCL_RET_OK) return cleanup_failed(code);
        options_live_ = false;
    }
    return Result::Stopped;
}
#endif
