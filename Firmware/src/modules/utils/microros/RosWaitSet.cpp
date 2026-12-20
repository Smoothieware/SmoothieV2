#include "RosWaitSet.h"
#ifdef SMOOTHIE_MICROROS
#include "RosContext.h"
#include "RosEntities.h"
#include <rcl/error_handling.h>

RosWaitSet::Result RosWaitSet::failure(Stage stage, int status, Result result)
{
    stage_ = stage;
    status_ = status;
    result_live_ = false;
    rcl_reset_error();
    return result;
}

RosWaitSet::Result RosWaitSet::start(RosContext &context, RosEntities &entities)
{
    if(quarantined_) return Result::CleanupFailed;
    if(live_) return Result::Busy;
    if(!context.ready() || !context.default_allocator_matches() || !entities.uses_context(context) ||
       !entities.service_count()) return Result::InvalidContext;
    wait_set_ = rcl_get_zero_initialized_wait_set();
    rcl_reset_error();
    const auto count = entities.service_count();
    const auto code = rcl_wait_set_init(&wait_set_, 0, 0, 0, 0, count, 0,
                                       context.context(), *context.allocator());
    if(code != RCL_RET_OK) {
        // Pinned rcl cleans ordinary partial initialization. WAIT_SET_INVALID
        // specifically includes failure to destroy the partial RMW wait set.
        // Never reuse the pool after that failure, even if impl was cleared.
        if(code == RCL_RET_WAIT_SET_INVALID || wait_set_.impl != nullptr) {
            quarantined_ = true;
            context_ = &context;
            entities_ = &entities;
            return failure(Stage::Initialization, code, Result::CleanupFailed);
        }
        return failure(Stage::Initialization, code, Result::InitializationFailed);
    }
    context_ = &context;
    entities_ = &entities;
    service_count_ = count;
    live_ = true;
    result_live_ = false;
    stage_ = Stage::None;
    status_ = 0;
    return Result::Ready;
}

RosWaitSet::Result RosWaitSet::wait(uint32_t timeout_ms)
{
    result_live_ = false;
    if(quarantined_) return Result::CleanupFailed;
    if(!live_ || !context_->ready() || !context_->default_allocator_matches() ||
       !entities_->uses_context(*context_) || entities_->service_count() != service_count_)
        return Result::InvalidContext;
    if(timeout_ms > 10) return Result::InvalidTimeout;
    auto code = rcl_wait_set_clear(&wait_set_);
    if(code != RCL_RET_OK) return failure(Stage::Wait, code, Result::WaitFailed);
    for(size_t i = 0; i < service_count_; ++i) {
        code = rcl_wait_set_add_service(&wait_set_, entities_->service(i), nullptr);
        if(code != RCL_RET_OK) return failure(Stage::Wait, code, Result::WaitFailed);
    }
    code = rcl_wait(&wait_set_, static_cast<int64_t>(timeout_ms) * 1000000);
    if(code != RCL_RET_OK && code != RCL_RET_TIMEOUT)
        return failure(Stage::Wait, code, Result::WaitFailed);
    stage_ = Stage::None;
    status_ = 0;
    if(code == RCL_RET_TIMEOUT) return Result::Idle;
    result_live_ = true;
    for(size_t i = 0; i < service_count_; ++i)
        if(wait_set_.services[i] != nullptr) return Result::ReadyServices;
    return Result::Idle;
}

bool RosWaitSet::service_ready(size_t index) const noexcept
{
    return live_ && !quarantined_ && result_live_ && index < service_count_ &&
           context_->ready() && entities_->uses_context(*context_) &&
           wait_set_.services[index] != nullptr;
}

RosWaitSet::Result RosWaitSet::stop()
{
    result_live_ = false;
    if(quarantined_) return Result::CleanupFailed;
    if(live_) {
        const auto code = rcl_wait_set_fini(&wait_set_);
        if(code != RCL_RET_OK) {
            quarantined_ = true;
            return failure(Stage::Cleanup, code, Result::CleanupFailed);
        }
    }
    wait_set_ = rcl_get_zero_initialized_wait_set();
    live_ = false;
    context_ = nullptr;
    entities_ = nullptr;
    service_count_ = 0;
    return Result::Stopped;
}
#endif
