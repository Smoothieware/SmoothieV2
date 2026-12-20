// Fault injection is isolated to this ARM consumer, never production code.
static unsigned wait_init_calls, wait_fini_calls, wait_calls;
#if AGENT_WAIT_SET_FAULT == 1 || AGENT_WAIT_SET_FAULT == 2
extern "C" rcl_ret_t __real_rcl_wait_set_init(rcl_wait_set_t *, size_t, size_t, size_t,
                                             size_t, size_t, size_t, rcl_context_t *, rcl_allocator_t);
extern "C" rcl_ret_t __wrap_rcl_wait_set_init(rcl_wait_set_t *set, size_t subscriptions,
    size_t guards, size_t timers, size_t clients, size_t services, size_t events,
    rcl_context_t *context, rcl_allocator_t allocator)
{
    ++wait_init_calls;
#if AGENT_WAIT_SET_FAULT == 1
    if(wait_init_calls == 1) return RCL_RET_BAD_ALLOC;
#endif
    const auto code = __real_rcl_wait_set_init(set, subscriptions, guards, timers,
                                              clients, services, events, context, allocator);
#if AGENT_WAIT_SET_FAULT == 2
    if(code == RCL_RET_OK) return RCL_RET_ERROR;
#endif
    return code;
}
#endif
#if AGENT_WAIT_SET_FAULT == 3
extern "C" rcl_ret_t __real_rcl_wait_set_fini(rcl_wait_set_t *);
extern "C" rcl_ret_t __wrap_rcl_wait_set_fini(rcl_wait_set_t *set)
{
    ++wait_fini_calls;
    const auto code = __real_rcl_wait_set_fini(set);
    return code == RCL_RET_OK ? RCL_RET_ERROR : code;
}
#endif
#if AGENT_WAIT_SET_FAULT == 4
extern "C" rcl_ret_t __real_rcl_wait(rcl_wait_set_t *, int64_t);
extern "C" rcl_ret_t __wrap_rcl_wait(rcl_wait_set_t *set, int64_t timeout)
{
    if(++wait_calls == 1) return RCL_RET_ERROR;
    return __real_rcl_wait(set, timeout);
}
#endif
#if AGENT_WAIT_SET_FAULT == 2 || AGENT_WAIT_SET_FAULT == 3
static void check_wait_quarantine(RosWaitSet &wait, RosContext &context, RosEntities &entities,
                                  RosMemory &memory, RosWaitSet::Stage stage)
{
    if(wait.failure_stage() != stage || wait.status() != RCL_RET_ERROR) finish(120);
    if(wait.stop() != RosWaitSet::Result::CleanupFailed ||
       wait.start(context, entities) != RosWaitSet::Result::CleanupFailed ||
       wait.wait(0) != RosWaitSet::Result::CleanupFailed || wait.service_ready(0)) finish(121);
    if(!context.ready() || !entities.ready() || !memory.stats().active_allocations ||
       memory.stats().invalid_pointers) finish(122);
#if AGENT_WAIT_SET_FAULT == 2
    if(wait_init_calls != 1) finish(123);
#else
    if(wait_fini_calls != 1) finish(124);
#endif
    // Keep all uncertain owners alive until this isolated process exits.
    finish(0);
}
#endif
