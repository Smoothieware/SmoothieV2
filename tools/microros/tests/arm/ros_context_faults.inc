// Return failure after a real finalizer has already changed/released its object.
// Retrying that same finalizer would therefore be unsafe.
static bool inject_context_finalizer;
static unsigned context_finalizer_calls;
#define CONTEXT_FINALIZER_FAULT(name, type, selected) \
    extern "C" rcl_ret_t __real_##name(type *); \
    extern "C" rcl_ret_t __wrap_##name(type *object) \
    { \
        const auto code = __real_##name(object); \
        if(inject_context_finalizer && AGENT_CONTEXT_FAULT == selected) { \
            ++context_finalizer_calls; \
            if(code != RCL_RET_OK) finish(118); \
            return RCL_RET_ERROR; \
        } \
        return code; \
    }
CONTEXT_FINALIZER_FAULT(rcl_node_fini, rcl_node_t, 1)
CONTEXT_FINALIZER_FAULT(rcl_clock_fini, rcl_clock_t, 2)
CONTEXT_FINALIZER_FAULT(rcl_shutdown, rcl_context_t, 3)
CONTEXT_FINALIZER_FAULT(rcl_context_fini, rcl_context_t, 4)
#undef CONTEXT_FINALIZER_FAULT

[[noreturn]] static void check_context_quarantine(RosContext &context,
    const RosContext::Configuration &configuration, RosMemory &memory)
{
    inject_context_finalizer = true;
    if(context.stop() != RosContext::Result::CleanupFailed || context_finalizer_calls != 1 ||
       context.failure_stage() != RosContext::Stage::Cleanup || context.status() != RCL_RET_ERROR ||
       context.ready() || context.node() || context.clock() || context.context()) finish(119);
    if(context.stop() != RosContext::Result::CleanupFailed ||
       context.start(configuration) != RosContext::Result::CleanupFailed ||
       context_finalizer_calls != 1 || memory.stats().invalid_pointers) finish(120);
    // The entire isolated process ends while every uncertain owner is still
    // alive. No pool reset, default-allocator restore or attempted recovery.
    finish(0);
}
