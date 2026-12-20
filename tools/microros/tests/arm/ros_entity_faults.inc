// Fault injection surrounds the real rcl functions. Successful preceding
// entities still allocate, communicate with the Agent and finalize normally.
static unsigned init_index, finalizer_calls;
static int init_failure_at = -1;
static bool inject_finalizer;
extern "C" rcl_ret_t __real_rcl_publisher_init(rcl_publisher_t *, const rcl_node_t *,
    const rosidl_message_type_support_t *, const char *, const rcl_publisher_options_t *);
extern "C" rcl_ret_t __wrap_rcl_publisher_init(rcl_publisher_t *publisher, const rcl_node_t *node,
    const rosidl_message_type_support_t *type, const char *name, const rcl_publisher_options_t *options)
{
    if(static_cast<int>(init_index++) == init_failure_at) return RCL_RET_BAD_ALLOC;
    return __real_rcl_publisher_init(publisher, node, type, name, options);
}
extern "C" rcl_ret_t __real_rcl_service_init(rcl_service_t *, const rcl_node_t *,
    const rosidl_service_type_support_t *, const char *, const rcl_service_options_t *);
extern "C" rcl_ret_t __wrap_rcl_service_init(rcl_service_t *service, const rcl_node_t *node,
    const rosidl_service_type_support_t *type, const char *name, const rcl_service_options_t *options)
{
    if(static_cast<int>(init_index++) == init_failure_at) return RCL_RET_BAD_ALLOC;
    return __real_rcl_service_init(service, node, type, name, options);
}
extern "C" rcl_ret_t __real_rcl_service_fini(rcl_service_t *, rcl_node_t *);
extern "C" rcl_ret_t __wrap_rcl_service_fini(rcl_service_t *service, rcl_node_t *node)
{
    const auto code = __real_rcl_service_fini(service, node);
    if(inject_finalizer && AGENT_ENTITY_FAULTS == 2) {
        ++finalizer_calls;
        if(code != RCL_RET_OK) finish(110);
        return RCL_RET_ERROR;
    }
    return code;
}
extern "C" rcl_ret_t __real_rcl_publisher_fini(rcl_publisher_t *, rcl_node_t *);
extern "C" rcl_ret_t __wrap_rcl_publisher_fini(rcl_publisher_t *publisher, rcl_node_t *node)
{
    const auto code = __real_rcl_publisher_fini(publisher, node);
    if(inject_finalizer && AGENT_ENTITY_FAULTS == 3) {
        ++finalizer_calls;
        if(code != RCL_RET_OK) finish(111);
        return RCL_RET_ERROR;
    }
    return code;
}

static void check_init_failures(RosEntities &entities, RosContext &context, RosMemory &memory)
{
    const auto baseline = memory.stats().active_allocations;
    for(unsigned failure = 0; failure < 39; ++failure) {
        init_index = 0;
        init_failure_at = static_cast<int>(failure);
        if(entities.start(context) != RosEntities::Result::InitializationFailed) finish(112);
        const auto stage = failure < 13 ? RosEntities::Stage::Publisher : RosEntities::Stage::Service;
        const auto index = failure < 13 ? failure : failure - 13;
        if(entities.failure_stage() != stage || entities.failure_index() != index ||
           entities.status() != RCL_RET_BAD_ALLOC || entities.ready() ||
           entities.publisher(0) || entities.service(0)) finish(113);
        if(entities.stop() != RosEntities::Result::Stopped ||
           memory.stats().active_allocations != baseline || memory.stats().invalid_pointers) finish(114);
    }
    init_failure_at = -1;
    init_index = 0;
}

[[noreturn]] static void check_finalizer_quarantine(RosEntities &entities,
                                                   RosContext &context, RosMemory &memory)
{
    inject_finalizer = true;
    if(entities.stop() != RosEntities::Result::CleanupFailed || finalizer_calls != 1 ||
       entities.failure_stage() != RosEntities::Stage::Cleanup ||
       entities.status() != RCL_RET_ERROR || entities.ready()) finish(115);
    if(entities.stop() != RosEntities::Result::CleanupFailed ||
       entities.start(context) != RosEntities::Result::CleanupFailed || finalizer_calls != 1 ||
       entities.publisher(0) || entities.service(0)) finish(116);
    if(!memory.stats().active_allocations || memory.stats().invalid_pointers) finish(117);
    // Model a finalizer that already released its own object before returning
    // failure. The remaining graph, context, pool and socket stay quarantined.
    // End this isolated emulator process without resetting/restoring/reusing
    // any uncertain state. Python then stops only its owned native Agent.
    finish(0);
}
