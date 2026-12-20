// Test-only semihosting/UDP relay. No production socket or Ethernet emulation.
#include <rcl/graph.h>
#include <rmw_microros/ping.h>
#ifdef AGENT_CHECK_CANCEL_STATUS
#include <uxr/client/client.h>
static uint16_t pending_cancel;
static unsigned cancel_count;
extern "C" uint16_t __real_uxr_buffer_cancel_data(uxrSession *, uxrStreamId, uxrObjectId);
extern "C" uint16_t __wrap_uxr_buffer_cancel_data(uxrSession *session, uxrStreamId stream, uxrObjectId object)
{
    ++cancel_count;
    pending_cancel = __real_uxr_buffer_cancel_data(session, stream, object);
    return pending_cancel;
}
extern "C" bool __real_uxr_run_session_until_all_status(uxrSession *, int, const uint16_t *, uint8_t *, size_t);
extern "C" bool __wrap_uxr_run_session_until_all_status(uxrSession *session, int timeout,
    const uint16_t *requests, uint8_t *statuses, size_t count)
{
    for(size_t i = 0; i < count; ++i)
        if(pending_cancel && requests[i] == pending_cancel) finish(88);
    pending_cancel = 0; // Only the next wait can correspond to this cancellation.
    return __real_uxr_run_session_until_all_status(session, timeout, requests, statuses, count);
}
#endif
#ifdef AGENT_CONTEXT_FAULT
#include "ros_context_faults.inc"
#endif
static int request_handle = -1, response_handle = -1;

static int host_call(unsigned operation, void *arguments)
{
    register unsigned reason __asm__("r0") = operation;
    register void *argument __asm__("r1") = arguments;
    __asm__ volatile("bkpt 0xab" : "+r"(reason) : "r"(argument) : "memory");
    return static_cast<int>(reason);
}

static int open_pipe(const char *name, unsigned mode)
{
    uintptr_t arguments[] = {reinterpret_cast<uintptr_t>(name), mode, std::strlen(name)};
    return host_call(1, arguments);
}

static void transfer(unsigned operation, int handle, void *buffer, size_t length)
{
    auto *bytes = static_cast<uint8_t *>(buffer);
    while(length) {
        uintptr_t arguments[] = {static_cast<uintptr_t>(handle), reinterpret_cast<uintptr_t>(bytes), length};
        const int remaining = host_call(operation, arguments);
        if(remaining < 0 || static_cast<size_t>(remaining) >= length) finish(72);
        const size_t completed = length - static_cast<size_t>(remaining);
        bytes += completed;
        length -= completed;
    }
}

static uint32_t exchange(char command, const void *data, uint16_t length, uint32_t timeout)
{
    uint8_t header[7];
    header[0] = static_cast<uint8_t>(command);
    std::memcpy(header + 1, &length, 2);
    std::memcpy(header + 3, &timeout, 4);
    transfer(5, request_handle, header, sizeof header);
    if(command == 'W' && length) transfer(5, request_handle, const_cast<void *>(data), length);
    uint8_t response[12];
    transfer(6, response_handle, response, sizeof response);
    uint32_t status;
    std::memcpy(&status, response, 4);
    std::memcpy(&fixture_milliseconds, response + 4, 8);
    return status;
}

static bool agent_open(uxrCustomTransport *)
{
    if(request_handle < 0) request_handle = open_pipe("bridge-request", 5);
    if(response_handle < 0) response_handle = open_pipe("bridge-response", 1);
    if(request_handle < 0 || response_handle < 0) finish(71);
    return exchange('O', nullptr, 0, 0) == 0;
}
static bool agent_close(uxrCustomTransport *) { return exchange('C', nullptr, 0, 0) == 0; }
static size_t agent_write(uxrCustomTransport *, const uint8_t *data, size_t size, uint8_t *error)
{
    *error = 1;
    if(!size || size > 1024) return 0;
    const auto status = exchange('W', data, static_cast<uint16_t>(size), 0);
    if(status != size) return 0;
    *error = 0;
    return size;
}
static size_t agent_read(uxrCustomTransport *, uint8_t *data, size_t capacity, int timeout, uint8_t *error)
{
    *error = 1;
    if(!capacity || capacity > 1024 || timeout < 0) return 0;
    const auto status = exchange('R', nullptr, static_cast<uint16_t>(capacity), static_cast<uint32_t>(timeout));
    if(status == UINT32_MAX) return 0;
    if(status > capacity) finish(74);
    if(status) transfer(6, response_handle, data, status);
    *error = 0;
    return status;
}

#ifdef ALLOCATOR_CONTEXT_GRAPH
#include "RosEntities.h"
#ifdef AGENT_WAIT_SET
#include "RosWaitSet.h"
#ifdef AGENT_WAIT_SET_FAULT
#include "ros_wait_set_faults.inc"
#endif
#endif
#ifdef AGENT_ENTITY_FAULTS
#include "ros_entity_faults.inc"
#endif
// One semihosting SYS_WRITE0 line, parsed by check_context_agent.py:
// "ros_memory high_water_bytes=N peak_segments=M". No printf: the fixture
// forbids every heap call.
static char *append_decimal(char *out, size_t value)
{
    char digits[24];
    unsigned n = 0;
    do { digits[n++] = static_cast<char>('0' + value % 10); value /= 10; } while(value);
    while(n) *out++ = digits[--n];
    return out;
}
static void report_memory(const RosMemory::Stats &stats)
{
    static const char a[] = "ros_memory high_water_bytes=", b[] = " peak_segments=";
    char line[96];
    char *out = line;
    for(const char *c = a; *c; ++c) *out++ = *c;
    out = append_decimal(out, stats.high_water_bytes);
    for(const char *c = b; *c; ++c) *out++ = *c;
    out = append_decimal(out, stats.peak_segments);
    *out++ = '\n';
    *out = '\0';
    register unsigned reason __asm__("r0") = 0x04;
    register char *argument __asm__("r1") = line;
    __asm__ volatile("bkpt 0xab" : "+r"(reason) : "r"(argument) : "memory");
}
static void run_graph(RosContext &context, RosMemory &memory)
{
    RosEntities entities;
#if defined(AGENT_ENTITY_FAULTS) && AGENT_ENTITY_FAULTS == 1
    check_init_failures(entities, context, memory);
#endif
    if(entities.start(context) != RosEntities::Result::Ready) finish(100);
    if(entities.publisher_count() != 13 || entities.service_count() != 26) finish(101);
    if(!entities.publisher(12) || entities.publisher(13) ||
       !entities.service(25) || entities.service(26)) finish(102);
    if(entities.start(context) != RosEntities::Result::Busy) finish(103);
#ifdef AGENT_WAIT_SET
    const auto before_wait = memory.stats().active_allocations;
    RosWaitSet wait;
    if(wait.stop() != RosWaitSet::Result::Stopped || wait.service_ready(0)) finish(110);
#if defined(AGENT_WAIT_SET_FAULT) && AGENT_WAIT_SET_FAULT == 1
    if(wait.start(context, entities) != RosWaitSet::Result::InitializationFailed ||
       wait.status() != RCL_RET_BAD_ALLOC || memory.stats().active_allocations != before_wait ||
       wait.stop() != RosWaitSet::Result::Stopped) finish(125);
#endif
#if defined(AGENT_WAIT_SET_FAULT) && AGENT_WAIT_SET_FAULT == 2
    if(wait.start(context, entities) != RosWaitSet::Result::CleanupFailed) finish(126);
    check_wait_quarantine(wait, context, entities, memory, RosWaitSet::Stage::Initialization);
#endif
    if(wait.start(context, entities) != RosWaitSet::Result::Ready) finish(111);
#if defined(AGENT_WAIT_SET_FAULT) && AGENT_WAIT_SET_FAULT == 4
    if(wait.wait(0) != RosWaitSet::Result::WaitFailed ||
       wait.failure_stage() != RosWaitSet::Stage::Wait || wait.status() != RCL_RET_ERROR) finish(127);
    if(wait.wait(0) != RosWaitSet::Result::Idle ||
       wait.failure_stage() != RosWaitSet::Stage::None || wait.status()) finish(128);
#endif
    if(wait.start(context, entities) != RosWaitSet::Result::Busy) finish(112);
    if(wait.wait(11) != RosWaitSet::Result::InvalidTimeout) finish(113);
    const auto allocated = memory.stats().active_allocations;
    for(unsigned i = 0; i < 100; ++i) {
        if(wait.wait(i % 2) != RosWaitSet::Result::Idle) finish(114);
        for(size_t service = 0; service < 27; ++service)
            if(wait.service_ready(service)) finish(115);
        if(memory.stats().active_allocations != allocated) finish(116);
    }
#if defined(AGENT_WAIT_SET_FAULT) && AGENT_WAIT_SET_FAULT == 3
    if(wait.stop() != RosWaitSet::Result::CleanupFailed) finish(129);
    check_wait_quarantine(wait, context, entities, memory, RosWaitSet::Stage::Cleanup);
#endif
    if(wait.stop() != RosWaitSet::Result::Stopped ||
       wait.stop() != RosWaitSet::Result::Stopped || wait.service_ready(0)) finish(117);
    if(memory.stats().active_allocations != before_wait) finish(118);
#endif
#if defined(AGENT_ENTITY_FAULTS) && AGENT_ENTITY_FAULTS > 1
    check_finalizer_quarantine(entities, context, memory);
#endif
    if(entities.stop() != RosEntities::Result::Stopped ||
       entities.stop() != RosEntities::Result::Stopped) finish(104);
    if(entities.publisher(0) || entities.service(0)) finish(105);
}
#if defined(AGENT_ENTITY_FAULTS) || defined(AGENT_WAIT_SET_FAULT)
static constexpr unsigned agent_cycles = 1;
#else
static constexpr unsigned agent_cycles = 5;
#endif
#else
#ifdef AGENT_CONTEXT_FAULT
static constexpr unsigned agent_cycles = 1;
#else
static constexpr unsigned agent_cycles = 1000;
#endif
#endif

static void run_agent_context(RosMemory &memory)
{
    static unsigned transport_identity;
    RosContext context(memory);
    RosContext::Configuration config{173, 0x31300000, "smoothie", "/smoothie/agent_fixture",
                                     &transport_identity, agent_open, agent_close, agent_write, agent_read};
    size_t high_water = 0;
    for(unsigned cycle = 0; cycle < agent_cycles; ++cycle) {
        config.client_key = 0x31300000 + cycle;
        if(context.start(config) != RosContext::Result::Ready) finish(75);
        if(!context.ready() || !context.node() || !context.context() || !context.clock()) finish(76);
        size_t domain = 0;
        if(rcl_context_get_domain_id(context.context(), &domain) != RCL_RET_OK || domain != 173) finish(77);
        if(context.start(config) != RosContext::Result::Busy) finish(78);
        if(std::strcmp(rcl_node_get_name(context.node()), "smoothie") ||
           std::strcmp(rcl_node_get_namespace(context.node()), "/smoothie/agent_fixture")) finish(82);
#ifdef AGENT_CONTEXT_FAULT
        check_context_quarantine(context, config, memory);
#endif
#ifdef ALLOCATOR_CONTEXT_GRAPH
        const size_t before_graph = memory.stats().active_allocations;
        run_graph(context, memory);
        if(memory.stats().active_allocations != before_graph) finish(86);
#endif
        // The live-session ping must not invoke custom open/close again.
        if(rmw_uros_ping_agent(100, 1) != RMW_RET_OK) finish(85);
        if(context.stop() != RosContext::Result::Stopped) finish(79);
        const auto stats = memory.stats();
        if(stats.active_allocations || stats.invalid_pointers || stats.allocation_failures) finish(80);
        if(cycle && stats.high_water_bytes != high_water) finish(81);
        high_water = stats.high_water_bytes;
        if(!memory.reset()) finish(83);
    }
#if defined(AGENT_CHECK_CANCEL_STATUS) && !defined(AGENT_ENTITY_FAULTS)
    if(cancel_count != agent_cycles * 26) finish(89);
#endif
#ifdef ALLOCATOR_CONTEXT_GRAPH
    report_memory(memory.stats());  // sizes the production arena and segment table
#endif
    uintptr_t request = static_cast<uintptr_t>(request_handle), response = static_cast<uintptr_t>(response_handle);
    if(host_call(2, &request) || host_call(2, &response)) finish(84);
    request_handle = response_handle = -1;
}
