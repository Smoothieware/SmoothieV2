// Synthetic Cortex-M7 consumer test. Emulator memory is not board memory fit.
#include "RosAllocator.h"
#include "RosMemory.h"
#include "stm32h745xx.h"
#include "rosidl_runtime_c/string_functions.h"
#include "smoothie_interfaces/srv/detail/list_resources__functions.h"
#if defined(ALLOCATOR_INIT_OPTIONS) || defined(ALLOCATOR_CONTEXT_FAILURE) || defined(ALLOCATOR_CONTEXT_AGENT)
#include "rcl/init_options.h"
#include "FreeRTOS.h"
#include "task.h"
#endif
#if defined(ALLOCATOR_CONTEXT_FAILURE) || defined(ALLOCATOR_CONTEXT_AGENT)
#include "RosContext.h"
#endif
#include <cstring>

extern "C" uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
alignas(std::max_align_t) static unsigned char storage[65536];

[[noreturn]] static void finish(unsigned result)
{
    unsigned args[2] = {0x20026, result};
    register unsigned reason __asm__("r0") = 0x20;
    register unsigned *argument __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
    for (;;) {}
}

// Any fallback to the global heap is a failure, including newlib internals.
extern "C" void *__wrap_malloc(size_t) { finish(91); }
extern "C" void *__wrap_calloc(size_t, size_t) { finish(92); }
extern "C" void *__wrap_realloc(void *, size_t) { finish(93); }
extern "C" void __wrap_free(void *) { finish(94); }
extern "C" void *__wrap__malloc_r(void *, size_t) { finish(95); }
extern "C" void *__wrap__calloc_r(void *, size_t, size_t) { finish(96); }
extern "C" void *__wrap__realloc_r(void *, void *, size_t) { finish(97); }
extern "C" void __wrap__free_r(void *, void *) { finish(98); }

#if defined(ALLOCATOR_INIT_OPTIONS) || defined(ALLOCATOR_CONTEXT_FAILURE) || defined(ALLOCATOR_CONTEXT_AGENT)
static uint64_t fixture_milliseconds;
static uint64_t fixture_now_ms()
{
#ifdef ALLOCATOR_CONTEXT_AGENT
    // QEMU v7.2 semihosting/arm-compat-semi.c SYS_ELAPSED and SYS_TICKFREQ:
    // elapsed uses the host clock in nanoseconds, independently of packet I/O.
    // This is a test clock, not the production FreeRTOS time implementation.
    uint64_t elapsed = 0;
    register unsigned reason __asm__("r0") = 0x30;
    register uint64_t *argument __asm__("r1") = &elapsed;
    __asm__ volatile("bkpt 0xab" : "+r"(reason) : "r"(argument) : "memory");
    if(reason) finish(87);
    return elapsed / 1000000;
#else
    return fixture_milliseconds;
#endif
}
#ifdef ALLOCATOR_PRODUCTION_CLOCK
// Only the kernel boundary is synthetic; compile the actual firmware clock
// provider, including its unavailable UTC behavior, into Agent checks.
extern "C" BaseType_t xTaskGetSchedulerState() { return taskSCHEDULER_RUNNING; }
#else
extern "C" bool smoothie_ros_clock_steady_ns(int64_t *value)
{
    *value = static_cast<int64_t>(fixture_now_ms() * 1000000); return true;
}
extern "C" bool smoothie_ros_clock_epoch_ns(int64_t *value) { *value = 0; return true; }
#endif
extern "C" void vTaskSetTimeOutState(TimeOut_t *state)
{
    const auto now = fixture_now_ms();
    state->xOverflowCount = static_cast<BaseType_t>(now >> 32);
    state->xTimeOnEntering = static_cast<TickType_t>(now);
}
#endif

#ifdef ALLOCATOR_CONTEXT_AGENT
#include "ros_context_agent.inc"
#endif

#ifdef ALLOCATOR_CONTEXT_FAILURE
static unsigned opens;
alignas(std::max_align_t) static unsigned char pressure_storage[65536];
static bool fail_open(uxrCustomTransport *) { ++opens; return false; }
static bool close_transport(uxrCustomTransport *) { return true; }
static size_t write_transport(uxrCustomTransport *, const uint8_t *, size_t, uint8_t *error)
{
    *error = 1; return 0;
}
static size_t read_transport(uxrCustomTransport *, uint8_t *, size_t, int, uint8_t *error)
{
    *error = 1; return 0;
}
#endif

static void run()
{
    // Stack placement is test-only; runtime pool metadata must be accounted
    // outside its task stack. No C++ static initialization or global heap.
    RosMemory memory(storage, sizeof storage);
    auto allocator = RosAllocator::for_memory(memory);
    auto previous = rcutils_get_default_allocator();
    if(!rcutils_set_default_allocator(&allocator)) finish(13);
    if(rcutils_get_default_allocator().state != &memory) finish(14);
#ifdef ALLOCATOR_CONTEXT_AGENT
    run_agent_context(memory);
#elif defined(ALLOCATOR_CONTEXT_FAILURE)
    RosContext context(memory);
    RosContext::Configuration config{1, 0x12345678, "smoothie", "/smoothie/test", &opens,
                                     fail_open, close_transport, write_transport, read_transport};
    if(context.stop() != RosContext::Result::Stopped) finish(40);
    const unsigned before = opens;
    for(unsigned cycle = 0; cycle < 100; ++cycle) {
        if(context.start(config) != RosContext::Result::InitializationFailed) finish(41);
        if(context.ready() || context.node() || context.context() || context.clock()) finish(42);
        if(context.stop() != RosContext::Result::Stopped) finish(43);
        if(memory.stats().active_allocations || memory.stats().invalid_pointers) finish(44);
    }
    // Every retry must reach the real RMW transport boundary; a leaked static
    // session/option slot must not silently turn later attempts into failures
    // before transport initialization.
    if(opens != before + 100 || !memory.reset()) finish(45);
    auto invalid = config;
    invalid.client_key = 0;
    if(context.start(invalid) != RosContext::Result::InvalidConfiguration ||
       memory.stats().active_allocations || opens != before + 100) finish(46);
    if(!rcutils_set_default_allocator(&previous)) finish(47);
    if(context.start(config) != RosContext::Result::AllocatorMismatch) finish(48);
    if(!rcutils_set_default_allocator(&allocator)) finish(49);
    const size_t capacities[] = {32, 64, 128, 256, 512, 1024, 4096, 65536};
    for(size_t capacity : capacities) {
        RosMemory limited(pressure_storage, capacity);
        auto limited_allocator = RosAllocator::for_memory(limited);
        if(!rcutils_set_default_allocator(&limited_allocator)) finish(50);
        RosContext limited_context(limited);
        const unsigned prior_opens = opens;
        for(unsigned attempt = 0; attempt < 5; ++attempt) {
            if(limited_context.start(config) != RosContext::Result::InitializationFailed) finish(51);
            if(limited_context.stop() != RosContext::Result::Stopped ||
               limited.stats().active_allocations || limited.stats().invalid_pointers) finish(52);
        }
        if(capacity == sizeof pressure_storage && opens != prior_opens + 5) finish(53);
        if(!limited.reset() || !rcutils_set_default_allocator(&allocator)) finish(54);
    }
#elif defined(ALLOCATOR_INIT_OPTIONS)
    auto source = rcl_get_zero_initialized_init_options();
    auto destination = rcl_get_zero_initialized_init_options();
    if(rcl_init_options_init(&source, allocator) != RCL_RET_OK) finish(23);
    if(rcl_init_options_init(&destination, allocator) != RCL_RET_OK) finish(24);
    if(rcl_init_options_fini(&destination) != RCL_RET_OK) finish(25);
    // The pinned public API explicitly permits copying into a finalized object.
    if(rcl_init_options_copy(&source, &destination) != RCL_RET_OK) finish(26);
    if(rcl_init_options_fini(&destination) != RCL_RET_OK) finish(27);
    if(rcl_init_options_fini(&source) != RCL_RET_OK) finish(28);
    // Three pinned RMW option slots: exhaust them, then retry the failed object
    // after releasing capacity. Failure must not retain a freed rcl impl pointer.
    rcl_init_options_t holders[3]{};
    for(auto &holder : holders) {
        holder = rcl_get_zero_initialized_init_options();
        if(rcl_init_options_init(&holder, allocator) != RCL_RET_OK) finish(29);
    }
    auto retry = rcl_get_zero_initialized_init_options();
    const size_t before = memory.stats().used_bytes;
    if(rcl_init_options_init(&retry, allocator) == RCL_RET_OK) finish(30);
    if(memory.stats().used_bytes != before) finish(31);
    for(auto &holder : holders) if(rcl_init_options_fini(&holder) != RCL_RET_OK) finish(32);
    if(rcl_init_options_init(&retry, allocator) != RCL_RET_OK) finish(33);
    if(rcl_init_options_fini(&retry) != RCL_RET_OK) finish(34);
    if(memory.stats().used_bytes || memory.stats().invalid_pointers || !memory.reset()) finish(35);
#else
    size_t high_water = 0;
    for(unsigned cycle = 0; cycle < 1000; ++cycle) {
        smoothie_interfaces__srv__ListResources_Response response{};
        if(!smoothie_interfaces__srv__ListResources_Response__init(&response)) finish(15);
        if(!rosidl_runtime_c__String__assign(&response.result.detail, "bounded allocator consumer")) finish(16);
        if(std::strcmp(response.result.detail.data, "bounded allocator consumer")) finish(17);
        if(!memory.stats().active_allocations || memory.reset()) finish(18);
        smoothie_interfaces__srv__ListResources_Response__fini(&response);
        const auto stats = memory.stats();
        if(stats.used_bytes || stats.active_allocations || stats.invalid_pointers || stats.allocation_failures) finish(19);
        if(cycle && stats.high_water_bytes != high_water) finish(20);
        high_water = stats.high_water_bytes;
        if(!memory.reset()) finish(21);
    }
#endif
    if(!rcutils_set_default_allocator(&previous)) finish(22);
    finish(0);
}

extern "C" void reset()
{
    // Same FPU setup as the existing codec fixture; no physical board settings.
    SCB->CPACR |= ((3UL << (10 * 2)) | (3UL << (11 * 2)));
    __DSB(); __ISB();
    uint32_t *source = &_sidata;
    for(uint32_t *destination = &_sdata; destination < &_edata;) *destination++ = *source++;
    for(uint32_t *destination = &_sbss; destination < &_ebss;) *destination++ = 0;
    run();
}
__attribute__((section(".vectors"), used))
void (*const vectors[])(void) = {(void (*)(void))0x20400000, reset};
