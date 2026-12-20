/* Synthetic codec pilot: this is not a machine command or a board test.
 * Exercise real generated codecs in the candidate ARM library before deriving
 * middleware capacities. The full endpoint set still needs reconciliation. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "stm32h745xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "rosidl_runtime_c/string_functions.h"
#include "rosidl_typesupport_microxrcedds_c/message_type_support.h"
#include "smoothie_interfaces/srv/detail/list_resources__functions.h"
#include "smoothie_interfaces/srv/detail/list_resources__rosidl_typesupport_microxrcedds_c.h"
#include "smoothie_interfaces/srv/detail/run_cycle__functions.h"
#include "smoothie_interfaces/srv/detail/run_cycle__rosidl_typesupport_microxrcedds_c.h"
#include "smoothie_interfaces/msg/detail/temperature_state__functions.h"
#include "smoothie_interfaces/msg/detail/temperature_state__rosidl_typesupport_microxrcedds_c.h"
#include "smoothie_interfaces/msg/detail/named_value__functions.h"
#include "smoothie_interfaces/msg/detail/resource_descriptor__functions.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
static uint8_t wire[65536], copied[65536];
static unsigned scheduler_depth;
static void finish(unsigned result)
{
    unsigned args[2] = {0x20026, result};
    register unsigned reason __asm__("r0") = 0x20;
    register unsigned *argument __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
    for (;;) {}
}
int _write(int descriptor, const char *buffer, int length)
{
    (void)descriptor;
    for (int offset = 0; offset < length;) {
        char text[256];
        int count = length - offset;
        if (count > 255) count = 255;
        memcpy(text, buffer + offset, count);
        text[count] = 0;
        register unsigned reason __asm__("r0") = 4;
        register const char *argument __asm__("r1") = text;
        __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
        offset += count;
    }
    return length;
}
void vTaskSuspendAll(void) { ++scheduler_depth; }
BaseType_t xTaskResumeAll(void) { if (!scheduler_depth) finish(90); --scheduler_depth; return pdFALSE; }
void vApplicationMallocFailedHook(void) { finish(91); }
void vTaskSetTimeOutState(TimeOut_t *state) { state->xOverflowCount = 0; state->xTimeOnEntering = 0; }
bool smoothie_ros_clock_steady_ns(int64_t *value) { *value = 0; return true; }
bool smoothie_ros_clock_epoch_ns(int64_t *value) { (void)value; return false; }

static void text(rosidl_runtime_c__String *string, size_t length, char character)
{
    char value[length + 1];
    memset(value, character, length);
    if (!rosidl_runtime_c__String__assignn(string, value, length)) finish(92);
}
static void options(smoothie_interfaces__msg__NamedValue__Sequence *sequence, bool maximum)
{
    smoothie_interfaces__msg__NamedValue__Sequence__fini(sequence);
    if (!smoothie_interfaces__msg__NamedValue__Sequence__init(sequence, maximum ? 4 : 0)) finish(93);
    for (size_t i = 0; i < sequence->size; ++i) {
        smoothie_interfaces__msg__NamedValue *option = &sequence->data[i];
        text(&option->name, 32, 'a' + i);
        option->value.kind = 4;
        option->value.bool_value = true;
        option->value.integer_value = INT64_MAX;
        option->value.real_value = 3.25;
        text(&option->value.text_value, 96, 'A' + i);
    }
}
static void fill_resources(smoothie_interfaces__srv__ListResources_Response *value, bool maximum)
{
    text(&value->result.detail, maximum ? 96 : 0, 'd');
    value->generation = maximum ? UINT32_MAX : 0;
    value->total = maximum ? UINT16_MAX : 0;
    value->next_cursor = value->total;
    value->more = maximum;
    smoothie_interfaces__msg__ResourceDescriptor__Sequence__fini(&value->resources);
    if (!smoothie_interfaces__msg__ResourceDescriptor__Sequence__init(&value->resources, maximum ? 8 : 0)) finish(94);
    for (size_t i = 0; i < value->resources.size; ++i) {
        smoothie_interfaces__msg__ResourceDescriptor *resource = &value->resources.data[i];
        rosidl_runtime_c__String *strings[] = {&resource->id, &resource->family, &resource->parent,
            &resource->reason, &resource->unit, &resource->frame, &resource->board_provenance, &resource->config_provenance};
        for (size_t j = 0; j < 8; ++j) text(strings[j], j == 3 ? 96 : 32, 'a' + i + j);
        resource->operations = UINT64_MAX;
        resource->kind = UINT16_MAX;
        resource->measured_feedback = resource->readback_supported = resource->local_rule_owned = true;
        resource->handle_generation = UINT32_MAX;
        options(&resource->limits, true);
    }
}
static void fill_cycle(smoothie_interfaces__srv__RunCycle_Request *value, bool maximum)
{
    text(&value->resource_id, maximum ? 32 : 0, 'r');
    options(&value->options, maximum);
    memset(value->header.expected_boot_id, maximum ? 0xff : 0, 16);
    memset(value->header.request.client_session, maximum ? 0xfe : 0, 16);
    memset(value->header.lease.boot_id, maximum ? 0xfd : 0, 16);
    value->header.request.sequence = maximum ? UINT64_MAX : 0;
    value->header.lease.lease_id = maximum ? UINT64_MAX : 0;
    value->timeout_ms = maximum ? UINT32_MAX : 0;
}
static void fill_temperature(smoothie_interfaces__msg__TemperatureState *value, bool maximum)
{
    text(&value->id, maximum ? 32 : 0, 'i');
    // Proposed fixture cap for the upstream unbounded frame_id, not a qualified
    // production profile. The generated maximum correctly remains unbounded.
    text(&value->sample.header.frame_id, maximum ? 32 : 0, 'f');
    value->sample.temperature = 123.25;
    value->sample.variance = 0.125;
    value->target_celsius = 150.5;
    value->output_fraction = 0.25;
    value->min_celsius = -50.0;
    value->max_celsius = 300.0;
    value->sample_valid = maximum;
}
typedef size_t (*MaximumSize)(bool *, size_t);
static size_t exercise(const char *name, const void *value, void *target,
                       const rosidl_message_type_support_t *support, MaximumSize maximum_size,
                       bool expected_bounded)
{
    const message_type_support_callbacks_t *callbacks = support->data;
    size_t largest = 0;
    for (size_t alignment = 0; alignment < 8; ++alignment) {
        const size_t predicted = callbacks->get_serialized_size_with_initial_alignment(value, alignment);
        bool bounded = true;
        const size_t upper = maximum_size(&bounded, alignment);
        const char *stage = "serialize";
        size_t actual = 0;
        ucdrBuffer writer, reader, second;
        memset(wire, 0xa5, sizeof(wire));
        memset(copied, 0xa5, sizeof(copied));
        ucdr_init_buffer_origin_offset(&writer, wire, sizeof(wire), 0, alignment);
        if (!callbacks->cdr_serialize(value, &writer) || ucdr_buffer_has_error(&writer)) goto failed;
        const size_t total = ucdr_buffer_length(&writer);
        actual = total - alignment;
        stage = "size";
        if (predicted != actual || bounded != expected_bounded || (bounded && upper < actual)) goto failed;
        ucdr_init_buffer_origin_offset(&reader, wire, total, 0, alignment);
        stage = "deserialize";
        if (!callbacks->cdr_deserialize(&reader, target) || ucdr_buffer_has_error(&reader) ||
            ucdr_buffer_length(&reader) != total) goto failed;
        ucdr_init_buffer_origin_offset(&second, copied, sizeof(copied), 0, alignment);
        stage = "roundtrip";
        if (!callbacks->cdr_serialize(target, &second) || ucdr_buffer_length(&second) != total ||
            memcmp(wire, copied, total) != 0) goto failed;
        if (actual > largest) largest = actual;
        continue;
failed:
        printf("{\"type\":\"error\",\"message_type\":\"%s\",\"stage\":\"%s\",\"alignment\":%lu,\"actual\":%lu,\"predicted\":%lu,\"upper\":%lu,\"bounded\":%s}\n",
               name, stage, (unsigned long)alignment, (unsigned long)actual, (unsigned long)predicted, (unsigned long)upper, bounded ? "true" : "false");
        finish(1);
    }
    return largest;
}
#define CHECK_CODEC_PACKAGE(Package, Type, category, fill, bounded) do { \
    size_t sizes[2]; \
    for (unsigned maximum = 0; maximum < 2; ++maximum) { \
        Package##__##category##__##Type value = {0}, target = {0}; \
        if (!Package##__##category##__##Type##__init(&value) || \
            !Package##__##category##__##Type##__init(&target)) finish(95); \
        fill(&value, maximum); fill(&target, true); \
        sizes[maximum] = exercise(#Type, &value, &target, \
            ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c, Package, category, Type)(), \
            max_serialized_size_##Package##__##category##__##Type, bounded); \
        Package##__##category##__##Type##__fini(&value); \
        Package##__##category##__##Type##__fini(&target); \
    } \
    printf("{\"type\":\"result\",\"message_type\":\"%s\",\"minimum_fixture_bytes\":%lu,\"maximum_fixture_bytes\":%lu,\"roundtrips\":16}\n", \
           #Type, (unsigned long)sizes[0], (unsigned long)sizes[1]); \
} while (0)
#define CHECK_CODEC(Type, category, fill, bounded) \
    CHECK_CODEC_PACKAGE(smoothie_interfaces, Type, category, fill, bounded)

#ifdef CODEC_FULL_INVENTORY
#include "codec_inventory.inc"
#endif
#ifdef CODEC_STRING_SEQUENCE_VALIDATION
#include "codec_string_sequence_test.inc"
#endif
#ifdef CODEC_PACKET_RESERVATION
#include "packet_reservation_test.inc"
#endif
#ifdef CODEC_RELIABLE_REPLY
#include "reliable_reply_test.inc"
#endif
#ifdef CODEC_RELIABLE_REQUEST
#include "reliable_request_test.inc"
#endif

static void run(void)
{
#ifdef CODEC_RELIABLE_REQUEST
    run_reliable_request();
#elif defined(CODEC_RELIABLE_REPLY)
    run_reliable_reply();
#elif defined(CODEC_PACKET_RESERVATION)
    run_packet_reservation();
#elif defined(CODEC_STRING_SEQUENCE_VALIDATION)
    run_string_sequence_validation();
#elif defined(CODEC_FULL_INVENTORY)
    run_full_inventory();
#else
    CHECK_CODEC(ListResources_Response, srv, fill_resources, true);
    CHECK_CODEC(RunCycle_Request, srv, fill_cycle, true);
    CHECK_CODEC(TemperatureState, msg, fill_temperature, false);
#endif
    if (scheduler_depth) finish(96);
    fflush(stdout);
    finish(0);
}
void reset(void)
{
    // FPU access follows the bundled Hal/src/system_stm32h7xx.c SystemInit.
    SCB->CPACR |= ((3UL << (10 * 2)) | (3UL << (11 * 2)));
    __DSB(); __ISB();
    uint32_t *source = &_sidata;
    for (uint32_t *destination = &_sdata; destination < &_edata;) *destination++ = *source++;
    for (uint32_t *destination = &_sbss; destination < &_ebss;) *destination++ = 0;
    run();
}
__attribute__((section(".vectors"),used))
void (* const vectors[])(void) = {(void (*)(void))0x20400000, reset};
