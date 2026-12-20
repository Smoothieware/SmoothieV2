/* Real generated serializer and Micro-CDR, with metadata/deserialization stubs. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "generated_resource_type_support.c"
#include "smoothie_interfaces/msg/detail/named_value__functions.h"
#include "smoothie_interfaces/msg/detail/setting_value__functions.h"

#define METADATA_STUBS(T) \
const rosidl_type_hash_t * smoothie_interfaces__msg__##T##__get_type_hash(const rosidl_message_type_support_t *p) { (void)p; return NULL; } \
const rosidl_runtime_c__type_description__TypeDescription * smoothie_interfaces__msg__##T##__get_type_description(const rosidl_message_type_support_t *p) { (void)p; return NULL; } \
const rosidl_runtime_c__type_description__TypeSource__Sequence * smoothie_interfaces__msg__##T##__get_type_description_sources(const rosidl_message_type_support_t *p) { (void)p; return NULL; }
METADATA_STUBS(NamedValue)
METADATA_STUBS(SettingValue)
const rosidl_message_type_support_t * get_message_typesupport_handle_function(const rosidl_message_type_support_t *p, const char *s) { (void)s; return p; }
bool rosidl_runtime_c__String__assignn(rosidl_runtime_c__String *s, const char *v, size_t n) { (void)s; (void)v; (void)n; return false; }

int main(void)
{
    char short_text[33], long_text[97];
    memset(short_text, 's', 32); short_text[32] = '\0';
    memset(long_text, 'l', 96); long_text[96] = '\0';
    rosidl_runtime_c__String short_string = {short_text, 32, 33};
    rosidl_runtime_c__String long_string = {long_text, 96, 97};
    smoothie_interfaces__msg__NamedValue limits[9] = {0};
    for (size_t i = 0; i < 9; ++i) {
        limits[i].name = short_string;
        limits[i].value.text_value = long_string;
    }
    smoothie_interfaces__msg__ResourceDescriptor value = {0};
    value.id = value.family = value.parent = value.unit = value.frame = short_string;
    value.board_provenance = value.config_provenance = short_string;
    value.reason = long_string;
    value.limits.data = limits; value.limits.size = value.limits.capacity = 8;
    uint8_t storage[4096];
    for (size_t alignment = 0; alignment < 8; ++alignment) {
        bool bounded = false;
        size_t maximum = max_serialized_size_smoothie_interfaces__msg__ResourceDescriptor(&bounded, alignment);
        ucdrBuffer buffer;
        ucdr_init_buffer_origin_offset(&buffer, storage, sizeof(storage), 0, alignment);
        bool success = _ResourceDescriptor__cdr_serialize(&value, &buffer);
        size_t actual = ucdr_buffer_length(&buffer) - alignment;
        if (!success || !bounded || actual > maximum) {
            fprintf(stderr, "alignment=%zu success=%d bounded=%d maximum=%zu actual=%zu\n", alignment, success, bounded, maximum, actual);
            return 1;
        }
    }
    /* Construct hostile nested input by lengthening the first nested value. */
    ucdrBuffer encoded;
    ucdr_init_buffer(&encoded, storage, sizeof(storage));
    if (!_ResourceDescriptor__cdr_serialize(&value, &encoded)) return 1;
    size_t encoded_size = ucdr_buffer_length(&encoded), target = 0;
    unsigned matches = 0;
    for (size_t i = 0; i + 101 <= encoded_size; ++i) {
        if (storage[i] != 97 || storage[i + 1] || storage[i + 2] || storage[i + 3]) continue;
        size_t j = 0;
        while (j < 96 && storage[i + 4 + j] == 'l') ++j;
        if (j == 96 && storage[i + 100] == 0 && ++matches == 2) { target = i; break; }
    }
    if (!target || encoded_size + 1 > sizeof(storage)) return 1;
    storage[target] = 98;
    memmove(storage + target + 101, storage + target + 100, encoded_size - target - 100);
    storage[target + 100] = 'l';
    ++encoded_size;
    char input_short[64], input_long[128];
    rosidl_runtime_c__String incoming_short = {input_short, 0, sizeof(input_short)};
    rosidl_runtime_c__String incoming_long = {input_long, 0, sizeof(input_long)};
    smoothie_interfaces__msg__ResourceDescriptor incoming = {0};
    incoming.id = incoming.family = incoming.parent = incoming.unit = incoming.frame = incoming_short;
    incoming.board_provenance = incoming.config_provenance = incoming_short;
    incoming.reason = incoming_long;
    smoothie_interfaces__msg__NamedValue input_limits[9] = {0};
    for (size_t i = 0; i < 9; ++i) {
        input_limits[i].name = incoming_short;
        input_limits[i].value.text_value = incoming_long;
    }
    incoming.limits.data = input_limits;
    incoming.limits.capacity = 8;
    ucdrBuffer input;
    ucdr_init_buffer(&input, storage, encoded_size);
    if (_ResourceDescriptor__cdr_deserialize(&input, &incoming)) {
        fputs("nested oversized input failure was lost\n", stderr);
        return 1;
    }
    if (input_long[96] != 'l') {
        fputs("nested oversized input was not reached\n", stderr);
        return 1;
    }
    /* A wire count of nine must be rejected even if the destination has room. */
    ucdr_init_buffer(&encoded, storage, sizeof(storage));
    if (!_ResourceDescriptor__cdr_serialize(&value, &encoded)) return 1;
    encoded_size = ucdr_buffer_length(&encoded);
    target = 0;
    for (size_t i = 0; i + 8 <= encoded_size; ++i) {
        if (storage[i] == 8 && storage[i + 1] == 0 && storage[i + 2] == 0 && storage[i + 3] == 0 &&
            storage[i + 4] == 33 && storage[i + 5] == 0 && storage[i + 6] == 0 && storage[i + 7] == 0) {
            target = i; break;
        }
    }
    if (!target) return 1;
    storage[target] = 9;
    incoming.limits.size = 0;
    incoming.limits.capacity = 9;
    ucdr_init_buffer(&input, storage, encoded_size);
    if (_ResourceDescriptor__cdr_deserialize(&input, &incoming) || incoming.limits.size != 0) {
        fputs("oversized bounded nested input accepted\n", stderr);
        return 1;
    }
    value.limits.size = value.limits.capacity = 9;
    ucdrBuffer too_many;
    ucdr_init_buffer(&too_many, storage, sizeof(storage));
    if (_ResourceDescriptor__cdr_serialize(&value, &too_many)) {
        fputs("oversized bounded nested sequence accepted\n", stderr);
        return 1;
    }
    value.limits.size = value.limits.capacity = 8;
    char oversized[98];
    memset(oversized, 'z', 97); oversized[97] = '\0';
    limits[0].value.text_value.data = oversized;
    limits[0].value.text_value.size = 97;
    limits[0].value.text_value.capacity = sizeof(oversized);
    ucdrBuffer invalid;
    ucdr_init_buffer(&invalid, storage, sizeof(storage));
    if (_ResourceDescriptor__cdr_serialize(&value, &invalid)) {
        fputs("nested oversized string failure was lost\n", stderr);
        return 1;
    }
    return 0;
}
