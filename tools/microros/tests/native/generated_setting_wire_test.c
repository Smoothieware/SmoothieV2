/* Include the generated C to exercise its actual private serialization callback. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "generated_setting_type_support.c"

int main(void)
{
    char text[98];
    uint8_t storage[256];
    memset(text, 'x', sizeof(text) - 1);
    smoothie_interfaces__msg__SettingValue value = {0};
    value.text_value.data = text;
    value.text_value.capacity = sizeof(text);
    for (size_t length = 0; length <= 96; ++length) {
        text[length] = '\0';
        value.text_value.size = length;
        ucdrBuffer buffer;
        ucdr_init_buffer(&buffer, storage, sizeof(storage));
        bool bounded = false;
        size_t maximum = max_serialized_size_smoothie_interfaces__msg__SettingValue(&bounded, 0);
        if (!_SettingValue__cdr_serialize(&value, &buffer) || !bounded ||
            ucdr_buffer_length(&buffer) > maximum) {
            fprintf(stderr, "string=%zu bounded=%d max=%zu serialized=%zu\n",
                    length, bounded, maximum, ucdr_buffer_length(&buffer));
            return 1;
        }
        text[length] = 'x';
    }
    text[5] = '\0';
    value.text_value.capacity = 5;
    ucdrBuffer bad_capacity;
    ucdr_init_buffer(&bad_capacity, storage, sizeof(storage));
    if (_SettingValue__cdr_serialize(&value, &bad_capacity)) {
        fputs("string terminator beyond declared capacity accepted\n", stderr);
        return 1;
    }
    text[5] = 'x';
    value.text_value.capacity = sizeof(text);
    text[96] = 'x';
    text[97] = '\0';
    value.text_value.size = 97;
    ucdrBuffer oversized;
    ucdr_init_buffer(&oversized, storage, sizeof(storage));
    if (_SettingValue__cdr_serialize(&value, &oversized)) {
        fputs("oversized bounded string accepted\n", stderr);
        return 1;
    }
    /* Encode the oversized value directly so the receiver sees hostile input. */
    ucdrBuffer encoded;
    ucdr_init_buffer(&encoded, storage, sizeof(storage));
    if (!ucdr_serialize_uint8_t(&encoded, 0) || !ucdr_serialize_bool(&encoded, false) ||
        !ucdr_serialize_int64_t(&encoded, 0) || !ucdr_serialize_double(&encoded, 0) ||
        !ucdr_serialize_sequence_char(&encoded, text, 98)) return 1;
    size_t encoded_size = ucdr_buffer_length(&encoded);
    char received[128];
    smoothie_interfaces__msg__SettingValue incoming = {0};
    incoming.text_value.data = received;
    incoming.text_value.capacity = sizeof(received);
    ucdrBuffer input;
    ucdr_init_buffer(&input, storage, encoded_size);
    if (_SettingValue__cdr_deserialize(&input, &incoming)) {
        fputs("oversized bounded string accepted on input\n", stderr);
        return 1;
    }
    text[96] = '\0';
    value.text_value.size = 96;
    ucdrBuffer complete;
    ucdr_init_buffer(&complete, storage, sizeof(storage));
    if (!_SettingValue__cdr_serialize(&value, &complete)) return 1;
    const size_t required = ucdr_buffer_length(&complete);
    for (size_t capacity = 0; capacity < required; ++capacity) {
        ucdrBuffer short_buffer;
        ucdr_init_buffer(&short_buffer, storage, capacity);
        if (_SettingValue__cdr_serialize(&value, &short_buffer)) {
            fprintf(stderr, "short buffer accepted: capacity=%zu required=%zu\n", capacity, required);
            return 1;
        }
    }
    return 0;
}
