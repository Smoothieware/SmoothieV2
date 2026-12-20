/* Run against actual generated type support; the maximum must cover a full bounded string. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "smoothie_interfaces/msg/detail/setting_value__struct.h"
#include "smoothie_interfaces/msg/detail/setting_value__rosidl_typesupport_microxrcedds_c.h"

int main(void)
{
    char text[97];
    memset(text, 'x', sizeof(text) - 1);
    text[96] = '\0';
    smoothie_interfaces__msg__SettingValue value = {0};
    value.text_value.data = text;
    value.text_value.size = 96;
    value.text_value.capacity = sizeof(text);
    for (size_t alignment = 0; alignment < 8; ++alignment) {
        bool bounded = false;
        size_t maximum = max_serialized_size_smoothie_interfaces__msg__SettingValue(&bounded, alignment);
        size_t actual = get_serialized_size_smoothie_interfaces__msg__SettingValue(&value, alignment);
        if (!bounded || maximum < actual) {
            fprintf(stderr, "alignment=%zu bounded=%d maximum=%zu actual=%zu\n", alignment, bounded, maximum, actual);
            return 1;
        }
    }
    return 0;
}
