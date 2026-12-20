/* Maximum sizes must account for bounded nested sequences and their members. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "smoothie_interfaces/msg/detail/resource_descriptor__struct.h"
#include "smoothie_interfaces/msg/detail/resource_descriptor__rosidl_typesupport_microxrcedds_c.h"

int main(void)
{
    for (size_t alignment = 0; alignment < 8; ++alignment) {
        bool bounded = false;
        size_t maximum = max_serialized_size_smoothie_interfaces__msg__ResourceDescriptor(&bounded, alignment);
        /* Eight names and values alone contain at least 8 * (32 + 96) bytes. */
        if (!bounded || maximum < 8 * (32 + 96)) {
            fprintf(stderr, "alignment=%zu bounded=%d maximum=%zu\n", alignment, bounded, maximum);
            return 1;
        }
    }
    return 0;
}
