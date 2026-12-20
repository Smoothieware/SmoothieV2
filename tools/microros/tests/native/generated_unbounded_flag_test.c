/* An unbounded string preceding a bounded nested type must remain unbounded. */
#include <stdbool.h>
#include <stdio.h>
#include "geometry_msgs/msg/detail/transform_stamped__rosidl_typesupport_microxrcedds_c.h"

int main(void)
{
    bool bounded = true;
    (void)max_serialized_size_geometry_msgs__msg__TransformStamped(&bounded, 0);
    if (bounded) {
        fputs("unbounded TransformStamped incorrectly reported bounded\n", stderr);
        return 1;
    }
    return 0;
}
