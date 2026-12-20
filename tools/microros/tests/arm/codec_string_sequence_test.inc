/* Malformed synthetic ROS objects/wire; never machine commands. */
#include "smoothie_interfaces/msg/detail/motion_state__functions.h"
#include "smoothie_interfaces/msg/detail/motion_state__rosidl_typesupport_microxrcedds_c.h"

static unsigned string_failures;
static void string_check(bool accepted, const char *name)
{
    if (!accepted) {
        ++string_failures;
        printf("{\"type\":\"error\",\"check\":\"%s\"}\n", name);
    }
}
static void run_string_sequence_validation(void)
{
    smoothie_interfaces__msg__MotionState value = {0}, target = {0};
    if (!smoothie_interfaces__msg__MotionState__init(&value) ||
        !smoothie_interfaces__msg__MotionState__init(&target)) finish(98);
    if (!rosidl_runtime_c__String__Sequence__init(&value.axis_names, 1) ||
        !rosidl_runtime_c__String__Sequence__init(&target.axis_names, 1)) finish(98);
    text(&value.axis_names.data[0], 33, 'x');
    text(&target.axis_names.data[0], 33, 't');
    const message_type_support_callbacks_t *codec =
        ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c,
            smoothie_interfaces, msg, MotionState)()->data;
    ucdrBuffer buffer;
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    string_check(!codec->cdr_serialize(&value, &buffer), "reject_oversize_string_element");

    text(&value.axis_names.data[0], 32, 'x');
    memset(wire, 0xa5, sizeof(wire));
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    if (!codec->cdr_serialize(&value, &buffer)) finish(98);
    const size_t length = ucdr_buffer_length(&buffer);
    size_t data = 0;
    for (size_t i = 4; i + 34 < length; ++i) {
        if (wire[i - 4] != 33 || wire[i - 3] || wire[i - 2] || wire[i - 1]) continue;
        size_t j = 0;
        while (j < 32 && wire[i + j] == 'x') ++j;
        if (j == 32 && wire[i + 32] == 0) { data = i; break; }
    }
    if (!data || (data % 4) != 0) finish(98);
    /* Length 33 -> 34 consumes one existing padding byte before the next
     * uint32 sequence count. Subsequent fields retain their valid positions. */
    wire[data - 4] = 34;
    wire[data + 32] = 'x';
    wire[data + 33] = 0;
    ucdr_init_buffer(&buffer, wire, length);
    string_check(!codec->cdr_deserialize(&buffer, &target), "reject_oversize_wire_string_element");

    wire[data - 4] = 33;
    wire[data + 32] = 'x';  /* Declared payload has no terminator. */
    ucdr_init_buffer(&buffer, wire, length);
    string_check(!codec->cdr_deserialize(&buffer, &target), "reject_unterminated_wire_string_element");

    rosidl_runtime_c__String *element = &value.axis_names.data[0];
    const size_t capacity = element->capacity;
    element->capacity = 16; /* Allocation still exists, but declared storage ends first. */
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    string_check(!codec->cdr_serialize(&value, &buffer), "respect_element_storage_capacity");
    element->capacity = capacity;

    value.axis_names.capacity = 0; /* Keep allocation valid to detect missing validation safely. */
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    string_check(!codec->cdr_serialize(&value, &buffer), "respect_sequence_storage_capacity");
    value.axis_names.capacity = 1;

    char *allocation = element->data;
    element->data = NULL;
    element->size = 1;
    element->capacity = 0;
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    string_check(!codec->cdr_serialize(&value, &buffer), "reject_missing_nonempty_string_storage");
    element->data = allocation;
    element->capacity = capacity;
    text(element, 0, 'x');
    ucdr_init_buffer(&buffer, wire, sizeof(wire));
    string_check(codec->cdr_serialize(&value, &buffer), "accept_empty_string_element");
    smoothie_interfaces__msg__MotionState__fini(&value);
    smoothie_interfaces__msg__MotionState__fini(&target);
    if (string_failures) { fflush(stdout); finish(1); }
    printf("{\"type\":\"result\",\"message_type\":\"string_sequence_validation\",\"roundtrips\":0,\"validation_cases\":7}\n");
}
