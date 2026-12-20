// micro-ROS build contracts. Compiled only with MICROROS=1 (see Rakefile).
// The static assertions fail the build if the linked library was configured
// with a different transport or entity profile than the frozen interface
// (documentation/micro-ros/interface-v1.md). The runtime cases prove that the
// generated Smoothie type supports resolve from libmicroros.a at link time.
// This firmware creates no ROS task, socket or session.

#include <string.h>

#include <rmw_microxrcedds_c/config.h>
#include <uxr/client/config.h>
#include <rosidl_typesupport_microxrcedds_c/identifier.h>
#include <smoothie_interfaces/msg/tool_state_array.h>
#include <smoothie_interfaces/msg/motor_state_array.h>
#include <smoothie_interfaces/srv/list_resources.h>
#include <smoothie_interfaces/srv/send_gcode.h>

#include "../Unity/src/unity.h"
#include "TestRegistry.h"

static_assert(UXR_CONFIG_CUSTOM_TRANSPORT_MTU == 1024, "transport MTU differs from the interface budget");
static_assert(RMW_UXRCE_STREAM_HISTORY_INPUT == 2, "reliable request budget assumes 2 input slots");
static_assert(RMW_UXRCE_STREAM_HISTORY_OUTPUT == 16, "reliable reply budget assumes 16 output slots");
static_assert(RMW_UXRCE_MAX_SERVICES >= 26, "the interface declares 26 services");
static_assert(RMW_UXRCE_MAX_PUBLISHERS >= 13, "the interface declares 13 publishers");
#ifdef UCLIENT_PROFILE_MULTITHREAD
#error "the ROS task owns the client; the multithread profile must stay off"
#endif

static void expect_microxrcedds(const char *identifier)
{
    TEST_ASSERT_NOT_NULL(identifier);
    TEST_ASSERT_EQUAL_STRING(ROSIDL_TYPESUPPORT_MICROXRCEDDS_C__IDENTIFIER_VALUE, identifier);
}

REGISTER_TEST(MicroRosContracts, message_type_supports_link)
{
    const rosidl_message_type_support_t *tools =
        ROSIDL_GET_MSG_TYPE_SUPPORT(smoothie_interfaces, msg, ToolStateArray);
    const rosidl_message_type_support_t *motors =
        ROSIDL_GET_MSG_TYPE_SUPPORT(smoothie_interfaces, msg, MotorStateArray);
    TEST_ASSERT_NOT_NULL(tools);
    TEST_ASSERT_NOT_NULL(motors);
    TEST_ASSERT_NOT_NULL(tools->func);
    TEST_ASSERT_NOT_NULL(motors->func);
}

REGISTER_TEST(MicroRosContracts, service_type_supports_link)
{
    const rosidl_service_type_support_t *list =
        ROSIDL_GET_SRV_TYPE_SUPPORT(smoothie_interfaces, srv, ListResources);
    const rosidl_service_type_support_t *gcode =
        ROSIDL_GET_SRV_TYPE_SUPPORT(smoothie_interfaces, srv, SendGcode);
    TEST_ASSERT_NOT_NULL(list);
    TEST_ASSERT_NOT_NULL(gcode);
    TEST_ASSERT_NOT_NULL(list->func);
    TEST_ASSERT_NOT_NULL(gcode->func);
}

REGISTER_TEST(MicroRosContracts, microxrcedds_type_support_selectable)
{
    const rosidl_message_type_support_t *tools =
        ROSIDL_GET_MSG_TYPE_SUPPORT(smoothie_interfaces, msg, ToolStateArray);
    const rosidl_message_type_support_t *selected =
        tools->func(tools, ROSIDL_TYPESUPPORT_MICROXRCEDDS_C__IDENTIFIER_VALUE);
    TEST_ASSERT_NOT_NULL(selected);
    expect_microxrcedds(selected->typesupport_identifier);
}
