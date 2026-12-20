#pragma once
#include <cstdint>

namespace RosDomain {
// ROS 2 Jazzy About-Domain-ID: DDS UDP port arithmetic limits IDs to 0..232.
// https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Domain-ID.rst
// The Agent host may impose stricter port/participant constraints. This limit
// does not establish that every admitted domain is available on a given host.
constexpr uint32_t maximum_id = 232;
}
