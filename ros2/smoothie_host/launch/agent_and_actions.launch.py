"""Agent (UDP, chosen port) plus the action facade for one board.

Read-only unless control_enabled:=true. The Agent binary is the pinned
build (documentation/micro-ros/host.md); pass its path as agent:=...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    agent = LaunchConfiguration("agent")
    port = LaunchConfiguration("port")
    return LaunchDescription([
        DeclareLaunchArgument("agent", default_value="MicroXRCEAgent"),
        DeclareLaunchArgument("port", default_value="8888"),
        DeclareLaunchArgument("board_namespace", default_value=""),
        DeclareLaunchArgument("control_enabled", default_value="false"),
        # One board per ROS domain: the firmware's endpoints have no namespace.
        ExecuteProcess(cmd=[agent, "udp4", "--port", port], output="screen"),
        Node(package="smoothie_host", executable="smoothie_actions", output="screen",
             condition=IfCondition(LaunchConfiguration("control_enabled")),
             parameters=[{"board_namespace": LaunchConfiguration("board_namespace"),
                          "control_enabled": True}]),
    ])
