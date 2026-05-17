from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    autostart_client_arg = DeclareLaunchArgument(
        "autostart_client",
        default_value="true",
        description="If true, start the action_client to send the action goal automatically.",
    )
    autostart_client = LaunchConfiguration("autostart_client")

    turtlesim = Node(
        package="turtlesim",
        executable="turtlesim_node",
        name="turtlesim_node",
        output="screen",
    )

    joy = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
    )

    action_server = Node(
        package="turtle_joystick_action",
        executable="action_server",
        name="action_server",
        output="screen",
    )

    joystick_controller = Node(
        package="turtle_joystick_action",
        executable="joystick_controller",
        name="joystick_controller",
        output="screen",
    )

    action_client = Node(
        package="turtle_joystick_action",
        executable="action_client",
        name="action_client",
        output="screen",
        condition=IfCondition(autostart_client),
    )

    mad_turtle_control = Node(
        package="turtle_joystick_action",
        executable="mad_turtle_control",
        name="mad_turtle_control",
        output="screen",
    )

    return LaunchDescription([
        autostart_client_arg,
        turtlesim,
        joy,
        action_server,
        joystick_controller,
        action_client,
        mad_turtle_control,
    ])
