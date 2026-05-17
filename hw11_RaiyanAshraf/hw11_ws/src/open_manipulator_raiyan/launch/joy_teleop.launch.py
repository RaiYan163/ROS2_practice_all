#!/usr/bin/env python3
#
# Start joy_node + joystick teleop for OpenMANIPULATOR-X
# Package: open_manipulator_raiyan
#
# Usage (with Gazebo / sim already running):
#   ros2 launch open_manipulator_raiyan joy_teleop.launch.py use_sim:=true
#
# Optional rates (omit to use joy_teleop node defaults):
#   ros2 launch open_manipulator_raiyan joy_teleop.launch.py use_sim:=true \\
#     gripper_hold_rate:=0.35 joint_step:=0.06
#
# Usage (hardware or no sim clock):
#   ros2 launch open_manipulator_raiyan joy_teleop.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *_args, **_kwargs):
    use_sim_str = context.perform_substitution(LaunchConfiguration('use_sim'))
    use_sim = use_sim_str.lower() in ('true', '1', 'yes')

    teleop_params = {'use_sim_time': use_sim}

    gh = context.perform_substitution(
        LaunchConfiguration('gripper_hold_rate')
    ).strip()
    if gh:
        try:
            teleop_params['gripper_hold_rate'] = float(gh)
        except ValueError:
            pass

    js = context.perform_substitution(LaunchConfiguration('joint_step')).strip()
    if js:
        try:
            teleop_params['joint_step'] = float(js)
        except ValueError:
            pass

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim}],
    )

    teleop = Node(
        package='open_manipulator_raiyan',
        executable='joy_teleop',
        name='joy_teleop',
        output='screen',
        parameters=[teleop_params],
    )

    return [joy_node, teleop]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim',
                default_value='false',
                description=(
                    'Set true when /clock comes from Gazebo so joy and teleop '
                    'use simulation time.'
                ),
            ),
            DeclareLaunchArgument(
                'gripper_hold_rate',
                default_value='',
                description=(
                    'Optional. Sets joy_teleop gripper_hold_rate (fraction of full '
                    'gripper span per second while L1/R1 held). Empty = use node '
                    'default.'
                ),
            ),
            DeclareLaunchArgument(
                'joint_step',
                default_value='',
                description=(
                    'Optional. Sets joy_teleop joint_step (rad per /joy message at '
                    'full stick for the selected joint). Empty = use node default.'
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
