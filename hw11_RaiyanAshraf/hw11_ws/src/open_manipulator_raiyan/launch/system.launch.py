#!/usr/bin/env python3
#
# Combined launch file for OpenMANIPULATOR-X: Gazebo + MoveIt + Teleop
# Package: open_manipulator_raiyan
#
# Usage: ros2 launch open_manipulator_raiyan system.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Get package directories
    bringup_dir = get_package_share_directory('open_manipulator_bringup')
    moveit_dir = get_package_share_directory('open_manipulator_moveit_config')

    # Declare launch arguments
    declared_arguments = [
        DeclareLaunchArgument(
            'start_rviz',
            default_value='true',
            description='Whether to start RViz with MoveIt',
        ),
    ]

    start_rviz = LaunchConfiguration('start_rviz')

    # 1. Include Gazebo launch file
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'open_manipulator_x_gazebo.launch.py')
        ),
    )

    # 2. Include MoveIt launch file with delay (wait for Gazebo to start)
    moveit_launch = TimerAction(
        period=5.0,  # 5 second delay for Gazebo to initialize
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_dir, 'launch', 'open_manipulator_x_moveit.launch.py')
                ),
                launch_arguments={
                    'use_sim': 'true',
                    'start_rviz': start_rviz,
                }.items(),
            ),
        ],
    )

    # 3. Start teleop in a new terminal with delay (wait for everything to be ready)
    teleop_cmd = TimerAction(
        period=15.0,  # 15 second delay for Gazebo + MoveIt to initialize
        actions=[
            ExecuteProcess(
                cmd=[
                    'gnome-terminal', '--', 'bash', '-c',
                    'cd ~/Desktop/h11_ws && source install/setup.bash && '
                    'echo "=== OpenMANIPULATOR-X Teleop ===" && '
                    'echo "Controls: 1/q=J1, 2/w=J2, 3/e=J3, 4/r=J4, o/p=gripper, ESC=quit" && '
                    'echo "" && '
                    'ros2 run open_manipulator_teleop open_manipulator_x_teleop; '
                    'exec bash'
                ],
                output='screen',
            ),
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [
            gazebo_launch,
            moveit_launch,
            teleop_cmd,
        ]
    )
