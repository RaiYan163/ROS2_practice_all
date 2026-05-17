#!/usr/bin/env python3
#
# Launch Gazebo with OpenMANIPULATOR-X and a cube object
# Package: open_manipulator_raiyan
#
# Usage: ros2 launch open_manipulator_raiyan gazebo_with_cube.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_dir = get_package_share_directory('open_manipulator_bringup')

    # Launch Gazebo + robot (cube is now in empty_world.sdf)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'open_manipulator_x_gazebo.launch.py')
        ),
    )

    return LaunchDescription([
        gazebo_launch,
    ])
