import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # Get URDF from robot_description package
    urdf_file = os.path.join(
        get_package_share_directory('robot_description'),
        'urdf',
        'robot.urdf'
    )

    # Get RViz config from robot_description package
    rviz_file = os.path.join(
        get_package_share_directory('robot_description'),
        'rviz',
        'my_robot.rviz'
    )

    return LaunchDescription([

        # 1. Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': open(urdf_file).read()}]
        ),

        # 2. Joint State Publisher (publishes /joint_states so wheel TFs are computed)
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{'robot_description': open(urdf_file).read()}]
        ),

        # 3. TF Broadcaster
        Node(
            package='mini_turtlebot',
            executable='mini_turtle_tf_broadcaster',
            name='mini_turtle_tf_broadcaster',
            output='screen'
        ),

        # 4. RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_file]
        ),

        # 5. Joy Node
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen'
        ),

        # 6. Joy Controller
        Node(
            package='mini_turtlebot',
            executable='mini_turtle_joy_controller',
            name='mini_turtle_joy_controller',
            output='screen'
        ),

    ])