import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('navbot_ros2')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'navbot.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    esp32_ip_arg = DeclareLaunchArgument('esp32_ip', default_value='172.25.240.1')

    return LaunchDescription([
        esp32_ip_arg,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
        ),
        Node(
            package='navbot_ros2',
            executable='esp32_bridge',
            parameters=[{'esp32_ip': LaunchConfiguration('esp32_ip')}],
            output='screen',
        ),
        Node(
            package='navbot_ros2',
            executable='odom_pid',
            output='screen',
        ),
    ])
