import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_arg = DeclareLaunchArgument(
        'serial',
        default_value='/dev/ttyUSB0',
        description='Serial port path for the turret driver',
    )

    serial_port = LaunchConfiguration('serial')

    params_file = os.path.join(
        get_package_share_directory('auto_aim_hw2026'), 'config', 'params.yaml')

    serial_node = Node(
        package='serial_driver',
        executable='serial_node',
        name='serial_node',
        parameters=[{
            'serial_port': serial_port,
            'baud_rate': 115200,
        }],
        output='screen',
    )

    auto_aim_node = Node(
        package='auto_aim_hw2026',
        executable='auto_aim_node',
        name='auto_aim_node',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        serial_arg,
        serial_node,
        auto_aim_node,
    ])
