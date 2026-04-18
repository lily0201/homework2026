from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='auto_aim_hw2026',
            executable='auto_aim_node',
            name='auto_aim_node',
            parameters=[{
                'color_override': 'auto',
                'fire_mode': 'aligned',
            }],
            output='screen',
        ),
        Node(
            package='serial_driver',
            executable='serial_node',
            name='serial_node',
            parameters=[{
                'serial_port': '/dev/pts/0',
                'baud_rate': 115200,
            }],
            output='screen',
        ),
    ])
