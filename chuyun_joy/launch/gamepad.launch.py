from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/input/chuyun-gamepad'),
        Node(package='chuyun_joy', executable='gamepad_node', name='gamepad', output='screen',
             parameters=[{'device': LaunchConfiguration('device')}]),
    ])
