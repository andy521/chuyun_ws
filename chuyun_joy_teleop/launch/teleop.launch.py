from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='chuyun_joy_teleop', executable='joy_teleop_node',
             name='joy_teleop', output='screen')
    ])
