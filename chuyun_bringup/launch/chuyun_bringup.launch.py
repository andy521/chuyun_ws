import os

from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    bringup_share = FindPackageShare(
        package='chuyun_bringup'
    ).find('chuyun_bringup')

    # systemd manages the model independently so a switch leaves EKF and joystick running.
    model_nodes = []
    if os.environ.get('CHUYUN_EXTERNAL_MODEL') != '1':
        description_share = FindPackageShare('chuyun_description').find('chuyun_description')
        model_nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(description_share, 'launch', 'display.launch.py')),
            launch_arguments={'use_gui':'false', 'rviz':'false', 'joint_topic':'/joint_states'}.items()))

    # 4. 为 MCU 传感器数据补齐协方差，再输入 EKF
    ekf_input_adapter_node = Node(
        package='chuyun_bringup',
        executable='ekf_input_adapter',
        name='ekf_input_adapter',
        output='screen'
    )

    # 5. 融合轮式里程计与 IMU，独占发布 odom -> base_footprint TF
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[os.path.join(bringup_share, 'config', 'ekf.yaml')],
        remappings=[('odometry/filtered', '/odometry/filtered')],
        output='screen'
    )

    # micro-ROS 代理和时间同步由 systemd 先行保证，再稍延时启动融合节点。
    delayed_nodes = TimerAction(
        period=2.0,
        actions=[
            *model_nodes,
            ekf_input_adapter_node,
            ekf_filter_node,
        ]
    )

    # 手柄驱动与遥控节点并入底盘启动；接收器缺失时驱动会等待重连。
    gamepad_node = Node(
        package='chuyun_joy', executable='gamepad_node',
        name='gamepad', output='screen', respawn=True, respawn_delay=3.0
    )
    joy_teleop_node = Node(
        package='chuyun_joy_teleop', executable='joy_teleop_node',
        name='joy_teleop', output='screen', respawn=True, respawn_delay=3.0
    )

    return LaunchDescription([
        delayed_nodes,
        gamepad_node,
        joy_teleop_node,
    ])
