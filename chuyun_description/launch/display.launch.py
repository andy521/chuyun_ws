from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


MODELS = {
    'LEAP_ROS': ('urdf/leap_ros/leap_ros.urdf', 'rviz/display.rviz'),
    'LEAP_ROS_MAX': ('urdf/leap_ros_max/leap_ros_max.urdf', 'rviz/display.rviz'),
    'LEAP_ROS_PRO': ('urdf/leap_ros_pro/leap_ros_pro.urdf', 'rviz/leap_ros_pro.rviz'),
}


def display_nodes(context):
    share = Path(get_package_share_directory('chuyun_description'))
    model = LaunchConfiguration('model').perform(context)
    joint_topic = LaunchConfiguration('joint_topic').perform(context)
    live_arm = model == 'LEAP_ROS_PRO' and LaunchConfiguration('joint_source').perform(context) == 'feedback'
    urdf, rviz_config = MODELS[model]
    xml = (share / urdf).read_text(encoding='utf-8')
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  remappings=[('joint_states', joint_topic)] if live_arm else [],
                  parameters=[{'robot_description': ParameterValue(xml, value_type=str)}], output='screen')]
    if live_arm:
        nodes.append(Node(package='chuyun_description', executable='pro_servo_joint_states',
                          remappings=[('/leap_ros_pro/display_joint_states', joint_topic)], output='screen'))
    elif model != 'LEAP_ROS_MAX' or LaunchConfiguration('use_gui').perform(context).lower() == 'true':
        gui = LaunchConfiguration('use_gui')
        try:
            get_package_share_directory('joint_state_publisher_gui')
            nodes.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
                              condition=IfCondition(gui), output='screen'))
            headless = UnlessCondition(gui)
        except PackageNotFoundError:
            headless = None
        nodes.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                          condition=headless, output='screen'))
    try:
        get_package_share_directory('rviz2')
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / rviz_config)],
                          condition=IfCondition(LaunchConfiguration('rviz')), output='screen'))
    except PackageNotFoundError:
        pass
    return nodes


def default_model():
    config = Path('/etc/default/chuyun-robot-model')
    if config.is_file():
        for line in config.read_text().splitlines():
            key, _, value = line.partition('=')
            if key == 'CHUYUN_ROBOT_MODEL' and value in MODELS:
                return value
    return 'LEAP_ROS'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=default_model(), choices=list(MODELS)),
        DeclareLaunchArgument('joint_topic', default_value='/leap_ros_pro/display_joint_states'),
        DeclareLaunchArgument('joint_source', default_value='feedback', choices=['feedback', 'manual'],
                              description='PRO joint positions from the board or the manual preview'),
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=display_nodes),
    ])
