import fcntl
import os
import re
import shlex
import shutil
import time
import uuid
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def fresh_database():
    work = Path.home() / "maps_3d" / "work"
    work.mkdir(parents=True, exist_ok=True)
    with (work / ".rotation.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        current = work / "current"
        previous = os.readlink(current) if current.is_symlink() else None
        session = f"{time.time_ns() // 1_000_000}-{uuid.uuid4().hex[:12]}"
        (work / session).mkdir(mode=0o700)
        pending = work / (".link-" + session)
        pending.symlink_to(session)
        pending.replace(current)
        # Retain the preceding run for recovery. Saved maps live outside work.
        for item in work.iterdir():
            if (item.name in (session, previous) or item.is_symlink() or
                    not re.fullmatch(r"[0-9]{13}-[a-f0-9]{12}", item.name) or not item.is_dir()):
                continue
            with (item / "map.db.lock").open("a") as used:
                try:
                    fcntl.flock(used, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                shutil.rmtree(item)
        return work / session / "map.db"


def start_mapping(context):
    specified = LaunchConfiguration("database").perform(context)
    database = Path(specified).expanduser().resolve() if specified else fresh_database()
    database.parent.mkdir(parents=True, exist_ok=True)
    config = str(Path(get_package_share_directory("chuyun_mapping_3d")) / "config" / "mapping.yaml")
    # Give the local odometry relay and this SLAM invocation their own ROS topic.
    odom_topic = 'chassis_odom_' + uuid.uuid4().hex[:12]
    cloud = Node(
        package="rtabmap_util", executable="point_cloud_xyz", name="depth_cloud",
        namespace="mapping_3d", output="screen", parameters=[config],
        remappings=[("depth/image", "/camera/depth/image_raw"),
                    ("depth/camera_info", "/camera/depth/camera_info"),
                    ("cloud", "depth_points")],
        on_exit=Shutdown(reason="Depth projection stopped"),
    )
    slam = Node(
        package="rtabmap_slam", executable="rtabmap", name="rtabmap",
        namespace="mapping_3d", output="screen",
        prefix=shlex.join(["flock", "--nonblock", "--no-fork", str(database) + ".lock"]),
        parameters=[config, {"database_path": str(database)}],
        remappings=[("scan_cloud", "depth_points"), ("odom", odom_topic)],
        sigterm_timeout="60", sigkill_timeout="15",
        on_exit=Shutdown(reason="RTAB-Map stopped"),
    )
    pose = Node(package="chuyun_mapping_3d", executable="map_robot_pose",
                namespace="mapping_3d", output="screen", remappings=[("chassis_odom", odom_topic)])
    return [cloud, pose, slam]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("database", default_value="",
                              description="Leave empty for a new map, or explicitly choose a database"),
        OpaqueFunction(function=start_mapping),
    ])
