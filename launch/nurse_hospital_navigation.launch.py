#!/usr/bin/env python3
"""One-command Nurse Robot V3 hospital simulation and navigation (ROS 2 Humble).

Uses the previously tested workspace files. AMCL initial pose is set in RViz,
then Nav2 starts after localization and D435 data are available.
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Inline process: no additional gate script or package build is required.
GATE_SCRIPT = r'''
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = Node("nurse_navigation_startup_gate")
buffer = Buffer(node=node)
listener = TransformListener(buffer, node)
last_cloud = None
last_received = 0.0

def on_cloud(msg):
    global last_cloud, last_received
    if msg.width and msg.height and msg.header.frame_id and msg.data:
        last_cloud = msg.header
        last_received = time.monotonic()

sub = node.create_subscription(
    PointCloud2, "/d435/points_nav", on_cloud, qos_profile_sensor_data
)

print("[gate] Waiting for initial pose in RViz and D435 cloud.", flush=True)
next_log = 0.0
success = False
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        localization_ready = buffer.can_transform(
            "map", "base_footprint", Time()
        )
        cloud_fresh = (
            last_cloud is not None and now - last_received < 3.0
        )
        cloud_tf_ready = cloud_fresh and buffer.can_transform(
            "odom", last_cloud.frame_id, Time.from_msg(last_cloud.stamp)
        )
        if localization_ready and cloud_tf_ready:
            print("[gate] Localization and D435 cloud ready.", flush=True)
            success = True
            break
        if now >= next_log:
            print(
                "[gate] map TF: {}; D435 cloud+TF: {}. "
                "Set 2D Pose Estimate in RViz if not set yet."
                .format(localization_ready, cloud_tf_ready),
                flush=True
            )
            next_log = now + 8.0
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
raise SystemExit(0 if success else 1)
'''


def _include(path, arguments):
    # Scoped groups keep nested launch arguments from leaking to other includes.
    return GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(path)),
                launch_arguments=arguments.items(),
            )
        ],
    )


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    ws = Path(value("workspace")).expanduser().resolve()
    hospital = Path(get_package_share_directory("mecanum_simulation"))
    description = Path(get_package_share_directory("nurse_robot_description"))
    nav2 = Path(get_package_share_directory("nav2_bringup"))

    world = hospital / "worlds/hospital.world"
    map_yaml = ws / "maps/rtabmap/hospital_final.yaml"
    params = ws / "config/nav2_hospital_voxel.yaml"
    cloud_script = ws / "tools/d435_nav_cloud.py"
    rviz_config = nav2 / "rviz/nav2_default_view.rviz"

    sim_launch = description / "launch/simulation.launch.py"
    localization_launch = nav2 / "launch/localization_launch.py"
    navigation_launch = nav2 / "launch/navigation_launch.py"

    required = [
        world, map_yaml, map_yaml.with_name("hospital_final.pgm"),
        params, cloud_script, rviz_config, sim_launch,
        localization_launch, navigation_launch,
    ]
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise RuntimeError("Missing required files:\n" + "\n".join(missing))

    model_paths = [
        str(hospital / "models/hospital"),
        str(hospital / "models"),
    ]
    previous = os.environ.get("GAZEBO_MODEL_PATH", "")
    if previous:
        model_paths.append(previous)

    gazebo = _include(sim_launch, {
        "world": str(world),
        "x": value("x"),
        "y": value("y"),
        "z": value("z"),
        "yaw": value("yaw"),
        "mapping_pose": "true",
        "scan_filter": "true",
        "control_gui": value("control_gui"),
    })

    nav2_common = {
        "use_sim_time": "True",
        "params_file": str(params),
        "autostart": "True",
        "use_composition": "False",
    }
    localization = _include(localization_launch, {
        **nav2_common,
        "map": str(map_yaml),
    })
    navigation = _include(navigation_launch, nav2_common)

    cloud = ExecuteProcess(
        cmd=[
            sys.executable, "-u", str(cloud_script),
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        name="d435_nav_cloud",
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(rviz_config)],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    gate = ExecuteProcess(
        cmd=[
            sys.executable, "-u", "-c", GATE_SCRIPT,
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        name="navigation_startup_gate",
        output="screen",
    )

    def after_gate(event, _context):
        if event.returncode == 0:
            return [
                LogInfo(msg="Localization and D435 ready. Starting Nav2."),
                navigation,
            ]
        return [
            LogInfo(msg="Navigation gate stopped; Nav2 was not started.")
        ]

    return [
        SetEnvironmentVariable("ROS_DOMAIN_ID", value("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", os.pathsep.join(model_paths)),
        LogInfo(msg="Starting Nurse Robot V3 hospital simulation and AMCL."),
        LogInfo(msg="Use 2D Pose Estimate in RViz; Nav2 will start automatically."),
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=after_gate)),
        gazebo,
        cloud,
        localization,
        rviz,
        gate,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "workspace", default_value=str(Path.home() / "Projects/mecanum_robot_ws")
        ),
        DeclareLaunchArgument("ros_domain_id", default_value="34"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="2.0"),
        DeclareLaunchArgument("z", default_value="0.151"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("control_gui", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
