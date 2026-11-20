#!/usr/bin/env python3
"""Reusable Mecanum simulation launcher for Gazebo Classic."""

import os
import re
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def setup_simulation(context, *args, **kwargs):

    # Không cho mô phỏng chạy trong ROS domain của robot thật.
    if (
        os.environ.get("ROS_DOMAIN_ID") != "31"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
    ):
        raise RuntimeError(
            "Simulation requires ROS_DOMAIN_ID=31 "
            "and ROS_LOCALHOST_ONLY=1"
        )

    world = Path(LaunchConfiguration("world").perform(context)).expanduser()
    # Gazebo Classic can take longer to load detailed hospital meshes.
    delay = float(LaunchConfiguration("spawn_delay").perform(context))
    if delay < 0:
        raise ValueError("spawn_delay must be >= 0")

    viz_share = Path(
        get_package_share_directory("mecanum_robot_viz")
    )

    sim_share = Path(
        get_package_share_directory("mecanum_simulation")
    )

    gazebo_share = Path(
        get_package_share_directory("gazebo_ros")
    )

    # Gazebo sử dụng URDF vật lý đã kiểm chứng.
    gazebo_urdf = (
        viz_share
        / "urdf/mecanum_robot_gazebo_scan_measured_imu_data.urdf"
    )

    # RViz sử dụng cùng hình học mô phỏng, với joint bánh quay.
    rviz_urdf = (
        viz_share
        / "urdf/mecanum_robot_rviz_sim.urdf"
    )

    relay = (
        sim_share
        / "scripts/mecanum_safe_cmd_relay.py"
    )

    for path in (world, gazebo_urdf, rviz_urdf, relay):
        if not path.is_file():
            raise FileNotFoundError(
                f"Missing simulation resource: {path}"
            )

    # Loại bỏ XML encoding declaration trên bản spawn tạm,
    # không sửa URDF gốc.
    xml = gazebo_urdf.read_text(encoding="utf-8")

    xml = re.sub(
        r"^\ufeff?\s*<\?xml[^>]*\?>\s*",
        "",
        xml,
        count=1,
    )

    with tempfile.NamedTemporaryFile(
        mode="w",
        suffix=".urdf",
        prefix="mecanum_spawn_",
        encoding="utf-8",
        delete=False,
    ) as temporary:
        temporary.write(xml)
        spawn_file = temporary.name

    # Spawn is delayed without blocking ROS launch or other components.
    spawn_node = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_mecanum",
        output="screen",
        condition=IfCondition(LaunchConfiguration("spawn_robot")),
        arguments=[
            "-entity", "mecanum_robot",
            "-file", spawn_file,
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", LaunchConfiguration("z"),
            "-Y", LaunchConfiguration("yaw"),
            "-timeout", LaunchConfiguration("spawn_timeout"),
        ],
    )
    spawn_action = TimerAction(period=delay, actions=[spawn_node]) if delay > 0 else spawn_node

    return [

        # 1. Gazebo Classic + World
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(gazebo_share / "launch/gazebo.launch.py")
            ),
            launch_arguments={
                "world": str(world),
            }.items(),
        ),

        # 2. Robot State Publisher
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": rviz_urdf.read_text(
                    encoding="utf-8"
                ),
                "use_sim_time": True,
                "publish_frequency": 40.0,
            }],
        ),

        # 3. Spawn robot from the same Gazebo URDF as your manual command.
        spawn_action,

        # 4. Safe Command Relay
        ExecuteProcess(
            cmd=[
                sys.executable,
                str(relay),
            ],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_relay")),
        ),

        # 5. RViz2
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            condition=IfCondition(
                LaunchConfiguration("rviz")
            ),
            parameters=[{
                "use_sim_time": True,
            }],
        ),
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "world",
            description="Absolute path to Gazebo World",
        ),

        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("spawn_robot", default_value="true"),
        DeclareLaunchArgument("use_relay", default_value="true"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.25"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("spawn_delay", default_value="0.0"),
        DeclareLaunchArgument("spawn_timeout", default_value="120.0"),

        OpaqueFunction(
            function=setup_simulation
        ),
    ])
