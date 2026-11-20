#!/usr/bin/env python3

"""Launch isolated Mecanum Gazebo Classic + RViz2 simulation."""

import os
import re
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # Safety: simulation must not share the real robot's ROS domain.
    if os.environ.get("ROS_DOMAIN_ID") != "31":
        raise RuntimeError(
            "Simulation requires ROS_DOMAIN_ID=31"
        )

    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError(
            "Simulation requires ROS_LOCALHOST_ONLY=1"
        )

    viz_share = Path(
        get_package_share_directory("mecanum_robot_viz")
    )

    sim_share = Path(
        get_package_share_directory("mecanum_simulation")
    )

    gazebo_urdf = viz_share / "urdf/robot_sim_gazebo.urdf"
    rviz_urdf = viz_share / "urdf/robot_sim_rviz.urdf"

    relay = sim_share / "scripts/mecanum_safe_cmd_relay.py"

    for path in (gazebo_urdf, rviz_urdf, relay):
        if not path.is_file():
            raise FileNotFoundError(str(path))

    # Gazebo spawn_entity.py does not accept the XML encoding
    # declaration when parsing the document as Unicode.
    gazebo_xml = gazebo_urdf.read_text(encoding="utf-8")

    gazebo_xml = re.sub(
        r"^\ufeff?\s*<\?xml[^>]*\?>\s*",
        "",
        gazebo_xml,
        count=1,
    )

    temp_urdf = Path(tempfile.gettempdir()) / (
        f"mecanum_gazebo_spawn_{os.getpid()}.urdf"
    )

    temp_urdf.write_text(gazebo_xml, encoding="utf-8")

    gazebo_launch = Path(
        get_package_share_directory("gazebo_ros")
    ) / "launch/gazebo.launch.py"

    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([

        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
        ),

        # 1. Gazebo Classic
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(gazebo_launch)
            ),
        ),

        # 2. Publish simulated robot description and TF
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

        # 3. Spawn simulated robot
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            name="spawn_mecanum_robot",
            output="screen",
            arguments=[
                "-entity", "mecanum_robot",
                "-file", str(temp_urdf),
                "-x", "0",
                "-y", "0",
                "-z", "0.25",
            ],
        ),

        # 4. Safe velocity relay
        ExecuteProcess(
            cmd=[
                sys.executable,
                str(relay),
            ],
            output="screen",
        ),

        # 5. RViz2
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            condition=IfCondition(use_rviz),
            parameters=[{
                "use_sim_time": True,
            }],
        ),

    ])
