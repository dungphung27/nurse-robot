#!/usr/bin/env python3
"""Launch Mecanum robot in my_map_corridor.world."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    pkg = Path(
        get_package_share_directory("mecanum_simulation")
    )

    world = pkg / "worlds/my_map_corridor.world"
    base_launch = pkg / "launch/world_base.launch.py"

    return LaunchDescription([

        DeclareLaunchArgument(
            "rviz",
            default_value="true",
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(base_launch)
            ),
            launch_arguments={
                "world": str(world),
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
