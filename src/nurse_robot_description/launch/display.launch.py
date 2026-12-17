from pathlib import Path

import xacro

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    share = Path(
        get_package_share_directory(
            "nurse_robot_description"
        )
    )

    model = share / "urdf/nurse_robot.urdf.xacro"

    robot_description = xacro.process_file(
        str(model)
    ).toxml()

    return LaunchDescription([

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": robot_description,
                "publish_frequency": 30.0,
                "use_sim_time": False
            }],
            output="screen"
        ),

        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            output="screen"
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            output="screen"
        )

    ])
