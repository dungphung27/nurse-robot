"""Open manual control on an already running Nurse simulation."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '34' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Simulation only: export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1')
    return LaunchDescription([
        Node(package='nurse_robot_description', executable='nurse_control_gui_v2.py', output='screen')
    ])
