"""Leap V1 stereo receiver: intentionally separate from Hospital/Gazebo launch."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('calibration', default_value='',
                              description='Absolute path to measured calibration YAML. Empty => raw images only.'),
        DeclareLaunchArgument('port', default_value='18933'),
        DeclareLaunchArgument('num_disparities', default_value='96'),
        DeclareLaunchArgument('cloud_stride', default_value='4'),
        Node(package='leap_stereo_camera', executable='leap_ros_receiver.py',
             name='leap_stereo_receiver', output='screen',
             parameters=[{
                 'use_sim_time': False,  # Real USB wall-clock timestamps, NOT Gazebo /clock
                 'calibration': LaunchConfiguration('calibration'),
                 'port': LaunchConfiguration('port'),
                 'num_disparities': LaunchConfiguration('num_disparities'),
                 'cloud_stride': LaunchConfiguration('cloud_stride'),
             }]),
    ])
