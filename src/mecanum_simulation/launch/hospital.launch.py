#!/usr/bin/env python3
"""Gazebo Classic AWS Hospital World + verified Mecanum robot (ROS 2 Humble).

Source AWS hospital assets are not included in this archive. The model paths
can come from the already-downloaded ~/Downloads/d_hospital_world or from a
vendored copy imported into mecanum_simulation/models.
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context, *args, **kwargs):
    pkg = Path(get_package_share_directory('mecanum_simulation'))
    external = Path(LaunchConfiguration('hospital_source').perform(context)).expanduser()
    bundled_world = pkg / 'worlds' / 'hospital.world'
    external_world = external / 'worlds' / 'hospital.world'
    requested_world = LaunchConfiguration('world').perform(context).strip()
    world = Path(requested_world).expanduser() if requested_world else (
        bundled_world if bundled_world.is_file() else external_world
    )
    if not world.is_file():
        raise FileNotFoundError(
            f'Cannot locate Hospital World: {world}. '
            'Run scripts/simulation/import_hospital_assets.py or set hospital_source:=PATH.'
        )

    bundled_models = pkg / 'models'
    # A source install + external copy both work; existence is checked to avoid
    # silent empty scenes caused by missing model:// resources.
    dirs = [bundled_models, external / 'models', external / 'fuel_models']
    dirs = [str(d) for d in dirs if d.is_dir()]
    if not dirs:
        raise RuntimeError('No hospital model directories available. Import/download AWS assets first.')
    existing = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path = os.pathsep.join([*dirs, *([existing] if existing else [])])

    base = pkg / 'launch' / 'world_base.launch.py'
    return [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base)),
            launch_arguments={
                'world': str(world),
                'rviz': LaunchConfiguration('rviz'),
                'spawn_robot': LaunchConfiguration('spawn_robot'),
                'use_relay': LaunchConfiguration('use_relay'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'yaw': LaunchConfiguration('yaw'),
                'spawn_delay': LaunchConfiguration('spawn_delay'),
                'spawn_timeout': LaunchConfiguration('spawn_timeout'),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hospital_source', default_value=str(Path.home() / 'Downloads/d_hospital_world')),
        DeclareLaunchArgument('world', default_value='', description='Optional absolute hospital .world path'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('spawn_robot', default_value='true'),
        DeclareLaunchArgument('use_relay', default_value='true'),
        # Verified working manual spawn pose provided by the user.
        # Change these values if furniture blocks the same coordinates.
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='2.0'),
        DeclareLaunchArgument('z', default_value='0.25'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('spawn_delay', default_value='5.0'),
        DeclareLaunchArgument('spawn_timeout', default_value='120.0'),
        OpaqueFunction(function=_setup),
    ])
