#!/usr/bin/env python3
"""Hospital World + mecanum robot, entirely sourced from mecanum_simulation.

Gazebo Classic 11 / ROS 2 Humble. All hospital models must be copied into
mecanum_simulation/models/hospital; no external Downloads fallback.
"""
import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context, *args, **kwargs):
    pkg = Path(get_package_share_directory('mecanum_simulation'))
    world_name = LaunchConfiguration('world').perform(context).strip()
    if Path(world_name).name != world_name or not world_name.endswith('.world'):
        raise RuntimeError('world must be a .world filename within mecanum_simulation/worlds/')
    world = pkg / 'worlds' / world_name
    model_root = pkg / 'models' / 'hospital'
    manifest = model_root / 'ASSET_MANIFEST.json'

    if not world.is_file():
        raise FileNotFoundError(f'Bundled world not found: {world}')
    if not manifest.is_file():
        raise FileNotFoundError(
            f'Hospital models not bundled: {manifest}. Run the repository import_hospital_assets.py '
            'once with --source pointing to the downloaded AWS checkout, then rebuild.'
        )
    names = json.loads(manifest.read_text(encoding='utf-8')).get('models', [])
    missing = [n for n in names if not (model_root / n / 'model.sdf').is_file()]
    linked = [n for n in names if (model_root / n).is_symlink()]
    if missing or linked:
        raise RuntimeError(f'Incomplete hospital models in package; missing={missing}, symlinks={linked}')

    existing = os.environ.get('GAZEBO_MODEL_PATH', '')
    # Only in-project model directories are needed for hospital assets.
    # Existing Gazebo/system search paths are preserved for standard models.
    paths = [str(model_root), str(pkg / 'models')]
    if existing:
        paths.append(existing)
    base = pkg / 'launch/world_base.launch.py'
    return [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join(paths)),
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
        DeclareLaunchArgument('world', default_value='hospital.world',
                              description='Name of a bundled .world in mecanum_simulation/worlds'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('spawn_robot', default_value='true'),
        DeclareLaunchArgument('use_relay', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='2.0'),
        DeclareLaunchArgument('z', default_value='0.25'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('spawn_delay', default_value='5.0'),
        DeclareLaunchArgument('spawn_timeout', default_value='120.0'),
        OpaqueFunction(function=setup),
    ])
