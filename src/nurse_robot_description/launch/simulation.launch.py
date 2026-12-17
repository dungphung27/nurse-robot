"""Nurse Robot V3 flat-floor simulation (ROS 2 Humble/Gazebo Classic)."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, EmitEvent, LogInfo,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'nurse_robot_description'


def setup(context):
    if os.environ.get('ROS_DOMAIN_ID') != '34' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Simulation only: export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1')
    share = Path(get_package_share_directory(PKG))
    gzshare = Path(get_package_share_directory('gazebo_ros'))
    paths = [str(Path(get_package_prefix(p)) / 'lib')
             for p in (PKG, 'mecanum_visual_animator')]
    if os.environ.get('GAZEBO_PLUGIN_PATH'):
        paths.append(os.environ['GAZEBO_PLUGIN_PATH'])
    plugin_path = os.pathsep.join(paths)
    # gazebo_ros Classic's gzserver launch reads os.environ when included.
    env = SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin_path)
    root = ET.parse(share / 'urdf/nurse_robot_full_control.urdf').getroot()
    for mesh in root.iter('mesh'):
        uri = mesh.get('filename', '')
        if not uri.startswith('package://'):
            raise RuntimeError('Unexpected non-package mesh: ' + uri)
        package, relative = uri[len('package://'):].split('/', 1)
        file = Path(get_package_share_directory(package)) / relative
        if not file.is_file():
            raise FileNotFoundError(file)
        mesh.set('filename', file.as_uri())
    for plugin in root.iter('plugin'):
        if plugin.get('filename') == 'libgazebo_ros2_control.so':
            config = share / 'config/full_controllers.yaml'
            if not config.is_file():
                raise FileNotFoundError(config)
            plugin.find('parameters').text = str(config)
    # Simulation-only initial pose; do not modify the kinematic joint origins.
    mapping_pose = {'joint1': 0.0, 'joint2': -0.18534794999569476,
                    'joint3': -1.3854483767992018, 'joint4': 0.0}
    if LaunchConfiguration('mapping_pose').perform(context).lower() == 'true':
        for name, value in mapping_pose.items():
            joint = root.find(f"./joint[@name='{name}']")
            if joint is None:
                raise RuntimeError(f'Mapping pose: missing URDF joint {name}')
            limit = joint.find('limit')
            if limit is None or not float(limit.get('lower')) <= value <= float(limit.get('upper')):
                raise RuntimeError(f'Mapping pose: joint limit invalid for {name}')
            states = root.findall(f"./ros2_control/joint[@name='{name}']/state_interface[@name='position']")
            if len(states) != 1:
                raise RuntimeError(f'Mapping pose: expected one position state interface for {name}')
            state = states[0]
            param = state.find("param[@name='initial_value']")
            if param is None:
                param = ET.SubElement(state, 'param', name='initial_value')
            param.text = str(value)
    xml = ET.tostring(root, encoding='unicode')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               name='robot_state_publisher', output='screen',
               parameters=[{'robot_description': ParameterValue(xml, value_type=str),
                            'use_sim_time': True}])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gzshare / 'launch/gazebo.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'),
                          'gui': LaunchConfiguration('gui'),
                          'pause': 'false', 'server_required': 'true'}.items())
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', 'nurse_robot_v3', '-topic', '/robot_description',
                            '-timeout', '90', '-x', LaunchConfiguration('x'),
                            '-y', LaunchConfiguration('y'), '-z', LaunchConfiguration('z'),
                            '-Y', LaunchConfiguration('yaw')])
    names = ['joint_state_broadcaster', 'body_controller', 'arm_controller', 'gripper_controller']
    spawners = [Node(package='controller_manager', executable='spawner', output='screen',
                     arguments=[name, '-c', '/controller_manager',
                                '--controller-manager-timeout', '90']) for name in names]
    relay = Node(package=PKG, executable='mecanum_sim_unlimited_relay_v2.py', output='screen')
    gui = Node(package=PKG, executable='nurse_control_gui_v2.py', output='screen',
               condition=IfCondition(LaunchConfiguration('control_gui')))

    # Keep /scan raw. The filter is enabled automatically once calibrated.
    filter_mode = LaunchConfiguration('scan_filter').perform(context).lower()
    if filter_mode not in ('auto', 'true', 'false'):
        raise RuntimeError('scan_filter must be auto, true or false')
    config_override = LaunchConfiguration('scan_filter_config').perform(context)
    filter_config = Path(config_override) if config_override else share / 'config/scan_self_filter.yaml'
    filter_actions = []
    if filter_mode == 'true' or (filter_mode == 'auto' and filter_config.is_file()):
        if not filter_config.is_file():
            raise FileNotFoundError(filter_config)
        filter_actions.append(Node(package='laser_filters', executable='scan_to_scan_filter_chain',
                                   name='scan_to_scan_filter_chain', output='screen',
                                   parameters=[str(filter_config), {'use_sim_time': True}],
                                   remappings=[('scan', '/scan'), ('scan_filtered', '/scan_filtered')]))
    elif filter_mode == 'auto':
        filter_actions.append(LogInfo(msg='Scan mask not calibrated: /scan only'))

    def after(label, next_actions):
        def callback(event, ctx):
            if ctx.is_shutdown:
                return []
            if event.returncode != 0:
                reason = f'{label} failed (exit={event.returncode}); stopping simulation'
                return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
            return next_actions
        return callback

    chain = [spawn] + spawners
    handlers = []
    for i, process in enumerate(chain):
        label = 'spawn_entity' if i == 0 else names[i-1]
        follow = [chain[i+1]] if i+1 < len(chain) else [LogInfo(msg='Nurse Robot: all four controllers activated'), relay, gui]
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=process,
                                                          on_exit=after(label, follow))))
    return [env] + handlers + [gazebo, rsp, spawn] + filter_actions


def generate_launch_description():
    default_world = str(Path(get_package_share_directory('gazebo_ros')) / 'worlds/empty.world')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo client'),
        DeclareLaunchArgument('control_gui', default_value='true', description='Manual control panel'),
        DeclareLaunchArgument('x', default_value='0'),
        DeclareLaunchArgument('y', default_value='0'),
        DeclareLaunchArgument('z', default_value='0.151'),
        DeclareLaunchArgument('yaw', default_value='0'),
        DeclareLaunchArgument('mapping_pose', default_value='true'),
        DeclareLaunchArgument('scan_filter', default_value='auto'),
        DeclareLaunchArgument('scan_filter_config', default_value=''),
        OpaqueFunction(function=setup),
    ])
