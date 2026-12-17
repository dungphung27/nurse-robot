#!/usr/bin/env python3
"""Migrate the working Nurse V3 simulation into its ament_cmake package.
Run from the source package. Preserves previous files and the running model.
"""
import argparse
import ast
import datetime
import os
from pathlib import Path
import re
import shutil
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

SIM_LAUNCH = r'''"""Nurse Robot V3 flat-floor simulation (ROS 2 Humble/Gazebo Classic)."""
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
    return [env] + handlers + [gazebo, rsp, spawn]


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
        OpaqueFunction(function=setup),
    ])
'''

MANUAL_LAUNCH = r'''"""Open manual control on an already running Nurse simulation."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '34' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Simulation only: export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1')
    return LaunchDescription([
        Node(package='nurse_robot_description', executable='nurse_control_gui_v2.py', output='screen')
    ])
'''

START = '# BEGIN NURSE V3 STANDARD SIMULATION'
END = '# END NURSE V3 STANDARD SIMULATION'
CMAKE_BLOCK = '''
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(nurse_flat_base SHARED src/nurse_flat_base.cpp)
target_compile_features(nurse_flat_base PUBLIC cxx_std_17)
target_include_directories(nurse_flat_base PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(nurse_flat_base PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(nurse_flat_base ${GAZEBO_LIBRARIES})
ament_target_dependencies(nurse_flat_base gazebo_ros rclcpp geometry_msgs nav_msgs tf2_ros)
install(TARGETS nurse_flat_base LIBRARY DESTINATION lib)
install(PROGRAMS
  scripts/nurse_control_gui_v2.py
  scripts/mecanum_sim_unlimited_relay_v2.py
  DESTINATION lib/${PROJECT_NAME})
'''
BUILD_DEPS = ['gazebo_dev', 'gazebo_ros', 'rclcpp', 'geometry_msgs', 'nav_msgs', 'tf2_ros']
RUN_DEPS = ['gazebo_ros', 'gazebo_plugins', 'gazebo_ros2_control', 'controller_manager',
            'joint_state_broadcaster', 'joint_trajectory_controller', 'robot_state_publisher',
            'ament_index_python', 'launch', 'launch_ros', 'rclpy', 'geometry_msgs',
            'nav_msgs', 'sensor_msgs', 'trajectory_msgs', 'control_msgs', 'builtin_interfaces',
            'python3-tk', 'mecanum_robot_viz', 'mecanum_visual_animator']


def migrate(pkg, model):
    pkg = pkg.resolve()
    manifest = pkg / 'package.xml'
    cmake = pkg / 'CMakeLists.txt'
    if ET.parse(manifest).getroot().findtext('name') != 'nurse_robot_description':
        raise RuntimeError('Run inside source nurse_robot_description package')
    persisted = pkg / 'urdf/nurse_robot_full_control.urdf'
    if not model.is_file():
        if persisted.is_file():
            model = persisted
        else:
            raise FileNotFoundError(f'{model} missing. Recover the working full-control model first; do not regenerate over V2.')
    old_src = pkg / 'scripts/nurse_flat_base_plugin/nurse_flat_base.cpp'
    cpp = pkg / 'src/nurse_flat_base.cpp'
    # Prefer the exact V2 source used for the previously working standalone build.
    if not old_src.is_file():
        old_src = cpp
    cpp_text = old_src.read_text()
    if 'NurseFlatBase v2' not in cpp_text:
        raise RuntimeError(f'V2 heading lock not identified in {old_src}; refusing to install older plugin')
    gui = pkg / 'scripts/nurse_control_gui_v2.py'
    relay = pkg / 'scripts/mecanum_sim_unlimited_relay_v2.py'
    gui_text = gui.read_text().replace('self.clients', 'self.trajectory_clients').replace('self.node.clients', 'self.node.trajectory_clients')
    ast.parse(gui_text)
    ast.parse(relay.read_text())
    if not (pkg / 'config/full_controllers.yaml').is_file():
        raise FileNotFoundError('config/full_controllers.yaml')
    root = ET.parse(model).getroot()
    plugins = [p for p in root.iter('plugin') if p.get('filename')]
    filenames = [p.get('filename') for p in plugins]
    for required in ('libnurse_flat_base.so', 'libgazebo_ros2_control.so', 'libmecanum_visual_animator.so'):
        if filenames.count(required) != 1:
            raise RuntimeError(f'Expected exactly one {required} in working URDF')
    if 'libgazebo_ros_planar_move.so' in filenames:
        raise RuntimeError('Old planar plugin is still present')
    required_joints = {'upper_drawer_joint', 'lower_left_door_joint', 'lower_right_door_joint',
                       'arm_lift_joint', 'd435_tilt_joint', 'joint1', 'joint2', 'joint3', 'joint4',
                       'gripper_left_joint', 'gripper_right_joint'}
    actual_joints = {j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed'}
    rc_joints = {j.get('name') for j in root.findall('ros2_control/joint')}
    if not required_joints <= actual_joints or not required_joints <= rc_joints:
        raise RuntimeError('URDF does not contain the expected full-control joint set')
    for p in plugins:
        if p.get('filename') == 'libgazebo_ros2_control.so':
            if p.find('parameters') is None:
                raise RuntimeError('Missing controller configuration')
            p.find('parameters').text = 'config/full_controllers.yaml'
    packages = {pkg.name: pkg, 'mecanum_robot_viz': pkg.parent / 'mecanum_robot_viz'}
    extra = set()
    for mesh in root.iter('mesh'):
        uri = mesh.get('filename', '')
        if uri.startswith('package://'):
            name, rel = uri[len('package://'):].split('/', 1)
            if name not in packages:
                from ament_index_python.packages import get_package_share_directory
                packages[name] = Path(get_package_share_directory(name))
            if not (packages[name] / rel).is_file():
                raise FileNotFoundError(packages[name] / rel)
        else:
            file = Path(unquote(urlparse(uri).path) if uri.startswith('file://') else uri)
            if not file.is_absolute():
                raise RuntimeError('Unrecognized mesh path: ' + uri)
            match = None
            # Source directory paths, and installed share paths if present.
            for name, folder in packages.items():
                roots = [folder]
                try:
                    from ament_index_python.packages import get_package_share_directory
                    roots.append(Path(get_package_share_directory(name)))
                except (ImportError, LookupError):
                    pass
                for base in roots:
                    try:
                        rel = file.relative_to(base)
                        if file.is_file() or (folder / rel).is_file():
                            match = (name, rel.as_posix())
                            break
                    except ValueError:
                        continue
                if match:
                    break
            if not match:
                raise RuntimeError('Cannot safely relocate mesh: ' + uri)
            name, rel = match
            mesh.set('filename', f'package://{name}/{rel}')
        if name != pkg.name:
            extra.add(name)
    ET.indent(root, space='  ')
    xml = ET.tostring(root, encoding='unicode') + '\n'
    cmake_text = cmake.read_text()
    if START in cmake_text:
        cmake_text = re.sub(re.escape(START) + r'.*?' + re.escape(END) + r'\n?', '', cmake_text, flags=re.S)
    if re.search(r'add_library\s*\(\s*nurse_flat_base\b', cmake_text):
        raise RuntimeError('CMake already contains an unmanaged nurse_flat_base target; inspect manually')
    # Do not repeat existing install(DIRECTORY ...) rules used by the RViz package.
    dirs = set()
    for rule in re.findall(r'install\s*\(\s*DIRECTORY\s+(.*?)\bDESTINATION\b', cmake_text, re.S | re.I):
        dirs.update(rule.replace('\n', ' ').split())
    missing = [d for d in ('urdf', 'meshes', 'launch', 'config') if d not in dirs]
    install_dirs = ('install(DIRECTORY ' + ' '.join(missing) + ' DESTINATION share/${PROJECT_NAME})\n') if missing else ''
    marker = list(re.finditer(r'(?m)^\s*ament_package\s*\(\s*\)\s*$', cmake_text))
    if len(marker) != 1:
        raise RuntimeError('Expected a single ament_package() in CMakeLists.txt')
    i = marker[0].start()
    cmake_text = cmake_text[:i].rstrip() + '\n\n' + START + '\n' + CMAKE_BLOCK + install_dirs + END + '\n\n' + cmake_text[i:].lstrip()
    manifest_text = manifest.read_text()
    manifest_root = ET.fromstring(manifest_text)
    additions = []
    generic = {e.text.strip() for e in manifest_root.findall('depend') if e.text}
    for tag, deps in [('build_depend', BUILD_DEPS), ('exec_depend', sorted(set(RUN_DEPS) | extra))]:
        existing = generic | {e.text.strip() for e in manifest_root.findall(tag) if e.text}
        for dep in deps:
            if dep not in existing:
                additions.append(f'  <{tag}>{dep}</{tag}>\n')
    if additions:
        # Keep original metadata and comments.
        boundary = re.search(r'(?m)^\s*<export(?:\s|>)', manifest_text)
        i = boundary.start() if boundary else manifest_text.rindex('</package>')
        manifest_text = manifest_text[:i].rstrip() + '\n\n' + ''.join(additions) + '\n' + manifest_text[i:].lstrip('\n')
    ET.fromstring(manifest_text)
    updates = {persisted: xml, cpp: cpp_text, cmake: cmake_text, manifest: manifest_text,
               gui: gui_text, pkg / 'launch/simulation.launch.py': SIM_LAUNCH,
               pkg / 'launch/manual_control.launch.py': MANUAL_LAUNCH}
    for path, text in updates.items():
        if path.suffix == '.py':
            ast.parse(text)
    # Back up all files that may change, outside src so colcon cannot find duplicates.
    backup = pkg.parent.parent / 'nurse_v3_backups' / datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup.mkdir(parents=True)
    (backup / 'working_full_control.urdf').write_bytes(model.read_bytes())
    for path in updates:
        if path.is_file():
            dest = backup / path.relative_to(pkg)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, dest)
    for path, text in updates.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        print('Updated:', path.relative_to(pkg))
    for path in (gui, relay):
        path.chmod(path.stat().st_mode | 0o111)
    print('Backup:', backup)
    print('Preserved:', len(required_joints), 'controlled/mimic joints, V2 plugin, all sensors and collisions')
    print('Next: colcon build --packages-select nurse_robot_description --symlink-install')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--package', type=Path, default=Path.cwd())
    ap.add_argument('--model', type=Path, default=Path('/tmp/nurse_robot_full_control.urdf'))
    args = ap.parse_args()
    migrate(args.package, args.model)


if __name__ == '__main__':
    main()
