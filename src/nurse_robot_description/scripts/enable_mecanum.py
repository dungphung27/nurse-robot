#!/usr/bin/env python3
"""Restore the original planar drive plugins to the generated control-test URDF."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

pkg = Path.cwd()
source = pkg / 'urdf/nurse_robot_gazebo.urdf'
test = Path('/tmp/nurse_robot_control_test.urdf')
out = Path('/tmp/nurse_robot_gui_test.urdf')
original = ET.parse(source).getroot()
robot = ET.parse(test).getroot()
files = {'libgazebo_ros_planar_move.so', 'libmecanum_visual_animator.so'}
found = set()
for g in robot.findall('gazebo'):
    for p in g.findall('plugin'):
        if p.get('filename') in files:
            g.remove(p)
for g in original.findall('gazebo'):
    for p in g.findall('plugin'):
        filename = p.get('filename')
        if filename in files and filename not in found:
            new = ET.SubElement(robot, 'gazebo', g.attrib)
            new.append(deepcopy(p))
            found.add(filename)
            print('Restored:', filename)
if found != files:
    raise RuntimeError(f'Missing original plugins: {files - found}')
if not any(p.get('filename') == 'libgazebo_ros2_control.so' for g in robot.findall('gazebo') for p in g.findall('plugin')):
    raise RuntimeError('Missing gazebo_ros2_control plugin')
ET.indent(robot, space='  ')
ET.ElementTree(robot).write(out, encoding='utf-8', xml_declaration=False)
print('Created:', out)
