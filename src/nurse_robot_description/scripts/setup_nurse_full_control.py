#!/usr/bin/env python3
"""Generate a separate full-control model and a Gazebo Classic flat-base plugin.
Run from nurse_robot_description. Does not edit the original URDF or GUI.
"""
import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

CPP = r'''#include <cmath>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <rclcpp/rclcpp.hpp>

namespace gazebo {
class NurseFlatBase : public ModelPlugin {
  using Steady = std::chrono::steady_clock;
  physics::ModelPtr model_;
  physics::LinkPtr base_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  geometry_msgs::msg::Twist cmd_;
  Steady::time_point last_cmd_{};
  common::Time last_pub_;

 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    base_ = model_->GetLink("base_link");
    if (!base_) { gzerr << "NurseFlatBase: base_link not found\n"; return; }
    node_ = gazebo_ros::Node::Get(sdf);
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_gazebo", rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
            !std::isfinite(msg->angular.z)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        cmd_ = *msg;
        last_cmd_ = Steady::now();
      });
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    last_pub_ = model_->GetWorld()->SimTime();
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&NurseFlatBase::OnUpdate, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "NurseFlatBase: base-only velocity + flat-floor attitude constraint");
  }

  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_ = geometry_msgs::msg::Twist{};
    last_cmd_ = Steady::time_point{};
    if (model_) last_pub_ = model_->GetWorld()->SimTime();
  }

  void OnUpdate(const common::UpdateInfo &info) {
    if (!base_) return;
    geometry_msgs::msg::Twist cmd;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::chrono::duration<double>(Steady::now() - last_cmd_).count() < 0.35)
        cmd = cmd_;
    }
    // Ideal planar attitude constraint, not a physical anti-tip controller.
    // Transform the whole model together only when attitude correction is needed.
    auto model_pose = model_->WorldPose();
    const double roll = model_pose.Rot().Roll();
    const double pitch = model_pose.Rot().Pitch();
    if (std::abs(roll) > 0.001 || std::abs(pitch) > 0.001) {
      model_pose.Rot() = ignition::math::Quaterniond(0, 0, model_pose.Rot().Yaw());
      model_->SetWorldPose(model_pose);
    }
    const auto pose = base_->WorldPose();
    const double yaw = pose.Rot().Yaw();
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto previous_velocity = base_->WorldLinearVel();
    const auto previous_angular = base_->WorldAngularVel();
    // Preserve Z velocity: gravity and floor contacts remain active.
    // Never assign a common velocity to the arm or other articulated links.
    base_->SetLinearVel(ignition::math::Vector3d(
      c*cmd.linear.x - s*cmd.linear.y,
      s*cmd.linear.x + c*cmd.linear.y,
      previous_velocity.Z()));
    base_->SetAngularVel(ignition::math::Vector3d(0, 0, cmd.angular.z));

    if (info.simTime < last_pub_) last_pub_ = info.simTime;
    if ((info.simTime - last_pub_).Double() < 1.0/30.0) return;
    last_pub_ = info.simTime;
    // Report the measured velocity before the new velocity assignment.
    const auto velocity = previous_velocity;
    const auto angular = previous_angular;
    nav_msgs::msg::Odometry od;
    od.header.stamp.sec = static_cast<int32_t>(info.simTime.sec);
    od.header.stamp.nanosec = static_cast<uint32_t>(info.simTime.nsec);
    od.header.frame_id = "odom";
    od.child_frame_id = "base_link";
    od.pose.pose.position.x = pose.Pos().X();
    od.pose.pose.position.y = pose.Pos().Y();
    od.pose.pose.position.z = pose.Pos().Z();
    od.pose.pose.orientation.x = pose.Rot().X();
    od.pose.pose.orientation.y = pose.Rot().Y();
    od.pose.pose.orientation.z = pose.Rot().Z();
    od.pose.pose.orientation.w = pose.Rot().W();
    od.twist.twist.linear.x = c*velocity.X() + s*velocity.Y();
    od.twist.twist.linear.y = -s*velocity.X() + c*velocity.Y();
    od.twist.twist.angular.z = angular.Z();
    for (auto *cov : {&od.pose.covariance, &od.twist.covariance}) {
      (*cov)[0] = (*cov)[7] = 0.0001;
      (*cov)[14] = (*cov)[21] = (*cov)[28] = 1e6;
      (*cov)[35] = 0.01;
    }
    odom_->publish(od);
    geometry_msgs::msg::TransformStamped tr;
    tr.header = od.header;
    tr.child_frame_id = od.child_frame_id;
    tr.transform.translation.x = od.pose.pose.position.x;
    tr.transform.translation.y = od.pose.pose.position.y;
    tr.transform.translation.z = od.pose.pose.position.z;
    tr.transform.rotation = od.pose.pose.orientation;
    tf_->sendTransform(tr);
  }
};
GZ_REGISTER_MODEL_PLUGIN(NurseFlatBase)
}  // namespace gazebo
'''

CMAKE = '''cmake_minimum_required(VERSION 3.16)
project(nurse_flat_base LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
add_library(nurse_flat_base SHARED nurse_flat_base.cpp)
target_compile_features(nurse_flat_base PUBLIC cxx_std_17)
target_include_directories(nurse_flat_base PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(nurse_flat_base PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(nurse_flat_base ${GAZEBO_LIBRARIES})
ament_target_dependencies(nurse_flat_base gazebo_ros rclcpp geometry_msgs nav_msgs tf2_ros)
'''

GROUPS = {
    'body_controller': ['upper_drawer_joint', 'lower_left_door_joint',
                        'lower_right_door_joint', 'arm_lift_joint', 'd435_tilt_joint'],
    'arm_controller': ['joint1', 'joint2', 'joint3', 'joint4'],
    'gripper_controller': ['gripper_left_joint'],
}


def config_text():
    lines = ['controller_manager:', '  ros__parameters:', '    update_rate: 100',
             '    use_sim_time: true', '    joint_state_broadcaster:',
             '      type: joint_state_broadcaster/JointStateBroadcaster']
    for group in GROUPS:
        lines += [f'    {group}:', '      type: joint_trajectory_controller/JointTrajectoryController']
    for group, names in GROUPS.items():
        lines += ['', f'{group}:', '  ros__parameters:', '    use_sim_time: true', '    joints:']
        lines += [f'      - {name}' for name in names]
        lines += ['    command_interfaces: [position]', '    state_interfaces: [position, velocity]',
                  '    state_publish_rate: 50.0', '    action_monitor_rate: 20.0',
                  '    allow_partial_joints_goal: false']
    return '\n'.join(lines) + '\n'


def generate(pkg: Path, output: Path, mode: str):
    source = pkg / 'urdf/nurse_robot_gazebo.urdf'
    robot = ET.parse(source).getroot()
    names = [n for group in GROUPS.values() for n in group] + ['gripper_right_joint']
    joints = {j.get('name'): j for j in robot.findall('joint')}
    links = {l.get('name'): l for l in robot.findall('link')}
    for name in names:
        if name not in joints or joints[name].get('type') not in ('revolute', 'prismatic', 'continuous'):
            raise RuntimeError(f'{name} absent or fixed in {source}; need original unlocked physics URDF')
        child = links[joints[name].find('child').get('link')]
        if child.find('inertial') is None:
            raise RuntimeError(f'No inertia: {child.get("name")}')
    for name in ('body_link', 'base_link', 'd435_link'):
        if name not in links:
            raise RuntimeError('Missing ' + name)

    # Humble's GazeboSystem uses the mimic parameters as well as the URDF mimic tag.
    right = joints['gripper_right_joint']
    mimic = right.find('mimic')
    if mimic is None:
        mimic = ET.SubElement(right, 'mimic', joint='gripper_left_joint', multiplier='1', offset='0')
    if (mimic.get('joint') != 'gripper_left_joint' or
        float(mimic.get('multiplier', '1')) != 1 or float(mimic.get('offset', '0')) != 0):
        raise RuntimeError('Unexpected gripper mimic geometry: inspect original joint before proceeding')

    for tag in ('ros2_control', 'transmission'):
        for el in robot.findall(tag):
            robot.remove(el)
    planar_count = 0
    for gz in robot.findall('gazebo'):
        for plugin in gz.findall('plugin'):
            filename = plugin.get('filename', '')
            if filename.endswith('libgazebo_ros_planar_move.so'):
                planar_count += 1
                gz.remove(plugin)
            elif filename.endswith(('libgazebo_ros2_control.so', 'libnurse_flat_base.so')):
                gz.remove(plugin)
            elif mode == 'arm-only' and filename.endswith('libmecanum_visual_animator.so'):
                gz.remove(plugin)
    if planar_count != 1:
        print(f'Warning: expected one original planar plugin, found {planar_count}')

    # Keep the previous low-friction approximation for flat base testing.
    # Do not alter masses, sensor poses, chassis collision geometry, or link origins.
    if mode == 'flat':
        for name in ('Link001', 'Link003', 'Link004', 'Link005'):
            gz = robot.find(f'./gazebo[@reference="{name}"]')
            if gz is None:
                gz = ET.SubElement(robot, 'gazebo', reference=name)
            for key in ('mu1', 'mu2'):
                el = gz.find(key)
                if el is None:
                    el = ET.SubElement(gz, key)
                el.text = '0.01'
        gz = ET.SubElement(robot, 'gazebo')
        ET.SubElement(gz, 'plugin', name='nurse_flat_base', filename='libnurse_flat_base.so')

    config = pkg / 'config/full_controllers.yaml'
    config.parent.mkdir(exist_ok=True)
    config.write_text(config_text())
    rc = ET.SubElement(robot, 'ros2_control', name='NurseRobotFullGazeboSystem', type='system')
    hw = ET.SubElement(rc, 'hardware')
    ET.SubElement(hw, 'plugin').text = 'gazebo_ros2_control/GazeboSystem'
    for name in names:
        j = ET.SubElement(rc, 'joint', name=name)
        if name == 'gripper_right_joint':
            ET.SubElement(j, 'param', name='mimic').text = 'gripper_left_joint'
            ET.SubElement(j, 'param', name='multiplier').text = '1'
        cmd = ET.SubElement(j, 'command_interface', name='position')
        limit = joints[name].find('limit')
        if limit is not None:
            for a, b in [('min', 'lower'), ('max', 'upper')]:
                if b in limit.attrib:
                    ET.SubElement(cmd, 'param', name=a).text = limit.get(b)
        pos = ET.SubElement(j, 'state_interface', name='position')
        ET.SubElement(pos, 'param', name='initial_value').text = str(math.radians(20) if name == 'd435_tilt_joint' else 0.0)
        ET.SubElement(j, 'state_interface', name='velocity')
        ET.SubElement(j, 'state_interface', name='effort')
    gz = ET.SubElement(robot, 'gazebo')
    pl = ET.SubElement(gz, 'plugin', name='nurse_gazebo_ros2_control', filename='libgazebo_ros2_control.so')
    for tag, val in [('robot_param','robot_description'), ('robot_param_node','robot_state_publisher'),
                     ('parameters', str(config)), ('hold_joints','true')]:
        ET.SubElement(pl, tag).text = val

    packages = {'nurse_robot_description': pkg, 'mecanum_robot_viz': pkg.parent / 'mecanum_robot_viz'}
    for mesh in robot.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith('package://'):
            package, relative = filename[10:].split('/', 1)
            if package not in packages:
                from ament_index_python.packages import get_package_share_directory
                packages[package] = Path(get_package_share_directory(package))
            path = packages[package] / relative
            if not path.is_file():
                raise FileNotFoundError(path)
            mesh.set('filename', path.as_uri())
    ET.indent(robot, space='  ')
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(robot).write(output, encoding='utf-8', xml_declaration=False)
    folder = pkg / 'scripts/nurse_flat_base_plugin'
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'nurse_flat_base.cpp').write_text(CPP)
    (folder / 'CMakeLists.txt').write_text(CMAKE)
    print('Mode:', mode)
    print('URDF:', output)
    print('YAML:', config)
    print('C++ source:', folder)
    print('Independent controlled joints:', len(names) - 1, '| mimic:', names[-1])
    for group, group_names in GROUPS.items():
        print(group, ':', ', '.join(group_names))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['flat', 'arm-only'], default='flat')
    ap.add_argument('--package', type=Path, default=Path.cwd())
    ap.add_argument('--output', type=Path, default=Path('/tmp/nurse_robot_full_control.urdf'))
    args = ap.parse_args()
    generate(args.package.resolve(), args.output.resolve(), args.mode)


if __name__ == '__main__':
    main()
