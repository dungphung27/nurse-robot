#!/usr/bin/env python3
"""RViz-only wheel rotations matching Gazebo visual-only mecanum animator.

Consume the *already limited* /cmd_vel_gazebo. Publish synthetic joint states
for the RViz URDF's continuous wheel joints. Never affects Gazebo physics.
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

# Exactly the same order, radius, L and sign as the Gazebo visual animator.
JOINTS = ['Joint002', 'Joint003', 'Joint006', 'Joint005']
RADIUS = 0.048
L = 0.171 + 0.157
MAX_WHEEL_SPEED = 3.0  # radians per second


class MecanumRvizJointStates(Node):
    def __init__(self):
        super().__init__('mecanum_rviz_joint_states')
        self.angles = [0.0] * 4
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.last_msg_wall = -1e9
        self.last_sim_ns = None
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.sub = self.create_subscription(Twist, '/cmd_vel_gazebo', self.on_cmd, 10)
        self.timer = self.create_timer(0.025, self.tick)  # 40 Hz ROS simulation time
        self.get_logger().info('RViz wheel animator ready. use_sim_time must be true.')

    def on_cmd(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(x) for x in v):
            return
        self.linear_x = max(-0.08, min(0.08, v[0]))
        self.linear_y = max(-0.06, min(0.06, v[1]))
        self.angular_z = max(-0.2, min(0.2, v[2]))
        self.last_msg_wall = time.monotonic()

    def tick(self):
        now = self.get_clock().now()
        sim_ns = now.nanoseconds
        dt = 0.0 if self.last_sim_ns is None else (sim_ns - self.last_sim_ns) * 1e-9
        self.last_sim_ns = sim_ns
        if not (0.0 < dt < 0.2):
            dt = 0.0

        if time.monotonic() - self.last_msg_wall < 0.35:
            vx, vy, wz = self.linear_x, self.linear_y, self.angular_z
        else:
            vx = vy = wz = 0.0

        # Identical kinematic formula and joint order to the Gazebo plugin.
        values = [
            (vx - vy - L * wz) / RADIUS,  # Joint002 (front-left)
            (vx + vy - L * wz) / RADIUS,  # Joint003 (rear-left)
            (vx + vy + L * wz) / RADIUS,  # Joint006 (front-right)
            (vx - vy + L * wz) / RADIUS,  # Joint005 (rear-right)
        ]
        rates = [max(-MAX_WHEEL_SPEED, min(MAX_WHEEL_SPEED, -w)) for w in values]
        self.angles = [math.remainder(a + w * dt, 2.0 * math.pi)
                       for a, w in zip(self.angles, rates)]

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = JOINTS
        msg.position = list(self.angles)
        msg.velocity = rates
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MecanumRvizJointStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
