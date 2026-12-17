#!/usr/bin/env python3
"""Simulation-only velocity relay without amplitude clipping."""
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist


class SimulationRelay(Node):
    def __init__(self):
        super().__init__('mecanum_safe_cmd_relay')
        self.last = -1000.0
        self.target = [0., 0., 0.]
        self.value = [0., 0., 0.]
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_gazebo', 10)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info('Simulation relay: no speed clamp; acceleration and timeout retained.')

    def cb(self, msg):
        v = [msg.linear.x, msg.linear.y, msg.angular.z]
        if not all(math.isfinite(i) for i in v):
            return
        self.target = v
        self.last = time.monotonic()

    def tick(self):
        goal = self.target if time.monotonic() - self.last < 0.3 else [0., 0., 0.]
        for i in range(3):
            step = 0.05 * (0.3 if i == 2 else 0.1)
            diff = max(-step, min(step, goal[i] - self.value[i]))
            self.value[i] += diff
        # Pure translation must not carry a residual turn from the last command.
        if goal[2] == 0.0 and (goal[0] != 0.0 or goal[1] != 0.0):
            self.value[2] = 0.0
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = self.value
        self.pub.publish(msg)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '34' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Simulation only: export ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1')
    rclpy.init()
    node = SimulationRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
