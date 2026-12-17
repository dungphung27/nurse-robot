#!/usr/bin/env python3

from array import array
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class D435NavCloud(Node):

    def __init__(self):
        super().__init__('d435_nav_cloud')

        self.latest = None

        self.sub = self.create_subscription(
            PointCloud2,
            '/d435/points',
            self.callback,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            PointCloud2,
            '/d435/points_nav',
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(0.2, self.process)

        self.get_logger().info(
            'D435 navigation cloud: 5 Hz'
        )

    def callback(self, msg):
        self.latest = msg

    def process(self):
        msg = self.latest

        if msg is None:
            return

        self.latest = None

        if msg.width == 0 or msg.height == 0:
            return

        points = np.ndarray(
            shape=(msg.height, msg.width, msg.point_step),
            dtype=np.uint8,
            buffer=msg.data,
            strides=(msg.row_step, msg.point_step, 1)
        )

        if msg.height > 1:
            sampled = points[::4, ::4, :]
        else:
            step = max(1, (msg.width + 19999) // 20000)
            sampled = points[:, ::step, :]

        sampled = np.ascontiguousarray(sampled)

        out = PointCloud2()

        out.header = msg.header
        out.height = sampled.shape[0]
        out.width = sampled.shape[1]
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = out.width * out.point_step
        out.is_dense = msg.is_dense
        out.data = array('B', sampled.tobytes())

        self.pub.publish(out)


def main():
    rclpy.init()
    node = D435NavCloud()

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
