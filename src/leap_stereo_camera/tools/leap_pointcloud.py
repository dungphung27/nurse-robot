import cv2
import numpy as np

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


class LeapPointCloud(Node):

    def __init__(self):

        super().__init__('leap_pointcloud_node')

        self.publisher = self.create_publisher(
            PointCloud2,
            '/leap/point_cloud',
            qos_profile_sensor_data
        )

        self.fields = [
            PointField(
                name='x', offset=0,
                datatype=PointField.FLOAT32, count=1
            ),
            PointField(
                name='y', offset=4,
                datatype=PointField.FLOAT32, count=1
            ),
            PointField(
                name='z', offset=8,
                datatype=PointField.FLOAT32, count=1
            ),
            PointField(
                name='rgb', offset=12,
                datatype=PointField.UINT32, count=1
            )
        ]

        self.get_logger().info(
            'Publishing XYZRGB /leap/point_cloud'
        )

    def publish_cloud(
        self, disparity, Q,
        heatmap, stamp_ns=None
    ):

        # 1. Reproject disparity to XYZ

        xyz = cv2.reprojectImageTo3D(
            disparity.astype(np.float32),
            Q
        )

        # 2. Remove invalid points

        valid = np.isfinite(disparity)
        valid &= disparity > 0
        valid &= np.isfinite(xyz).all(axis=2)
        valid &= xyz[:, :, 2] > 0

        points = xyz[valid]

        # 3. Optical frame -> ROS frame

        x = points[:, 2]
        y = -points[:, 0]
        z = -points[:, 1]

        # 4. Get exact colors from OpenCV heatmap

        colors = heatmap[valid].astype(np.uint32)

        b = colors[:, 0]
        g = colors[:, 1]
        r = colors[:, 2]

        rgb = (r << 16) | (g << 8) | b

        # 5. Create structured point array

        cloud_data = np.empty(
            len(points),
            dtype=[
                ('x', '<f4'),
                ('y', '<f4'),
                ('z', '<f4'),
                ('rgb', '<u4')
            ]
        )

        cloud_data['x'] = x
        cloud_data['y'] = y
        cloud_data['z'] = z
        cloud_data['rgb'] = rgb

        # 6. ROS Header

        header = Header()

        if stamp_ns is None:
            header.stamp = self.get_clock().now().to_msg()

        else:
            header.stamp.sec = int(
                stamp_ns // 1000000000
            )

            header.stamp.nanosec = int(
                stamp_ns % 1000000000
            )

        header.frame_id = 'leap_link'

        # 7. Create PointCloud2

        cloud = point_cloud2.create_cloud(
            header,
            self.fields,
            cloud_data.tolist()
        )

        # 8. Publish

        self.publisher.publish(cloud)
