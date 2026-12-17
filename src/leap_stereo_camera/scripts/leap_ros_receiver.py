#!/usr/bin/env python3
"""ROS 2 TCP frame receiver. Runs with /usr/bin/python3, not Leap SDK venv."""
import socket
import struct
import threading
import zlib
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from stereo_core import CalibratedStereo

HEADER = struct.Struct('!4sQHHII') # magic, unix_ns, height, width, left_png_n, right_png_n
MAX_COMPRESSED_IMAGE = 2_000_000


def recv_exact(sock, n):
    chunks = []
    while n > 0:
        part = sock.recv(n)
        if not part:
            raise ConnectionError('sender disconnected')
        chunks.append(part)
        n -= len(part)
    return b''.join(chunks)


def decode_png(data, h, w):
    img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None or img.shape != (h, w):
        raise ValueError(f'Corrupt or unexpected PNG image; expected {w}x{h}')
    return img


def ros_stamp(unix_ns):
    return Time(sec=int(unix_ns // 1_000_000_000), nanosec=int(unix_ns % 1_000_000_000))


def make_image(arr, stamp, frame_id, encoding):
    msg = Image()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.height, msg.width = arr.shape
    msg.encoding = encoding
    msg.is_bigendian = False
    msg.step = int(arr.strides[0]) if arr.flags['C_CONTIGUOUS'] else int(arr.shape[1] * arr.dtype.itemsize)
    msg.data = np.ascontiguousarray(arr).tobytes()
    return msg


def make_camera_info(stamp, frame_id, K=None, D=None, R=None, P=None, wh=None, rectified=False):
    msg = CameraInfo()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    if wh:
        msg.width, msg.height = wh
    if K is not None:
        msg.k = K.reshape(-1).tolist()
        msg.d = [0.0] * 5 if rectified else np.asarray(D).ravel().tolist()
        msg.distortion_model = 'plumb_bob'
        msg.r = np.eye(3).reshape(-1).tolist() if R is None else R.reshape(-1).tolist()
        msg.p = np.hstack([K, np.zeros((3, 1))]).reshape(-1).tolist() if P is None else P.reshape(-1).tolist()
    # K=0 signals UNCALIBRATED per sensor_msgs/CameraInfo conventions.
    return msg


def make_pointcloud(points, stamp, frame_id):
    cloud = PointCloud2()
    cloud.header = Header(stamp=stamp, frame_id=frame_id)
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)]
    cloud.is_bigendian = False
    cloud.point_step = 12
    cloud.row_step = cloud.width * cloud.point_step
    cloud.is_dense = True
    cloud.data = points.tobytes()
    return cloud


class LeapStereoReceiver(Node):
    def __init__(self):
        super().__init__('leap_stereo_receiver')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 18933)
        self.declare_parameter('calibration', '')
        self.declare_parameter('num_disparities', 96)
        self.declare_parameter('block_size', 5)
        self.declare_parameter('min_depth_m', 0.12)
        self.declare_parameter('max_depth_m', 1.50)
        self.declare_parameter('cloud_stride', 4)
        self.cal = None
        cal_path = self.get_parameter('calibration').value
        if cal_path:
            self.cal = CalibratedStereo.load(cal_path)
            self.get_logger().info(f'Loaded stereo calibration: {cal_path}, '
                                   f'baseline={np.linalg.norm(self.cal.T):.4f} m')
        else:
            self.get_logger().warning('UNCALIBRATED MODE: publishing ONLY raw IR images. '
                                      'Depth/disparity/3D cloud DISABLED.')
        self.pub_left = self.create_publisher(Image, '/leap/left/image_raw', 10)
        self.pub_right = self.create_publisher(Image, '/leap/right/image_raw', 10)
        self.info_left = self.create_publisher(CameraInfo, '/leap/left/camera_info', 10)
        self.info_right = self.create_publisher(CameraInfo, '/leap/right/camera_info', 10)
        self.pub_info_rect_left = self.create_publisher(CameraInfo, '/leap/left/camera_info_rect', 10)
        self.pub_info_rect_right = self.create_publisher(CameraInfo, '/leap/right/camera_info_rect', 10)
        self.pub_rect_left = self.create_publisher(Image, '/leap/left/image_rect', 10)
        self.pub_rect_right = self.create_publisher(Image, '/leap/right/image_rect', 10)
        self.pub_disp = self.create_publisher(Image, '/leap/disparity', 10)
        self.pub_depth = self.create_publisher(Image, '/leap/depth', 10)
        self.pub_points = self.create_publisher(PointCloud2, '/leap/points', 10)
        self.frames = deque(maxlen=1)
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._receive_loop, daemon=True)
        self._worker.start()
        self.create_timer(0.05, self._publish_latest)  # Max 20 Hz processing

    def _receive_loop(self):
        host = str(self.get_parameter('host').value)
        port = int(self.get_parameter('port').value)
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
                server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server.bind((host, port))
                server.listen(1)
                server.settimeout(1.0)
                self.get_logger().info(f'Waiting for Leap capture at {host}:{port}')
                while not self._stop.is_set():
                    try:
                        client, addr = server.accept()
                    except socket.timeout:
                        continue
                    self.get_logger().info(f'Leap sender connected: {addr}')
                    with client:
                        client.settimeout(2.0)
                        try:
                            while not self._stop.is_set():
                                blob = recv_exact(client, HEADER.size)
                                magic, stamp_ns, h, w, nl, nr = HEADER.unpack(blob)
                                if magic != b'LPR1' or w > 4096 or h > 2160 or not (0 < nl < MAX_COMPRESSED_IMAGE) or not (0 < nr < MAX_COMPRESSED_IMAGE):
                                    raise ValueError('Invalid leap frame header')
                                left = decode_png(recv_exact(client, nl), h, w)
                                right = decode_png(recv_exact(client, nr), h, w)
                                self.frames.append((stamp_ns, left, right))
                        except (OSError, ConnectionError, ValueError) as ex:
                            self.get_logger().warning(f'Sender disconnected: {ex}')
        except OSError as ex:
            self.get_logger().error(f'Cannot bind Leap receiver TCP socket: {ex}')

    def _publish_latest(self):
        if not self.frames:
            return
        stamp_ns, left, right = self.frames.pop()
        self.frames.clear()
        stamp = ros_stamp(stamp_ns)
        left_frame = 'leap_left_optical_frame'
        right_frame = 'leap_right_optical_frame'
        self.pub_left.publish(make_image(left, stamp, left_frame, 'mono8'))
        self.pub_right.publish(make_image(right, stamp, right_frame, 'mono8'))
        if self.cal is None:
            self.info_left.publish(make_camera_info(stamp, left_frame, wh=(left.shape[1], left.shape[0])))
            self.info_right.publish(make_camera_info(stamp, right_frame, wh=(right.shape[1], right.shape[0])))
            return
        try:
            cal = self.cal
            lrect, rrect, disp, depth = cal.process(
                left, right,
                num_disparities=int(self.get_parameter('num_disparities').value),
                block_size=int(self.get_parameter('block_size').value),
                min_depth=float(self.get_parameter('min_depth_m').value),
                max_depth=float(self.get_parameter('max_depth_m').value))
            wh = (cal.width, cal.height)
            self.info_left.publish(make_camera_info(stamp, left_frame, cal.K1, cal.D1, wh=wh))
            self.info_right.publish(make_camera_info(stamp, right_frame, cal.K2, cal.D2, wh=wh))
            # Rectified camera_info uses rectified intrinsics and stereo projection P.
            self.pub_info_rect_left.publish(make_camera_info(
                stamp, left_frame, cal.P1[:, :3], np.zeros(5),
                P=cal.P1, wh=wh, rectified=True))
            self.pub_info_rect_right.publish(make_camera_info(
                stamp, right_frame, cal.P2[:, :3], np.zeros(5),
                P=cal.P2, wh=wh, rectified=True))
            self.pub_rect_left.publish(make_image(lrect, stamp, left_frame, 'mono8'))
            self.pub_rect_right.publish(make_image(rrect, stamp, left_frame, 'mono8'))
            self.pub_disp.publish(make_image(disp, stamp, left_frame, '32FC1'))
            self.pub_depth.publish(make_image(depth, stamp, left_frame, '32FC1'))
            pts = cal.xyz(depth, stride=max(1, int(self.get_parameter('cloud_stride').value)))
            self.pub_points.publish(make_pointcloud(pts, stamp, left_frame))
        except Exception as ex:
            self.get_logger().error(f'Stereo processing failed: {ex}')

    def destroy_node(self):
        self._stop.set()
        self._worker.join(timeout=2.0)
        return super().destroy_node()


def main():
    rclpy.init()
    node = LeapStereoReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
