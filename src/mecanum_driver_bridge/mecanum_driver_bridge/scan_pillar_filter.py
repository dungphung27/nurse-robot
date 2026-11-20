#!/usr/bin/env python3
"""
scan_pillar_filter.py
=====================
Loc bo cac diem LiDAR bi 4 tru nhom dinh hinh cua robot che khuat.

    driver LiDAR  ->  /scan_raw  ->  [node nay]  ->  /scan  ->  SLAM / Nav2

VI SAO CAN NODE RIENG
---------------------
/scan cua robot nay do DRIVER LIDAR publish (721 diem, angle_min = -3.1241,
increment 0.0087 rad), khong phai do serial_bridge. Nen tham so
blocked_ranges trong serial_bridge khong co tac dung gi -- phai chan o
giua duong di cua du lieu.

CAC DAI BI CHAN (do thuc nghiem, robot quay tai cho 25 vong quet)
-----------------------------------------------------------------
    tru truoc-trai :  idx  78-89   goc -140.1..-134.6 deg   d = 0.277 m
    tru sau-trai   :  idx 309-313  goc  -24.7.. -22.7 deg   d = 0.416 m
    tru sau-phai   :  idx 412-417  goc  +26.7.. +29.2 deg   d = 0.415 m
    tru truoc-phai :  idx 639-648  goc +140.1..+144.6 deg   d = 0.277 m

Hai cap doi xung, hai khoang cach khac nhau -- dung hinh chu nhat voi
LiDAR dat lech ve phia truoc (0.083 m theo URDF).

CACH PHAN BIET TRU VOI TUONG: cho robot QUAY TAI CHO roi do do lech
chuan cua tung index qua nhieu vong quet. Tru gan cung vao robot nen
gia tri KHONG DOI; tuong thi chay. Neu do luc robot dung yen se bat
nham ca tuong.

CHAY
----
    ros2 run <package> scan_pillar_filter
hoac truc tiep:
    python3 scan_pillar_filter.py --ros-args \
        -p blocked_ranges:="76-91,307-315,410-419,637-650"

REMAP DRIVER LIDAR SANG /scan_raw
---------------------------------
Trong launch file cua driver, them remapping:
    remappings=[('scan', 'scan_raw')]
Neu driver khong cho remap, doi tham so input_topic/output_topic cua
node nay cho phu hop.

KIEM TRA SAU KHI CHAY
---------------------
    ros2 topic info /scan --verbose | grep "Publisher count"    -> phai la 1
    ros2 topic hz /scan                                          -> ~10 Hz
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan


class ScanPillarFilter(Node):

    def __init__(self):
        super().__init__('scan_pillar_filter')

        self.declare_parameter('input_topic', 'scan_raw')
        self.declare_parameter('output_topic', 'scan')

        # Cac dai index bi tru che. Dinh dang: "lo-hi,lo-hi,..."
        # Da cong le 2 diem (~1 deg) moi ben cho rung lac va sai so lap dat.
        self.declare_parameter(
            'blocked_ranges', '76-91,307-315,410-419,637-650')

        # Chi chan diem GAN hon nguong nay. Bao hiem quan trong: neu chi
        # so dai bi lech (doi driver, doi do phan giai LiDAR), cac dai
        # chan se tro vao cho khac -- nhung o do vat can that thuong xa
        # hon 0.6 m nen van duoc giu lai. Dat 0.0 de tat bao hiem.
        self.declare_parameter('max_block_distance', 0.60)

        # Bao mot lan sau bao nhieu giay neu so diem scan khong khop
        # voi ky vong (dau hieu chi so dai da lech).
        self.declare_parameter('expected_points', 721)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.max_d = float(self.get_parameter('max_block_distance').value)
        self.expected_n = int(self.get_parameter('expected_points').value)

        self.blocked = []
        raw = self.get_parameter('blocked_ranges').value.strip()
        if raw:
            for seg in raw.split(','):
                lo, hi = seg.split('-')
                self.blocked.append((int(lo), int(hi)))

        # Bang tra nhanh: dung set thay vi quet danh sach moi diem
        self.block_set = set()
        for lo, hi in self.blocked:
            self.block_set.update(range(lo, hi + 1))

        qos = QoSProfile(depth=5,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)

        # RELIABLE (depth 10): SLAM/Nav2 subscribe RELIABLE. Neu publish
        # BEST_EFFORT thi DDS tu choi ghep va KHONG chuyen message nao --
        # topic van hien trong 'ros2 topic list' nhung rong hoan toan.
        # Phan SUBSCRIBE ben duoi van giu BEST_EFFORT de nhan duoc ca hai kieu.
        self.pub = self.create_publisher(LaserScan, out_topic, 10)
        self.sub = self.create_subscription(
            LaserScan, in_topic, self._on_scan, qos)

        self._warned_size = False
        self._stats_timer = self.create_timer(10.0, self._log_stats)
        self._n_msgs = 0
        self._n_blocked_total = 0

        self.get_logger().info(
            f'{in_topic} -> {out_topic} | chan {len(self.block_set)} diem '
            f'trong {len(self.blocked)} dai | chi chan khi d < {self.max_d} m')

    def _on_scan(self, msg: LaserScan):
        n = len(msg.ranges)

        # Canh bao mot lan neu so diem khac ky vong -> chi so dai co the lech
        if not self._warned_size and n != self.expected_n:
            self._warned_size = True
            self.get_logger().warn(
                f'Scan co {n} diem nhung cau hinh tinh cho {self.expected_n}. '
                f'Cac dai chan co the tro sai cho -- do lai bang cach cho '
                f'robot quay tai cho va thong ke index on dinh.')

        ranges = list(msg.ranges)
        cnt = 0
        for i in self.block_set:
            if i >= n:
                continue
            r = ranges[i]
            # Chi chan diem GAN. Neu index lech, diem o do thuong la vat
            # can that o xa -> giu lai, tranh lam robot mu mot mang.
            if self.max_d > 0.0 and not (math.isfinite(r) and r < self.max_d):
                continue
            ranges[i] = float('inf')   # inf = khong do duoc, SLAM bo qua
            cnt += 1

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = msg.intensities
        self.pub.publish(out)

        self._n_msgs += 1
        self._n_blocked_total += cnt

    def _log_stats(self):
        if self._n_msgs == 0:
            self.get_logger().warn(
                'Chua nhan duoc scan nao. Kiem tra driver LiDAR co dang '
                'publish dung topic dau vao khong.')
            return
        avg = self._n_blocked_total / self._n_msgs
        self.get_logger().info(
            f'{self._n_msgs} scan, trung binh chan {avg:.1f} diem/scan')
        self._n_msgs = 0
        self._n_blocked_total = 0


def main(args=None):
    rclpy.init(args=args)
    node = ScanPillarFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
