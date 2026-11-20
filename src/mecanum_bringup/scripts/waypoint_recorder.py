#!/usr/bin/env python3
"""
waypoint_recorder.py
=====================
Cong cu dong CLI de LUU WAYPOINT: lai robot toi vi tri mong muon (bang
teleop/joy), roi chay lenh nay de ghi lai pose HIEN TAI (tu /amcl_pose)
vao file YAML voi mot cai ten ban dat.

CACH DUNG
---------
    # Lai robot toi vi tri A, roi:
    ros2 run mecanum_bringup waypoint_recorder save tram_sac

    # Lai toi vi tri B, roi:
    ros2 run mecanum_bringup waypoint_recorder save diem_giao_1

    # Xem danh sach da luu:
    ros2 run mecanum_bringup waypoint_recorder list

    # Xoa mot waypoint:
    ros2 run mecanum_bringup waypoint_recorder delete diem_giao_1

    # Doi file luu (mac dinh ~/waypoints.yaml):
    ros2 run mecanum_bringup waypoint_recorder save tram_sac --file ~/my_wp.yaml

FILE YAML SINH RA
-----------------
waypoints:
  tram_sac:
    x: -3.02
    y: 1.15
    yaw: 0.03
  diem_giao_1:
    x: 2.41
    y: -0.88
    yaw: 1.57
"""

import argparse
import math
import sys
import time
from pathlib import Path

import yaml

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros


def yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class _PoseGrabber(Node):
    """Node tam thoi: doc TF map -> base_footprint (KHONG subscribe
    /amcl_pose). Ly do: AMCL chi PUBLISH /amcl_pose khi thuc su cap nhat
    bo loc (ngan boi update_min_d/update_min_a trong amcl params) -- neu
    robot dung yen tu luc dat initial pose, se KHONG CO message moi nao,
    va node moi tao cung khong nhan lai duoc message cu (QoS VOLATILE).
    TF thi AMCL phat LIEN TUC bat ke robot co di chuyen hay khong, nen
    dang tin cay hon nhieu cho viec "doc vi tri hien tai"."""

    def __init__(self, map_frame='map', base_frame='base_footprint'):
        super().__init__('waypoint_recorder_grab')
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def try_get_pose(self):
        try:
            tfm = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time(),
                timeout=Duration(seconds=0.05))
        except Exception:
            return None
        t = tfm.transform.translation
        q = tfm.transform.rotation
        return (t.x, t.y, yaw_from_quat(q))


def get_current_pose(timeout_sec: float = 5.0):
    """Doi TF map -> base_footprint san sang, tra ve (x, y, yaw) hoac
    None neu timeout (vi du AMCL chua duoc dat initial pose lan nao)."""
    node = _PoseGrabber()
    start = time.monotonic()
    try:
        while time.monotonic() - start < timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.2)
            pose = node.try_get_pose()
            if pose is not None:
                return pose
    finally:
        node.destroy_node()
    return None


def load_yaml(path: Path) -> dict:
    if not path.exists():
        return {'waypoints': {}}
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    data.setdefault('waypoints', {})
    return data


def save_yaml(path: Path, data: dict):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)


def cmd_save(args):
    print(f'Dang doi vi tri tu /amcl_pose (toi da {args.timeout}s)...')
    pose = get_current_pose(args.timeout)
    if pose is None:
        print('LOI: khong nhan duoc /amcl_pose. AMCL da chay va da dinh vi chua?',
              file=sys.stderr)
        sys.exit(1)
    x, y, yaw = pose

    path = Path(args.file).expanduser()
    data = load_yaml(path)
    existed = args.name in data['waypoints']
    data['waypoints'][args.name] = {
        'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3)}
    save_yaml(path, data)

    action = 'Da CAP NHAT' if existed else 'Da LUU'
    print(f"{action} waypoint '{args.name}': "
          f"x={x:.3f} y={y:.3f} yaw={yaw:.3f} rad ({math.degrees(yaw):.1f} deg)")
    print(f'-> {path}')


def cmd_list(args):
    path = Path(args.file).expanduser()
    data = load_yaml(path)
    wps = data['waypoints']
    if not wps:
        print(f'Chua co waypoint nao trong {path}')
        return
    print(f"{'ten':<20}{'x':>10}{'y':>10}{'yaw (deg)':>12}")
    print('-' * 52)
    for name, p in wps.items():
        print(f"{name:<20}{p['x']:>10.3f}{p['y']:>10.3f}"
              f"{math.degrees(p['yaw']):>12.1f}")


def cmd_delete(args):
    path = Path(args.file).expanduser()
    data = load_yaml(path)
    if args.name not in data['waypoints']:
        print(f"Khong tim thay waypoint '{args.name}'", file=sys.stderr)
        sys.exit(1)
    del data['waypoints'][args.name]
    save_yaml(path, data)
    print(f"Da xoa waypoint '{args.name}'")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--file', default='~/waypoints.yaml',
                    help='Duong dan file YAML (mac dinh ~/waypoints.yaml)')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p_save = sub.add_parser('save', help='Luu vi tri hien tai voi mot ten')
    p_save.add_argument('name', help="Ten waypoint, vi du 'tram_sac'")
    p_save.add_argument('--timeout', type=float, default=5.0,
                        help='Giay cho /amcl_pose truoc khi bao loi')
    p_save.set_defaults(func=cmd_save)

    p_list = sub.add_parser('list', help='Liet ke cac waypoint da luu')
    p_list.set_defaults(func=cmd_list)

    p_del = sub.add_parser('delete', help='Xoa mot waypoint')
    p_del.add_argument('name')
    p_del.set_defaults(func=cmd_delete)

    args = ap.parse_args()

    rclpy.init()
    try:
        args.func(args)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
