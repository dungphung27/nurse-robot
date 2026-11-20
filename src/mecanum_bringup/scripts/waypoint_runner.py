#!/usr/bin/env python3
"""
waypoint_runner.py
====================
Doc file waypoints.yaml (tao boi waypoint_recorder.py) va DI LAN LUOT
qua mot danh sach ten waypoint, goi navigate_to_pose cho tung diem.

Day la mot ACTION SERVER rieng cua chung ta, bao boc navigate_to_pose
cua Nav2 -- vi Nav2 chi biet toa do (x,y,yaw), khong biet "ten".

CACH DUNG (action client tu dong hoa)
--------------------------------------
    ros2 run mecanum_bringup waypoint_runner --ros-args \
        -p waypoints_file:=~/waypoints.yaml

Roi tu terminal khac, GOI ACTION:
    ros2 action send_goal /run_waypoints mecanum_bringup_msgs/action/RunWaypoints \
        "{names: ['tram_sac', 'diem_giao_1', 'diem_giao_2']}"

Neu chua co custom action message (thuong la truong hop nay luc moi lam),
DUNG BAN DON GIAN o duoi: goi truc tiep tu Python, khong can dinh nghia
.action rieng -- xem class WaypointRunner.run_sequence().

TICH HOP VOI DASHBOARD
-----------------------
server.py (dashboard) co the goi thang:
    from waypoint_runner import WaypointRunner
    runner = WaypointRunner(node)  # node la DashboardNode da co san
    runner.run_sequence(['tram_sac', 'diem_giao_1'])
"""

import math
import sys
import time
from pathlib import Path
from typing import List, Optional

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class WaypointRunner:
    """
    Boc navigate_to_pose de di qua CHUOI waypoint dat ten, tuan tu, cho
    tung diem xong (thanh cong hoac that bai) moi sang diem tiep theo.

    Dung duoc theo 2 kieu:
      (a) Ben trong mot node ROS2 co san (vd DashboardNode) -- truyen
          node do vao constructor, KHONG can rclpy.init() rieng.
      (b) Chay doc lap qua __main__ o cuoi file.
    """

    def __init__(self, node: Node, waypoints_file: str = '~/waypoints.yaml'):
        self.node = node
        self.path = Path(waypoints_file).expanduser()
        self._client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self._cancelled = False

    # ------------------------------------------------------------------
    def load_waypoints(self) -> dict:
        if not self.path.exists():
            raise FileNotFoundError(
                f'Khong tim thay {self.path}. Dung waypoint_recorder.py de tao.')
        with open(self.path) as f:
            data = yaml.safe_load(f) or {}
        return data.get('waypoints', {})

    def cancel(self):
        """Goi tu ben ngoai (vi du nut Huy tren dashboard) de dung giua chung."""
        self._cancelled = True

    # ------------------------------------------------------------------
    def run_sequence(self, names: List[str],
                     on_progress=None,
                     goal_tolerance_wait_sec: float = 0.5) -> dict:
        """
        Di lan luot qua danh sach ten waypoint.

        on_progress(index, name, status): callback tuy chon, goi sau
            MOI diem, status la 'succeeded' | 'failed' | 'canceled'.

        Tra ve dict:
            {'completed': [...ten da toi...], 'failed_at': ten hoac None,
             'cancelled': bool}
        """
        self._cancelled = False
        wps = self.load_waypoints()
        completed = []

        for i, name in enumerate(names):
            if self._cancelled:
                return {'completed': completed, 'failed_at': None, 'cancelled': True}

            if name not in wps:
                self.node.get_logger().error(
                    f"Waypoint '{name}' khong ton tai trong {self.path}")
                if on_progress:
                    on_progress(i, name, 'failed')
                return {'completed': completed, 'failed_at': name, 'cancelled': False}

            p = wps[name]
            self.node.get_logger().info(
                f"[{i+1}/{len(names)}] Dang di toi '{name}' "
                f"(x={p['x']:.2f}, y={p['y']:.2f})")

            status = self._navigate_to(p['x'], p['y'], p.get('yaw', 0.0))

            if on_progress:
                on_progress(i, name, status)

            if status == 'succeeded':
                completed.append(name)
                time.sleep(goal_tolerance_wait_sec)
            elif status == 'canceled':
                return {'completed': completed, 'failed_at': None, 'cancelled': True}
            else:  # failed
                self.node.get_logger().error(f"That bai tai waypoint '{name}'")
                return {'completed': completed, 'failed_at': name, 'cancelled': False}

        self.node.get_logger().info(f'Da di het {len(names)} waypoint.')
        return {'completed': completed, 'failed_at': None, 'cancelled': False}

    # ------------------------------------------------------------------
    def _navigate_to(self, x: float, y: float, yaw: float) -> str:
        """Gui MOT goal, cho ket qua dong bo (blocking). Tra ve
        'succeeded' | 'failed' | 'canceled'."""
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.node.get_logger().error('navigate_to_pose khong san sang')
            return 'failed'

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(float(yaw))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.node.get_logger().error('Goal bi tu choi')
            return 'failed'

        result_future = goal_handle.get_result_async()
        while not result_future.done():
            if self._cancelled:
                goal_handle.cancel_goal_async()
                return 'canceled'
            rclpy.spin_once(self.node, timeout_sec=0.2)

        status = result_future.result().status
        return {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(status, 'failed')


# ============================================================================
# Chay doc lap tu dong lenh
# ============================================================================
def main():
    import argparse
    ap = argparse.ArgumentParser(
        description='Di lan luot qua mot chuoi waypoint da dat ten.')
    ap.add_argument('names', nargs='+',
                    help="Ten cac waypoint, theo dung thu tu can di. "
                         "Vi du: tram_sac diem_giao_1 diem_giao_2")
    ap.add_argument('--file', default='~/waypoints.yaml')
    args = ap.parse_args()

    rclpy.init()
    node = Node('waypoint_runner')
    runner = WaypointRunner(node, args.file)

    def progress(i, name, status):
        icon = {'succeeded': 'OK', 'failed': 'THAT BAI', 'canceled': 'DA HUY'}[status]
        print(f'  -> {name}: {icon}')

    try:
        result = runner.run_sequence(args.names, on_progress=progress)
        print()
        if result['cancelled']:
            print('Da huy giua chung.')
        elif result['failed_at']:
            print(f"Dung lai tai '{result['failed_at']}'. "
                  f"Da hoan thanh: {result['completed']}")
            sys.exit(1)
        else:
            print(f"Hoan thanh toan bo {len(result['completed'])} waypoint.")
    except FileNotFoundError as e:
        print(f'LOI: {e}', file=sys.stderr)
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
