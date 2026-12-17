#!/usr/bin/env python3
"""Manual control console for Nurse Robot V3 simulation, ROS 2 Humble."""
import math
import os
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration

# label, joint, display minimum, display maximum, unit, max test speed (SI)
BODY = [
    ('Ngăn kéo', 'upper_drawer_joint', 0, 330, 'mm', .06),
    ('Cửa trái', 'lower_left_door_joint', 0, 110, '°', .45),
    ('Cửa phải', 'lower_right_door_joint', 0, 110, '°', .45),
    ('Bàn nâng', 'arm_lift_joint', 0, 600, 'mm', .06),
    ('Góc D435', 'd435_tilt_joint', -10, 45, '°', .45),
]
ARM = [
    ('Joint 1', 'joint1', -180, 180, '°', .4),
    ('Joint 2', 'joint2', -85, 85, '°', .4),
    ('Joint 3', 'joint3', -85, 80, '°', .4),
    ('Joint 4', 'joint4', -97, 112, '°', .4),
]
GRIPPER = [('Gripper', 'gripper_left_joint', -10, 19, 'mm', .015)]

def to_si(value, unit):
    return value / 1000. if unit == 'mm' else math.radians(value)

def from_si(value, unit):
    return value * 1000. if unit == 'mm' else math.degrees(value)

class RobotNode(Node):
    def __init__(self):
        super().__init__('nurse_control_gui')
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.joints = {}
        self.odom = None
        self.odom_stamp = 0.
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.trajectory_clients = {name: ActionClient(self, FollowJointTrajectory, f'/{name}/follow_joint_trajectory')
                        for name in ('body_controller', 'arm_controller', 'gripper_controller')}
    def on_joints(self, msg):
        now = time.monotonic()
        for name, pos in zip(msg.name, msg.position):
            if math.isfinite(pos):
                self.joints[name] = (pos, now)
    def on_odom(self, msg):
        v = msg.twist.twist
        self.odom = (v.linear.x, v.linear.y, v.angular.z)
        self.odom_stamp = time.monotonic()
    def velocity(self, vx=0., vy=0., wz=0.):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.vel_pub.publish(msg)

class Console:
    def __init__(self, root, node):
        self.root, self.node = root, node
        self.closed = False
        self.direction = None
        self.last_drive = 0.
        self.groups = {}
        self.root.title('Nurse Robot V3 | Simulation Control')
        self.root.geometry('1100x660')
        self.root.minsize(900, 560)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('Title.TLabel', font=('Sans', 19, 'bold'))
        style.configure('Header.TLabel', font=('Sans', 12, 'bold'))
        style.configure('Stop.TButton', background='#b91c1c', foreground='white', font=('Sans', 11, 'bold'))
        style.map('Stop.TButton', background=[('active', '#dc2626')])
        outer = ttk.Frame(root, padding=15)
        outer.pack(fill='both', expand=True)
        ttk.Label(outer, text='NURSE ROBOT V3   /   MANUAL CONTROL', style='Title.TLabel').pack(anchor='w')
        ttk.Label(outer, text='Gazebo Classic • ROS 2 Humble • Simulation domain 34').pack(anchor='w', pady=(0, 12))
        main = ttk.Frame(outer)
        main.pack(fill='both', expand=True)
        left = ttk.LabelFrame(main, text='  Đế mecanum  ', padding=12)
        left.pack(side='left', fill='y', padx=(0, 12))
        right = ttk.LabelFrame(main, text='  Điều khiển khớp  ', padding=12)
        right.pack(side='left', fill='both', expand=True)
        self.speed = tk.StringVar(value='0.20')
        self.yaw = tk.StringVar(value='0.50')
        self.make_speed(left, 'Vận tốc tịnh tiến (m/s)', self.speed)
        self.make_speed(left, 'Vận tốc quay (rad/s)', self.yaw)
        ttk.Label(left, text='Giữ nút để chạy • Thả để dừng').pack(pady=(12, 4))
        pad = ttk.Frame(left)
        pad.pack()
        for row, col, label, direction in [
            (0,0,'↖',(1,1,0)), (0,1,'↑',(1,0,0)), (0,2,'↗',(1,-1,0)),
            (1,0,'←',(0,1,0)), (1,2,'→',(0,-1,0)),
            (2,0,'↙',(-1,1,0)), (2,1,'↓',(-1,0,0)), (2,2,'↘',(-1,-1,0)),
            (3,0,'↺',(0,0,1)), (3,2,'↻',(0,0,-1))]:
            b = ttk.Button(pad, text=label, width=7)
            b.grid(row=row, column=col, padx=3, pady=3, ipady=7)
            b.bind('<ButtonPress-1>', lambda e, d=direction: self.start_drive(d))
            b.bind('<ButtonRelease-1>', self.stop_drive)
            b.bind('<Leave>', self.stop_drive)
        ttk.Button(pad, text='STOP', style='Stop.TButton', command=self.stop_drive, width=7).grid(row=1, column=1, ipady=7)
        self.cmd_text = tk.StringVar(value='Vx 0.000 | Vy 0.000 | Wz 0.000')
        self.odom_text = tk.StringVar(value='Chưa nhận /odom')
        self.drive_status = tk.StringVar(value='Đang kiểm tra relay…')
        ttk.Label(left, text='Lệnh vận tốc', style='Header.TLabel').pack(anchor='w', pady=(14, 0))
        ttk.Label(left, textvariable=self.cmd_text).pack(anchor='w')
        ttk.Label(left, text='Odometry phản hồi', style='Header.TLabel').pack(anchor='w', pady=(10, 0))
        ttk.Label(left, textvariable=self.odom_text).pack(anchor='w')
        ttk.Label(left, textvariable=self.drive_status, wraplength=250).pack(anchor='w', pady=10)
        book = ttk.Notebook(right)
        book.pack(fill='both', expand=True)
        self.make_group(book, 'Thân robot', 'body_controller', BODY)
        self.make_group(book, 'OpenManipulator-X', 'arm_controller', ARM)
        self.make_group(book, 'Gripper', 'gripper_controller', GRIPPER)
        ttk.Label(right, text='Thanh trượt là mục tiêu; giá trị thực lấy từ /joint_states.\nNhấn Gửi mục tiêu để thực thi trajectory. Các nhóm chưa có controller sẽ bị khóa.', wraplength=610).pack(anchor='w', pady=(10, 0))
        root.bind_all('<ButtonRelease-1>', self.stop_drive, add='+')
        root.bind('<FocusOut>', lambda e: root.after_idle(self.check_focus), add='+')
        root.bind('<Escape>', self.stop_drive)
        root.bind('<Unmap>', lambda e: self.stop_drive() if e.widget == root else None)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.tick()

    def make_speed(self, parent, label, var):
        ttk.Label(parent, text=label).pack(anchor='w')
        ttk.Entry(parent, textvariable=var, width=20).pack(fill='x', pady=(2, 7))

    def drive_speeds(self):
        try:
            linear, angular = float(self.speed.get()), float(self.yaw.get())
            if not all(math.isfinite(v) and v >= 0 for v in (linear, angular)):
                return None
            return linear, angular
        except (ValueError, tk.TclError):
            return None

    def make_group(self, book, title, name, specs):
        frame = ttk.Frame(book, padding=10)
        book.add(frame, text=title)
        frame.columnconfigure(1, weight=1)
        g = {'specs': specs, 'rows': [], 'pending': False, 'handle': None,
             'synced': False, 'message': tk.StringVar(value='Chưa kết nối controller')}
        self.groups[name] = g
        for col, text in enumerate(('Cơ cấu', 'Mục tiêu', 'Đặt', 'Thực tế')):
            ttk.Label(frame, text=text, style='Header.TLabel').grid(row=0, column=col, sticky='w', padx=4, pady=6)
        for row, (label, joint, lo, hi, unit, speed) in enumerate(specs, 1):
            var = tk.DoubleVar(value=20 if joint == 'd435_tilt_joint' else 0)
            target = tk.StringVar(value=f'{var.get():.1f} {unit}')
            actual = tk.StringVar(value='—')
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky='w', padx=4, pady=12)
            scale = ttk.Scale(frame, from_=lo, to=hi, variable=var,
                              command=lambda v, t=target, u=unit: t.set(f'{float(v):.1f} {u}'))
            scale.grid(row=row, column=1, sticky='ew', padx=5, pady=12)
            ttk.Label(frame, textvariable=target, width=12).grid(row=row, column=2, padx=4)
            ttk.Label(frame, textvariable=actual, width=12).grid(row=row, column=3, padx=4)
            g['rows'].append((var, target, actual, scale))
        buttons = ttk.Frame(frame)
        buttons.grid(row=len(specs)+1, column=0, columnspan=4, sticky='w', pady=10)
        g['sync'] = ttk.Button(buttons, text='Lấy vị trí hiện tại', command=lambda: self.sync(name))
        g['sync'].pack(side='left', padx=4)
        g['send'] = ttk.Button(buttons, text='Gửi mục tiêu', command=lambda: self.send_goal(name))
        g['send'].pack(side='left', padx=4)
        g['cancel'] = ttk.Button(buttons, text='Hủy trajectory', command=lambda: self.cancel(name))
        g['cancel'].pack(side='left', padx=4)
        ttk.Label(frame, textvariable=g['message'], wraplength=540).grid(row=len(specs)+2, column=0, columnspan=4, sticky='w', padx=4, pady=4)

    def fresh(self, group):
        now = time.monotonic()
        return all(j in self.node.joints and now - self.node.joints[j][1] < 1.0 for _, j, *_ in group['specs'])

    def sync(self, name):
        g = self.groups[name]
        if not self.fresh(g): return
        for (_, j, lo, hi, unit, _), (var, target, _, _) in zip(g['specs'], g['rows']):
            val = max(lo, min(hi, from_si(self.node.joints[j][0], unit)))
            var.set(val); target.set(f'{val:.1f} {unit}')
        g['synced'] = True
        g['message'].set('Đã đồng bộ mục tiêu theo trạng thái thực.')

    def send_goal(self, name):
        g = self.groups[name]
        client = self.node.trajectory_clients[name]
        if g['pending'] or not client.server_is_ready() or not self.fresh(g): return
        goal = FollowJointTrajectory.Goal()
        point = JointTrajectoryPoint()
        duration = 2.0
        for (_, j, lo, hi, unit, speed), (var, _, _, _) in zip(g['specs'], g['rows']):
            target = to_si(max(lo, min(hi, var.get())), unit)
            goal.trajectory.joint_names.append(j)
            point.positions.append(target)
            duration = max(duration, abs(target - self.node.joints[j][0]) / speed * 1.5)
        ms = math.ceil(duration * 1000.)
        point.time_from_start = Duration(sec=ms//1000, nanosec=(ms%1000)*1000000)
        goal.trajectory.points = [point]
        g['pending'] = True
        g['message'].set(f'Đang gửi trajectory ({ms/1000:.2f} s)…')
        try:
            client.send_goal_async(goal).add_done_callback(lambda f: self.goal_response(name, f))
        except Exception as exc:
            g['pending'] = False; g['message'].set(str(exc))

    def goal_response(self, name, future):
        g = self.groups[name]
        try:
            handle = future.result()
            if not handle.accepted:
                g['pending'] = False; g['message'].set('Controller từ chối mục tiêu.'); return
            g['handle'] = handle
            g['message'].set('Đang thực hiện trajectory…')
            handle.get_result_async().add_done_callback(lambda f: self.goal_result(name, f))
        except Exception as exc:
            g['pending'] = False; g['handle'] = None; g['message'].set(str(exc))

    def goal_result(self, name, future):
        g = self.groups[name]
        g['pending'] = False; g['handle'] = None
        try:
            result = future.result()
            g['message'].set('Hoàn thành.' if result.status == 4 and result.result.error_code == 0 else f'Kết thúc: status={result.status}, code={result.result.error_code} {result.result.error_string}')
        except Exception as exc: g['message'].set(str(exc))

    def cancel(self, name):
        g = self.groups[name]
        if g['handle'] is not None:
            g['handle'].cancel_goal_async()
            g['message'].set('Đã gửi yêu cầu hủy…')

    def relay_ready(self):
        return (any(n == 'mecanum_safe_cmd_relay' for n, ns in self.node.get_node_names_and_namespaces())
                and self.node.vel_pub.get_subscription_count() > 0
                and time.monotonic() - self.node.odom_stamp < 1.0)

    def start_drive(self, direction):
        if self.relay_ready() and self.drive_speeds() is not None:
            self.direction = direction
            self.publish_drive()

    def publish_drive(self):
        if self.direction is None: return
        if not self.relay_ready(): self.stop_drive(); return
        speeds = self.drive_speeds()
        if speeds is None:
            self.stop_drive()
            return
        linear, angular = speeds
        x, y, z = self.direction
        norm = max(1., math.hypot(x,y))
        vx, vy, wz = x*linear/norm, y*linear/norm, z*angular
        self.node.velocity(vx,vy,wz)
        self.last_drive = time.monotonic()
        self.cmd_text.set(f'Vx {vx:+.3f} | Vy {vy:+.3f} | Wz {wz:+.3f}')

    def stop_drive(self, event=None):
        was_moving = self.direction is not None
        self.direction = None
        # Explicit STOP sends zero even if not currently holding a direction.
        if (was_moving or event is None or getattr(event, 'keysym', '') == 'Escape') and rclpy.ok():
            self.node.velocity()
        self.cmd_text.set('Vx 0.000 | Vy 0.000 | Wz 0.000')

    def check_focus(self):
        if not self.closed and self.root.focus_get() is None: self.stop_drive()

    def tick(self):
        if self.closed or not rclpy.ok(): return
        for _ in range(12): rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        if self.direction is not None and now - self.last_drive >= .045: self.publish_drive()
        if self.node.odom is not None and now - self.node.odom_stamp < 1.0:
            x,y,z = self.node.odom
            self.odom_text.set(f'Vx {x:+.3f} | Vy {y:+.3f} | Wz {z:+.3f}')
        else: self.odom_text.set('Không có odometry mới')
        self.drive_status.set('Nhập vận tốc hữu hạn, không âm.' if self.drive_speeds() is None else ('Relay + odometry: sẵn sàng' if self.relay_ready() else 'Đế chưa sẵn sàng: kiểm tra relay và /odom'))
        for name, g in self.groups.items():
            ready = self.node.trajectory_clients[name].server_is_ready() and self.fresh(g)
            if ready and not g['synced']: self.sync(name)
            if not ready and not g['pending']:
                g['synced'] = False; g['message'].set('Chưa có controller hoặc phản hồi joint mới.')
            enabled = ready and not g['pending']
            for (_, j, _, _, unit, _), (_, _, actual, scale) in zip(g['specs'], g['rows']):
                item = self.node.joints.get(j)
                actual.set(f'{from_si(item[0],unit):.1f} {unit}' if item and now-item[1]<1.0 else '—')
                scale.configure(state='normal' if enabled else 'disabled')
            for b in ('sync','send'): g[b].configure(state='normal' if enabled else 'disabled')
            g['cancel'].configure(state='normal' if g['handle'] is not None else 'disabled')
        self.root.after(25, self.tick)

    def close(self):
        if self.closed: return
        self.stop_drive()
        for name in self.groups: self.cancel(name)
        self.closed = True
        self.root.destroy()


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '34':
        raise SystemExit('Simulation only: export ROS_DOMAIN_ID=34')
    rclpy.init()
    node = RobotNode()
    try:
        root = tk.Tk()
        app = Console(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): node.velocity()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
