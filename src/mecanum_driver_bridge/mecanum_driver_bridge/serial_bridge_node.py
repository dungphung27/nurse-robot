#!/usr/bin/env python3
"""
serial_bridge_node.py
=======================
Cau noi Serial giua PC (ROS2) va OpenCR (Arduino), theo dung giao thuc
da co san trong file "opencr_new" (ros2_bridge.cpp / ros2_bridge.h):

  PC -> Arduino:
    V,<vx>,<vy>,<wz>\n     lenh van toc (m/s, m/s, rad/s)
    S\n                    dung khan cap

  Arduino -> PC:
    I,ax,ay,az,gx,gy,gz,roll,pitch,yaw\n         IMU, 50Hz
    O,vx,vy,wz,t1,t2,t3,t4,rpm1..4,pwm1..4\n     Odom, 25Hz
    L,r1,r2,...,r360\n                            LiDAR 360 diem, mm

Node nay:
  - Subscribe /cmd_vel (geometry_msgs/Twist) -> ghi "V,.." xuong Serial
    NGAY LAP TUC moi khi nhan duoc message moi (khong doi timer).
  - Doc Serial lien tuc qua timer rieng (khong chan luong ROS callback),
    parse tung dong theo prefix (I/O/L), dispatch sang publisher tuong ung.
  - "O,.." da co san vx,vy,wz TU FORWARD KINEMATICS TREN ARDUINO (khong
    can node nay tu tinh lai tu 4 banh) -- chi can TICH PHAN ra x,y,theta
    roi publish /odom + TF odom -> base_footprint.
  - "O,.." cung chua ticks tung banh -- doi ra radian, publish
    /joint_states de robot_state_publisher tinh dung TF cho 4
    wheel_link (thieu cai nay se khien banh xe hien "dong ve trung
    tam" tren RViz do khong co TF hop le cho khop continuous).
  - "I,.." publish sensor_msgs/Imu, tu roll/pitch/yaw doi sang quaternion.
  - "L,.." publish sensor_msgs/LaserScan, doi mm -> m, 360 mau tu 0 -> 2pi.

HIEU CHINH GOC QUAY (rotation_correction_factor):
  Da phat hien qua thuc nghiem: robot quay du 360 do thuc te nhung odom
  chi tich luy duoc ~352 do -- sai lech nay den tu sai so hinh hoc
  (WHEEL_BASE_X/Y trong firmware chua khop thuc te) va/hoac truot banh
  khi quay tai cho (dac trung cua banh mecanum). Thay vi sua firmware,
  node nay nhan them 1 he so nhan vao wz TRUOC KHI TICH PHAN ra theta,
  bu lai sai lech do. Tinh he so bang thuc nghiem:
      rotation_correction_factor = goc_thuc_te / goc_do_duoc_tu_odom
      vi du: 360 / 352 = 1.0227
  LUU Y: he so nay CHI sua odometry hien thi (TF/SLAM), KHONG sua hanh
  vi vat ly that cua robot khi nhan lenh xoay theo goc chinh xac (vd
  Nav2) -- muon sua ca 2 can dieu chinh truc tiep WHEEL_BASE_X/Y trong
  config.h cua firmware thay vi dung he so nay.

LUU Y AN TOAN: Node nay KHONG tu dong gui lenh dung (S) neu /cmd_vel
ngung duoc publish (da bo cmd_timeout theo yeu cau). Neu node dieu
khien (teleop, nav...) bi crash / dong dot ngot ma CHUA kip gui lenh
dung cuoi cung, robot se TIEP TUC CHAY voi van toc cuoi cung VO THOI
HAN cho toi khi co lenh moi.

CHAY: node nay can quyen truy cap /dev/ttyUSB0 (hoac port tuong tu).
Kiem tra port bang: ls /dev/ttyUSB* hoac ls /dev/ttyACM*
Neu bi loi Permission denied: sudo usermod -aG dialout $USER (roi logout/login lai)
"""

import math

import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, JointState
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Chuyen yaw (rad, chi xoay quanh truc Z) sang quaternion."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Chuyen roll/pitch/yaw (rad) sang quaternion day du (dung cho IMU)."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')

        # ── Tham so ────────────────────────────────────────────────
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('gyro_scale', 0.0625)
        self.declare_parameter('baud', 115200)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('laser_frame', 'lidar')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('read_rate_hz', 200.0)
        # Cac dai index bi 4 tru nhom dinh hinh che khuat.
        # Tinh tu hinh hoc URDF: lidar o (0.083, 0) xoay yaw 180 do,
        # tru o 4 goc hinh chu nhat 0.64 x 0.426.
        #   tru truoc cach lidar 0.319 m -> che +/-2.7 do
        #   tru sau   cach lidar 0.456 m -> che +/-1.9 do
        # Da cong them 1 do le moi ben cho sai so lap dat.
        # Dat chuoi rong '' de tat loc.
        self.declare_parameter('blocked_ranges', '24-31,134-142,218-226,329-336')
        self.declare_parameter('rotation_correction_factor', 1.0)
        # ^ mac dinh 1.0 (khong hieu chinh). Doi lai theo thuc nghiem,
        # vi du 1.0227 neu robot quay 360 do thuc te nhung odom chi
        # tich luy 352 do (360/352 = 1.0227). Truyen qua:
        #   --ros-args -p rotation_correction_factor:=1.0227
        self.declare_parameter('ticks_per_rev', 3960.0)  # 990 xung/vong * 4 (quadrature)
                                                            # -- KHOP VOI config.h firmware,
                                                            # sua lai neu firmware dung so khac
        self.declare_parameter(
            'wheel_joint_names',
            ['base_front_left_joint', 'base_front_right_joint',
             'base_rear_left_joint', 'base_rear_right_joint'])

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.laser_frame = self.get_parameter('laser_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        read_rate = self.get_parameter('read_rate_hz').value
        self.blocked = []
        _br = self.get_parameter('blocked_ranges').value.strip()
        if _br:
            for seg in _br.split(','):
                lo, hi = seg.split('-')
                self.blocked.append((int(lo), int(hi)))
        self.gyro_scale = self.get_parameter('gyro_scale').value
        self.rotation_correction_factor = self.get_parameter(
            'rotation_correction_factor').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.wheel_joint_names = self.get_parameter('wheel_joint_names').value

        # ── Mo Serial ──────────────────────────────────────────────
        try:
            self.ser = serial.Serial(port, baud, timeout=0.0)
            self.get_logger().info(f'Da mo Serial {port} @ {baud} baud')
        except serial.SerialException as e:
            self.get_logger().error(f'Khong mo duoc Serial {port}: {e}')
            raise

        self._rx_buf = ''

        # ── State cho tich phan odom (dead-reckoning tu vx,vy,wz) ────
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self._last_odom_time = None

        # ── Publishers ─────────────────────────────────────────────
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', 10)
        self.pub_joint_states = self.create_publisher(JointState, 'joint_states', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # ── Subscriber /cmd_vel ────────────────────────────────────
        self.sub_cmd_vel = self.create_subscription(
            Twist, 'cmd_vel', self._on_cmd_vel, 10)

        # ── Timer doc Serial lien tuc ──────────────────────────────
        self.create_timer(1.0 / read_rate, self._read_serial)

        self.get_logger().info(
            f'serial_bridge da san sang. rotation_correction_factor='
            f'{self.rotation_correction_factor}, '
            f'loc {sum(hi - lo + 1 for lo, hi in self.blocked)} diem LiDAR '
            f'({len(self.blocked)} dai) do tru nhom che')

    # ------------------------------------------------------------------
    # Gui lenh xuong Arduino
    # ------------------------------------------------------------------
    def _on_cmd_vel(self, msg: Twist):
        line = f'V,{msg.linear.x:.4f},{msg.linear.y:.4f},{msg.angular.z:.4f}\n'
        try:
            self.ser.write(line.encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().warn(f'Loi ghi Serial: {e}')

    # ------------------------------------------------------------------
    # Doc Serial, parse tung dong, dispatch theo prefix
    # ------------------------------------------------------------------
    def _read_serial(self):
        try:
            n = self.ser.in_waiting
        except serial.SerialException as e:
            self.get_logger().warn(f'Loi doc Serial: {e}')
            return
        if n <= 0:
            return

        try:
            data = self.ser.read(n).decode('ascii', errors='ignore')
        except serial.SerialException as e:
            self.get_logger().warn(f'Loi doc Serial: {e}')
            return

        self._rx_buf += data
        while '\n' in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split('\n', 1)
            line = line.strip('\r').strip()
            if not line:
                continue
            self._dispatch_line(line)

    def _dispatch_line(self, line: str):
        prefix = line[0] if line else ''
        try:
            if prefix == 'I':
                self._handle_imu(line)
            elif prefix == 'O':
                self._handle_odom(line)
            elif prefix == 'L':
                self._handle_scan(line)
            elif line.startswith('OK'):
                self.get_logger().debug(f'Arduino ACK: {line}')
        except (ValueError, IndexError) as e:
            self.get_logger().warn(f'Loi parse dong "{line[:40]}...": {e}')

    # ------------------------------------------------------------------
    # I,ax,ay,az,gx,gy,gz,roll,pitch,yaw
    # ------------------------------------------------------------------
    def _handle_imu(self, line: str):
        parts = line.split(',')
        if len(parts) != 10:
            return
        ax, ay, az, gx, gy, gz, roll, pitch, yaw = map(float, parts[1:])
        gx *= self.gyro_scale
        gy *= self.gyro_scale
        gz *= self.gyro_scale

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz

        msg.orientation = rpy_to_quaternion(roll, pitch, yaw)

        msg.orientation_covariance[0] = 0.01
        msg.orientation_covariance[4] = 0.01
        msg.orientation_covariance[8] = 0.02
        msg.angular_velocity_covariance[0] = 0.001
        msg.angular_velocity_covariance[4] = 0.001
        msg.angular_velocity_covariance[8] = 0.001
        msg.linear_acceleration_covariance[0] = 0.02
        msg.linear_acceleration_covariance[4] = 0.02
        msg.linear_acceleration_covariance[8] = 0.02

        self.pub_imu.publish(msg)

    # ------------------------------------------------------------------
    # O,vx,vy,wz,t1,t2,t3,t4,rpm1,rpm2,rpm3,rpm4,pwm1,pwm2,pwm3,pwm4
    # vx,vy,wz DA LA FORWARD KINEMATICS TINH SAN TREN ARDUINO -- chi
    # can TICH PHAN o day, KHONG tinh lai tu 4 banh.
    # ------------------------------------------------------------------
    def _handle_odom(self, line: str):
        parts = line.split(',')
        if len(parts) != 16:
            return

        vx = float(parts[1])
        vy = float(parts[2])
        wz = float(parts[3])
        ticks = [int(x) for x in parts[4:8]]
        ticks[2] = -ticks[2]  # DAO DAU rear_left -- encoder bi dau nguoc (xac nhan qua thuc nghiem: 3 banh tang, rear_left giam nguoc lai voi cung do lon)
        rpm   = [float(x) for x in parts[8:12]]
        pwm   = [int(x) for x in parts[12:16]]

        now = self.get_clock().now()
        if self._last_odom_time is None:
            dt = 0.0
        else:
            dt = (now - self._last_odom_time).nanoseconds / 1e9
        self._last_odom_time = now

        if dt > 0.0:
            # Ap dung he so hieu chinh goc quay TRUOC KHI tich phan --
            # bu sai lech giua goc quay thuc te va goc odom tinh duoc.
            wz_corrected = wz * self.rotation_correction_factor

            delta_x = (vx * math.cos(self.odom_theta) -
                       vy * math.sin(self.odom_theta)) * dt
            delta_y = (vx * math.sin(self.odom_theta) +
                       vy * math.cos(self.odom_theta)) * dt
            delta_theta = wz_corrected * dt

            self.odom_x += delta_x
            self.odom_y += delta_y
            self.odom_theta = math.atan2(
                math.sin(self.odom_theta + delta_theta),
                math.cos(self.odom_theta + delta_theta))

        quat = yaw_to_quaternion(self.odom_theta)
        stamp = now.to_msg()

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = self.odom_x
        odom_msg.pose.pose.position.y = self.odom_y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation = quat

        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = vy
        odom_msg.twist.twist.angular.z = wz * self.rotation_correction_factor

        odom_msg.pose.covariance[0] = 0.02
        odom_msg.pose.covariance[7] = 0.05
        odom_msg.pose.covariance[35] = 0.05
        odom_msg.twist.covariance[0] = 0.02
        odom_msg.twist.covariance[7] = 0.05
        odom_msg.twist.covariance[35] = 0.05

        self.pub_odom.publish(odom_msg)

        # ── Publish /joint_states (goc quay tung banh, doi tu ticks) ──
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.wheel_joint_names)
        js.position = [
            (t / self.ticks_per_rev) * 2.0 * math.pi for t in ticks
        ]
        self.pub_joint_states.publish(js)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.odom_x
            t.transform.translation.y = self.odom_y
            t.transform.translation.z = 0.0
            t.transform.rotation = quat
            self.tf_broadcaster.sendTransform(t)

    # ------------------------------------------------------------------
    # L,r1,r2,...,r360   (mm, tu goc 0 -> 2pi, 360 mau)
    # ------------------------------------------------------------------
    def _handle_scan(self, line: str):
        parts = line.split(',')
        ranges_raw = parts[1:]
        n = len(ranges_raw)
        if n == 0:
            return

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.laser_frame

        msg.angle_min = 0.0
        msg.angle_max = 2.0 * math.pi
        msg.angle_increment = (2.0 * math.pi) / n
        msg.time_increment = 0.0
        msg.scan_time = 0.0
        msg.range_min = 0.12
        msg.range_max = 3.5

        ranges = []
        for i, r in enumerate(ranges_raw):
            try:
                val_m = float(r) / 1000.0
            except ValueError:
                val_m = 0.0
            # inf = "khong do duoc" -> SLAM bo qua han.
            # KHONG dung 0.0 vi no co the bi hieu la vat can sat mat.
            if val_m <= 0.0 or any(lo <= i <= hi for lo, hi in self.blocked):
                ranges.append(float('inf'))
            else:
                ranges.append(val_m)

        msg.ranges = ranges
        self.pub_scan.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except (serial.SerialException, KeyboardInterrupt):
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
