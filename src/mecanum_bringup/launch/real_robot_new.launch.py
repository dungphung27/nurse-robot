"""Bringup robot Mecanum thật (ROS 2 Humble), không SLAM, không lọc scan.

Mặc định dùng phần cứng thật. Khi chỉ cấp nguồn cho Mini PC:
  ros2 launch /home/robot/ros2_ws/src/mecanum_bringup/launch/real_robot_new.launch.py \
    use_bridge:=false use_rplidar:=false use_ekf:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Chỉ sử dụng những file đã được kiểm tra trên Mini PC.
    urdf = (
        Path(get_package_share_directory('mecanum_robot_viz'))
        / 'urdf' / 'mecanum_robot_rviz_wheels_imu.urdf'
    )
    ekf_config = Path('/home/robot/ros2_ws/src/mecanum_bringup/config/ekf_new.yaml')
    lidar_launch = (
        Path(get_package_share_directory('rplidar_ros'))
        / 'launch' / 'rplidar_c1_launch.py'
    )

    if not urdf.is_file():
        raise FileNotFoundError(f'Khong tim thay URDF: {urdf}')

    use_bridge = LaunchConfiguration('use_bridge')
    use_rplidar = LaunchConfiguration('use_rplidar')
    use_ekf = LaunchConfiguration('use_ekf')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_bridge', default_value='true'),
        DeclareLaunchArgument('use_rplidar', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        # Mặc định không nhận /cmd_vel để tránh khởi động động cơ ngoài ý muốn.
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel_test_disabled'),

        # URDF + /tf + /tf_static. Chỉ chạy 1 robot_state_publisher.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': urdf.read_text(encoding='utf-8'),
                'use_sim_time': False,
            }],
        ),

        # Chỉ hiển thị góc bánh giả khi không sử dụng OpenCR.
        # Không bao giờ chạy song song với joint_states từ Serial Bridge.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            condition=UnlessCondition(use_bridge),
        ),

        # OpenCR: IMU, odometry, 4 encoder và đầu vào điều khiển.
        Node(
            package='mecanum_driver_bridge',
            executable='serial_bridge_node',
            name='serial_bridge',
            output='screen',
            condition=IfCondition(use_bridge),
            respawn=True,
            respawn_delay=5.0,
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': 115200,
                'odom_frame': 'odom',
                'base_frame': 'odom_base_link',
                'imu_frame': 'imu_link',
                'laser_frame': 'lidar_scan_frame',
                'publish_tf': ParameterValue(
                    PythonExpression([
                        "'", use_ekf,
                        "'.strip().lower() == 'false'"
                    ]),
                    value_type=bool,
                ),  # TF odom -> base_link thuộc EKF.
                'rotation_correction_factor': 1.0,
                'ticks_per_rev': 3960.0,
                'wheel_joint_names': [
                    'Joint002',  # front left
                    'Joint006',  # front right
                    'Joint003',  # rear left
                    'Joint005',  # rear right
                ],
            }],
            remappings=[
                ('cmd_vel', LaunchConfiguration('cmd_vel_topic')),
                ('scan', '/scan_from_opencr_unused'),
            ],
        ),

        # LiDAR C1 thật, đọc trực tiếp /scan (không scan_pillar_filter).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lidar_launch)),
            condition=IfCondition(use_rplidar),
            launch_arguments={
                'serial_port': LaunchConfiguration('lidar_port'),
                'frame_id': 'lidar_scan_frame',
                'inverted': 'false',
            }.items(),
        ),

        # EKF phát /odometry/filtered và TF odom -> base_link.
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            condition=IfCondition(use_ekf),
            parameters=[str(ekf_config), {'use_sim_time': False}],
        ),

    ])
