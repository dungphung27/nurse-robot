import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('mecanum_description')
    pkg_rplidar = get_package_share_directory('rplidar_ros')
    model_path = os.path.join(pkg_description, 'urdf', 'mecanum_robot.urdf.xacro')

    port_arg = DeclareLaunchArgument(
        'port', default_value='/dev/ttyACM0',
        description='Serial port ket noi OpenCR')
    baud_arg = DeclareLaunchArgument(
        'baud', default_value='115200',
        description='Baudrate Serial OpenCR')
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Co mo RViz hay khong')
    use_rplidar_arg = DeclareLaunchArgument(
        'use_rplidar', default_value='true',
        description='Co chay RPLidar (USB rieng) hay khong')
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port', default_value='/dev/ttyUSB0',
        description='Serial port cua RPLidar (KHAC voi port OpenCR)')

    ekf_config_arg = DeclareLaunchArgument(
        'ekf_config', default_value='/home/robot/ekf.yaml',
        description='Duong dan file tham so cua robot_localization ekf_node')
    use_ekf_arg = DeclareLaunchArgument(
        'use_ekf', default_value='true',
        description='Co chay EKF (loc odom+IMU) hay khong')

    robot_description = ParameterValue(
        Command(['xacro ', model_path]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    serial_bridge_node = Node(
        package='mecanum_driver_bridge',
        executable='serial_bridge_node',
        name='serial_bridge',
        output='screen',
        parameters=[{
            'rotation_correction_factor': 1.0227,
            'port': LaunchConfiguration('port'),
            'baud': LaunchConfiguration('baud'),
            # LiDAR that la RPLIDAR C1 (node rplidar_ros), KHONG phai tu
            # firmware OpenCR -> khong loc gi o day, de scan_pillar_filter lo.
            'blocked_ranges': '',
        }]
    )

    # robot_localization EKF: loc /odom (wheel) + /imu/data -> /odometry/filtered
    # va publish TF odom -> base_footprint. serial_bridge_node dat publish_tf
    # mac dinh False de tranh 2 node cung phat TF (loi da gap truoc day).
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[LaunchConfiguration('ekf_config')],
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # rplidar_c1_launch.py tao Node ben trong nen KHONG the gan
    # remappings=[...] truc tiep. SetRemap trong GroupAction ap dung
    # remap cho MOI node sinh ra trong pham vi group -> giu nguyen
    # baudrate 460800 va cac tham so khac ma launch file goc da dat.
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_rplidar, 'launch', 'rplidar_c1_launch.py')
        ),
        launch_arguments={
            'serial_port': LaunchConfiguration('lidar_port'),
            'frame_id': 'lidar',
            'inverted': 'false',
        }.items(),
    )

    rplidar_group = GroupAction(
        actions=[
            SetRemap(src='scan', dst='scan_raw'),
            rplidar_launch,
        ],
        condition=IfCondition(LaunchConfiguration('use_rplidar')),
    )

    # Loc bo cac diem LiDAR bi 4 tru nhom dinh hinh che khuat.
    #     rplidar -> /scan_raw -> scan_pillar_filter -> /scan -> SLAM/Nav2
    #
    # Cac dai index do bang thuc nghiem: cho robot QUAY TAI CHO roi thong
    # ke index nao co gia tri khong doi qua 25 vong quet. Tru gan cung vao
    # robot nen khong doi; tuong thi chay. Neu do luc robot dung yen se
    # bat nham ca tuong.
    #     tru truoc-trai : idx  76-91   d = 0.277 m
    #     tru sau-trai   : idx 307-315  d = 0.416 m
    #     tru sau-phai   : idx 405-424  d = 0.415 m
    #     tru truoc-phai : idx 632-655  d = 0.277 m
    #
    # max_block_distance 0.60: chi chan diem GAN. Neu sau nay doi LiDAR
    # hoac do phan giai, cac dai index se tro sai cho -- nhung o do vat
    # can that thuong xa hon 0.6 m nen van duoc giu, robot khong bi mu.
    scan_filter_node = Node(
        package='mecanum_driver_bridge',
        executable='scan_pillar_filter',
        name='scan_pillar_filter',
        output='screen',
        parameters=[{
            'input_topic': 'scan_raw',
            'output_topic': 'scan',
            'blocked_ranges': '76-91,307-315,405-424,632-655',
            'max_block_distance': 0.60,
            'expected_points': 720,
        }],
        condition=IfCondition(LaunchConfiguration('use_rplidar')),
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        use_rviz_arg,
        use_rplidar_arg,
        lidar_port_arg,
        ekf_config_arg,
        use_ekf_arg,
        robot_state_publisher_node,
        serial_bridge_node,
        ekf_node,
        rviz_node,
        rplidar_group,
        scan_filter_node,
    ])
