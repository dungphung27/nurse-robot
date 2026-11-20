from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        'port', default_value='/dev/ttyACM0',
        description='Serial port ket noi voi OpenCR')
    baud_arg = DeclareLaunchArgument(
        'baud', default_value='115200',
        description='Baudrate Serial')

    serial_bridge_node = Node(
        package='mecanum_driver_bridge',
        executable='serial_bridge_node',
        name='serial_bridge',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baud': LaunchConfiguration('baud'),
        }],
        # Doi /scan -> /scan_raw de node loc dung giua duong du lieu:
        #     serial_bridge -> /scan_raw -> scan_pillar_filter -> /scan
        remappings=[('scan', 'scan_raw')],
    )

    # Loc bo cac diem bi 4 tru nhom dinh hinh che khuat.
    # Cac dai index do bang thuc nghiem: cho robot QUAY TAI CHO roi thong ke
    # index nao co gia tri khong doi qua nhieu vong quet (tru gan cung vao
    # robot nen khong doi; tuong thi chay).
    #     tru truoc-trai : idx  78-89   d = 0.277 m
    #     tru sau-trai   : idx 309-313  d = 0.416 m
    #     tru sau-phai   : idx 412-417  d = 0.415 m
    #     tru truoc-phai : idx 639-648  d = 0.277 m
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
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        serial_bridge_node,
        scan_filter_node,
    ])
