from setuptools import find_packages, setup

package_name = 'mecanum_driver_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/serial_bridge.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='dungphung',
    maintainer_email='you@example.com',
    description='Serial bridge giua ROS2 va OpenCR firmware cho robot mecanum',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge_node = mecanum_driver_bridge.serial_bridge_node:main',
'scan_pillar_filter = mecanum_driver_bridge.scan_pillar_filter:main',
        ],
    },
)
