# Mecanum Robot

A four-wheel Mecanum mobile robot developed with ROS 2 Humble.

## Features

- Four-wheel Mecanum drive
- ROS 2 communication
- Gazebo Classic simulation
- RViz2 visualization
- RPLIDAR C1 integration
- OpenCR motor control and encoder feedback
- IMU and odometry
- Navigation with Nav2

## Project Structure

```text
mecanum_robot_ws/
├── src/
│   ├── mecanum_robot_viz/
│   ├── mecanum_visual_animator/
│   ├── mecanum_simulation/
│   ├── mecanum_driver_bridge/
│   └── mecanum_bringup/
├── firmware/
├── hardware/
├── scripts/
├── tools/
├── tests/
├── docs/
└── README.md
```

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- RViz2
- Python 3

## Build

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run Simulation

```bash
source scripts/setup/sim_env.sh
ros2 launch mecanum_simulation simulation.launch.py
```

## Architecture

The robot uses an onboard Mini PC for hardware communication,
localization, navigation, and sensor processing.

Gazebo and RViz2 are available for simulation and visualization.

## Safety

The simulation is isolated from the physical robot using ROS_DOMAIN_ID=31.

The real robot uses ROS_DOMAIN_ID=30.

## AWS Hospital World integration

See [HOSPITAL_INTEGRATION.md](HOSPITAL_INTEGRATION.md) for `hospital.launch.py`, imported assets, isolation and test commands.
# nurse-robot
