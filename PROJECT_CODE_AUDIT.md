# Project inspection and Gazebo Hospital integration audit

**Source inspected:** Uploaded `mecanum_robot_ws.zip` (586 stored files including generated `build/`, `install/`, `log/` artifacts, multiple historical URDFs and .dae meshes). Source-tree code and configuration were enumerated; critical launch/URDF/plugin/data flows were inspected and integrated. This audit is **not** a claim that every historical backup is the active runtime. A filename is not evidence of activation.

## Source packages and responsibility

- `mecanum_bringup`: 15 files (excluding Python caches).
- `mecanum_driver_bridge`: 13 files (excluding Python caches).
- `mecanum_robot_viz`: 65 files (excluding Python caches).
- `mecanum_simulation`: 10 files (excluding Python caches).
- `mecanum_visual_animator`: 6 files (excluding Python caches).

- `mecanum_robot_viz`: active Gazebo & RViz URDF versions, meshes, visualization launches. Many old URDF variants are experimental/backup; **active simulation uses** `mecanum_robot_gazebo_scan_measured_imu_data.urdf` for spawn and `mecanum_robot_rviz_sim.urdf` for robot_state_publisher.
- `mecanum_visual_animator`: Gazebo C++ ModelPlugin `libmecanum_visual_animator.so` subscribes commanded velocity and animates wheel visuals/joint states. It is not the true physics contact controller.
- `mecanum_simulation`: `world_base.launch.py` launches Gazebo Classic, state publisher, spawn, safe relay, optionally RViz. `corridor.launch.py` and `khuc.launch.py` select existing two worlds, `simulation.launch.py` is older standalone default. New `hospital.launch.py` chooses AWS hospital with optional import.
- `mecanum_driver_bridge`: OpenCR serial bridge for real robot, odom/IMU/LaserScan/joint state and bridge launch; scan pillar filter is separate. Not to be activated in simulation.
- `mecanum_bringup`: real robot bringup, optional LiDAR, EKF, joystick / saved waypoint scripts. Not modified by hospital integration.
- `firmware/opencr/opencr_new`: Arduino/OpenCR C++ modules for motor, encoder, IMU, LDS, serial protocol; not modified.
- `scripts/setup/sim_env.sh`: provides sim-only ROS_DOMAIN_ID=31, ROS_LOCALHOST_ONLY=1 and Gazebo visual animator library path.

## Verified active Gazebo URDF data path

```
Nav2 /cmd_vel -> mecanum_safe_cmd_relay.py -> /cmd_vel_gazebo
  -> libgazebo_ros_planar_move.so -> Gazebo robot pose, /odom, odom->base_link
  -> libmecanum_visual_animator.so -> animated wheels

Gazebo LaserScan sensor -> /scan         (10Hz, 360 rays, 0.12..12m)
Gazebo IMU sensor       -> /imu/data     (50Hz)
Gazebo simulated clock  -> /clock
robot_state_publisher   -> robot TF from mecanum_robot_rviz_sim.urdf
```

Physical `planar_move` plugin updates a planar model. It should not be treated as verified mecanum wheel friction / dynamics.

## What has been changed

1. Extended `mecanum_simulation/launch/world_base.launch.py` with configurable `x,y,z,yaw`, `spawn_robot`, and `use_relay` while preserving previous defaults and safety domain checks.
2. Added `mecanum_simulation/launch/hospital.launch.py` selecting either bundled `worlds/hospital.world` (after import) or local downloaded `~/Downloads/d_hospital_world/worlds/hospital.world` and setting `GAZEBO_MODEL_PATH` to relevant model locations.
3. Added `scripts/simulation/import_hospital_assets.py` for importing the world and symlinking (or optionally copying) the hospital model folders **from the user's local AWS checkout** into the workspace.
4. Added `HOSPITAL_INTEGRATION.md` with exact execution commands and limits.
5. No modifications to real robot bringup, firmware, active robot URDFs, or existing corridor/khuc worlds.

## Known missing pieces / follow-up

- The uploaded ZIP **does not contain** the AWS hospital world or the externally downloaded Fuel model assets. Complete them from the already available checkout before claiming a self-contained hospital ZIP.
- There is no RGB camera in the chosen active Gazebo URDF; no `/camera/image_raw` expected until camera sensor/plugin is added.
- No live random pedestrians, nurse pushing cart, or emergency bed event manager is implemented by these launch changes.
- `hospital.world` may have reception-area obstacles at (0,0); user must choose a confirmed free spawn pose via scene inspection. Launch can preview only by setting `spawn_robot:=false`.
- Simulation resource paths must be verified in the user's own built workspace (`colcon build`); ROS 2/Gazebo runtime is not installed in the offline artifact creation environment.

## Source file inventory (runtime sources / configs)

- `HOSPITAL_INTEGRATION.md` (4493 bytes)
- `README.md` (1354 bytes)
- `firmware/opencr/opencr_new/Dynamixel2Arduino.h` (18725 bytes)
- `firmware/opencr/opencr_new/config.h` (1799 bytes)
- `firmware/opencr/opencr_new/imu_driver.cpp` (2568 bytes)
- `firmware/opencr/opencr_new/imu_driver.h` (442 bytes)
- `firmware/opencr/opencr_new/lds.cpp` (2961 bytes)
- `firmware/opencr/opencr_new/lds.h` (595 bytes)
- `firmware/opencr/opencr_new/lds_driver.cpp` (3666 bytes)
- `firmware/opencr/opencr_new/lds_driver.h` (700 bytes)
- `firmware/opencr/opencr_new/mecanum_driver.cpp` (7604 bytes)
- `firmware/opencr/opencr_new/mecanum_driver.h` (921 bytes)
- `firmware/opencr/opencr_new/opencr_new.ino` (1467 bytes)
- `firmware/opencr/opencr_new/ros2_bridge.cpp` (2513 bytes)
- `firmware/opencr/opencr_new/ros2_bridge.h` (616 bytes)
- `scripts/setup/sim_env.sh` (794 bytes)
- `scripts/simulation/import_hospital_assets.py` (3205 bytes)
- `scripts/simulation/mecanum_rviz_joint_states.py` (3081 bytes)
- `scripts/simulation/mecanum_safe_cmd_relay.py` (1625 bytes)
- `src/mecanum_bringup/CMakeLists.txt` (615 bytes)
- `src/mecanum_bringup/config/ekf_new.yaml` (1027 bytes)
- `src/mecanum_bringup/config/joy_teleop.yaml` (480 bytes)
- `src/mecanum_bringup/launch/real_robot.launch.py` (5784 bytes)
- `src/mecanum_bringup/launch/real_robot_new.launch.py` (5158 bytes)
- `src/mecanum_bringup/launch/real_robot_slam.launch.py` (888 bytes)
- `src/mecanum_bringup/package.xml` (734 bytes)
- `src/mecanum_bringup/scripts/waypoint_recorder.py` (6046 bytes)
- `src/mecanum_bringup/scripts/waypoint_runner.py` (7923 bytes)
- `src/mecanum_driver_bridge/launch/serial_bridge.launch.py` (1975 bytes)
- `src/mecanum_driver_bridge/mecanum_driver_bridge/__init__.py` (0 bytes)
- `src/mecanum_driver_bridge/mecanum_driver_bridge/scan_pillar_filter.py` (6926 bytes)
- `src/mecanum_driver_bridge/mecanum_driver_bridge/serial_bridge_node.py` (17079 bytes)
- `src/mecanum_driver_bridge/package.xml` (953 bytes)
- `src/mecanum_driver_bridge/setup.cfg` (111 bytes)
- `src/mecanum_driver_bridge/setup.py` (930 bytes)
- `src/mecanum_driver_bridge/test/test_copyright.py` (962 bytes)
- `src/mecanum_driver_bridge/test/test_flake8.py` (884 bytes)
- `src/mecanum_driver_bridge/test/test_pep257.py` (803 bytes)
- `src/mecanum_robot_viz/CMakeLists.txt` (195 bytes)
- `src/mecanum_robot_viz/config/mecanum_idle_hold.yaml` (60 bytes)
- `src/mecanum_robot_viz/config/mecanum_pid_brake.yaml` (369 bytes)
- `src/mecanum_robot_viz/config/mecanum_visual_wheels.yaml` (382 bytes)
- `src/mecanum_robot_viz/launch/mecanum_gazebo_corridor_new.launch.py` (3893 bytes)
- `src/mecanum_robot_viz/launch/view.launch.py` (895 bytes)
- `src/mecanum_robot_viz/launch/view_motion.launch.py` (869 bytes)
- `src/mecanum_robot_viz/package.xml` (573 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot.urdf` (5151 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_2floors_lidar.urdf` (6142 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_2floors_lidar_fixed.urdf` (6129 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_axis_test.urdf` (5245 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_axis_fix.urdf` (5275 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_base_rotation_20261108_125414.urdf` (5151 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_blue_fix.urdf` (5275 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_frame_fix.urdf` (5091 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_green_axis_20261108_115225.urdf` (5275 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_before_mesh_fix.urdf` (5021 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_blue_axis.urdf` (5151 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_centered.urdf` (5091 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_direct_mesh_test.urdf` (6130 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo.urdf` (6099 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_damped.urdf` (6670 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_direct_velocity.urdf` (7935 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_idle_hold.urdf` (7935 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_kinematic.urdf` (11077 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_locked_final.urdf` (6466 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_locked_test.urdf` (6466 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_motion_scan.urdf` (9799 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_motion_test.urdf` (8490 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_physics.urdf` (6451 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_pid_brake.urdf` (8643 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_real_visual.urdf` (10742 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_safe_body.urdf` (7092 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_measured.urdf` (9861 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_measured_imu.urdf` (10066 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_measured_imu_data.urdf` (10648 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_top_fixed.urdf` (9830 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_stable.urdf` (6678 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_visual_safe.urdf` (8488 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_wheel_corrected.urdf` (6721 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_green_axis.urdf` (5275 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_lidar_aligned.urdf` (6138 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_lidar_centered.urdf` (6138 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_lidar_test.urdf` (6142 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_ros_frame.urdf` (5275 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_mirror_test.urdf` (6413 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_real_visual.urdf` (6417 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_sim.urdf` (6323 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_wheels.urdf` (5940 bytes)
- `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_wheels_imu.urdf` (6921 bytes)
- `src/mecanum_robot_viz/urdf/robot_real.urdf` (34 bytes)
- `src/mecanum_robot_viz/urdf/robot_sim_gazebo.urdf` (48 bytes)
- `src/mecanum_robot_viz/urdf/robot_sim_rviz.urdf` (27 bytes)
- `src/mecanum_simulation/CMakeLists.txt` (279 bytes)
- `src/mecanum_simulation/launch/corridor.launch.py` (1065 bytes)
- `src/mecanum_simulation/launch/hospital.launch.py` (3557 bytes)
- `src/mecanum_simulation/launch/khuc.launch.py` (1043 bytes)
- `src/mecanum_simulation/launch/simulation.launch.py` (3753 bytes)
- `src/mecanum_simulation/launch/world_base.launch.py` (5108 bytes)
- `src/mecanum_simulation/package.xml` (682 bytes)
- `src/mecanum_simulation/scripts/mecanum_safe_cmd_relay.py` (1625 bytes)
- `src/mecanum_simulation/worlds/khuc.world` (95961 bytes)
- `src/mecanum_simulation/worlds/my_map_corridor.world` (95961 bytes)
- `src/mecanum_visual_animator/CMakeLists.txt` (739 bytes)
- `src/mecanum_visual_animator/package.xml` (559 bytes)
- `src/mecanum_visual_animator/src/mecanum_visual_animator.cpp` (6602 bytes)
