# AWS Hospital World + Mecanum ROS 2 Humble / Gazebo Classic 11

## Existing robot architecture retained

- `mecanum_simulation/launch/world_base.launch.py`: Gazebo ROS Classic, robot_state_publisher, spawn Gazebo URDF, safe relay, optional RViz.
- Gazebo robot URDF: `mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_measured_imu_data.urdf`.
- RViz/TF URDF: `mecanum_robot_viz/urdf/mecanum_robot_rviz_sim.urdf`.
- Existing world launches: `corridor.launch.py`, `khuc.launch.py` (unchanged behavior; world_base now also exposes spawn parameters).
- Command pipeline: `/cmd_vel` -> safe relay -> `/cmd_vel_gazebo` -> Gazebo planar move; wheel animation is visual.
- Sensor output: `/scan` (10 Hz, 360 rays), `/imu/data` (50 Hz), `/odom` (planar move plugin).
- Safety requirement: `ROS_DOMAIN_ID=31`, `ROS_LOCALHOST_ONLY=1`.

## IMPORTANT: Hospital 3D files

This updated ZIP does NOT include the external AWS `models/`, `fuel_models/`, `hospital.world` binaries: they are in your local `~/Downloads/d_hospital_world` checkout, not in the supplied ZIP. The launch can use that existing checkout directly; an import utility can vendor them into the workspace. The launch is usable without running the importer if the checkout has the complete files.

## 1. Apply the project

Recommended: extract updated ZIP separately and compare with your actual `~/Projects/mecanum_robot_ws`, or copy the patch from `hospital_integration_patch/` into your project. Never overwrite active real robot config/firmware without reviewing changes.

## 2. Optional: import hospital files into your workspace

```bash
cd ~/Projects/mecanum_robot_ws
python3 scripts/simulation/import_hospital_assets.py \
  --source "$HOME/Downloads/d_hospital_world" \
  --workspace "$HOME/Projects/mecanum_robot_ws"
```

By default, this copies the **world** and creates model **symlinks** (saves disk; still depends on `~/Downloads/d_hospital_world`). To make all referenced assets local, use `--copy` on a clean destination instead (do not run after symlink import without clearing the links). Do not delete the original repository while symlinks are in use.

## 3. Build

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mecanum_simulation mecanum_robot_viz mecanum_visual_animator
source scripts/setup/sim_env.sh
```

## 4. Preview hospital only (recommended before spawn)

```bash
ros2 launch mecanum_simulation hospital.launch.py spawn_robot:=false rviz:=false use_relay:=false
```

This should open the AWS hospital, assuming you have populated `~/Downloads/d_hospital_world/models` and `fuel_models` as in the successful prior setup.

## 5. Pick a clear floor spawn point

The AWS hospital has a large central reception desk: **DO NOT spawn at (0,0) without checking collision**. Use Gazebo GUI's World tab to inspect a clear corridor `pose`. Example placeholder command below requires substituting `X Y` by actual free positions from the scene, not guaranteed safe defaults:

```bash
ros2 launch mecanum_simulation hospital.launch.py \
  x:=X y:=Y z:=0.25 yaw:=0.0 rviz:=true
```

The launch starts **Gazebo + robot_state_publisher + spawn robot + safe relay + optional RViz**. Do not run a second standalone safe relay or another robot spawn. `use_relay:=false` disables the integrated relay if you already run your own. If you omit `hospital_source`, it uses `~/Downloads/d_hospital_world`.

## 6. Verify topics

```bash
ros2 topic list | grep -E '^/(clock|scan|imu/data|odom|cmd_vel|cmd_vel_gazebo)$'
ros2 topic echo /clock --once
ros2 topic hz /scan
ros2 topic echo /odom --once
```

No RGB camera was found in the active Gazebo URDF, so this integration does not pretend that `/camera/image_raw` is already available. A camera plugin must be added as a separate next step before SegFormer / Depth Anything.

## 7. Check files

```bash
ros2 pkg prefix mecanum_simulation
ls $(ros2 pkg prefix mecanum_simulation)/share/mecanum_simulation/launch/hospital.launch.py
```

## Known limits

- This adds the **original AWS hospital**, not a custom eight-room Vietnamese hospital yet.
- It does NOT add random-moving pedestrians or nurse/cart behavior; those need a separate scenario manager and tested collision-equipped dynamic models.
- The existing `libgazebo_ros_planar_move.so` is kinematic: do not use it to claim verified mecanum wheel-ground dynamics.
- The collision / exact spawn coordinates of the AWS world are not bundled or verified here.
