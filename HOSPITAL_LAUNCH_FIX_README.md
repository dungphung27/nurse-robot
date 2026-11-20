# Hospital World launch v2 — ROS 2 Humble / Gazebo Classic 11

## What is changed

- `hospital.launch.py` **includes** `world_base.launch.py`, the same launcher used by corridor / khuc.
- `world_base.launch.py` starts Gazebo Classic, `robot_state_publisher`, `spawn_entity.py`, Safe Command Relay and optional RViz2. The launch automatically handles the manual spawn / relay commands.
- Hospital default initial pose: `x:=0.0 y:=2.0 z:=0.25 yaw:=0.0` (tested by user on their machine).
- Hospital spawn delayed 5 sec and service wait timeout extended to 120 sec. Override with `spawn_delay:=0.0 spawn_timeout:=180.0` if needed.
- `mecanum_safe_cmd_relay.py`: only changes shutdown handling to `rclpy.try_shutdown()` and catches ExternalShutdownException. Does not modify control behavior.
- Both copies of the relay (ROS package and workspace helper) have the fix.
- Uses the AWS Hospital World already under `~/Downloads/d_hospital_world` and optionally the imported `hospital.world` in the package.
- `ROS_DOMAIN_ID=31`, `ROS_LOCALHOST_ONLY=1` are still required via `scripts/setup/sim_env.sh`.

## Install patch

```bash
cd ~/Projects/mecanum_robot_ws
mkdir -p ~/mecanum_hospital_backup_v2
cp -a src/mecanum_simulation/launch/world_base.launch.py \
      src/mecanum_simulation/launch/hospital.launch.py \
      src/mecanum_simulation/scripts/mecanum_safe_cmd_relay.py \
      ~/mecanum_hospital_backup_v2/
# From the directory containing the downloaded patch ZIP:
unzip -o ~/Downloads/mecanum_hospital_launch_fix_v2.zip -d .
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mecanum_simulation
source scripts/setup/sim_env.sh
```

## Start all components with a SINGLE launch

Close earlier Gazebo instances and any manual spawn/relay sessions, then:

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
ros2 launch mecanum_simulation hospital.launch.py \
  spawn_robot:=true use_relay:=true rviz:=true \
  x:=0 y:=2 z:=0.25 yaw:=0
```

The launch **already executes** equivalent of:

```bash
ros2 run gazebo_ros spawn_entity.py -entity mecanum_robot -file <prepared Gazebo URDF> -x 0 -y 2 -z 0.25
python3 <installed mecanum_simulation>/scripts/mecanum_safe_cmd_relay.py
```

Do NOT launch those two commands a second time.

## Verify

```bash
ros2 node list | sort
ros2 service list | grep /spawn_entity
ros2 topic list | grep -E '^/(scan|imu/data|odom|cmd_vel|cmd_vel_gazebo|clock)$'
ros2 topic info /cmd_vel_gazebo -v
ros2 topic echo /scan --once
ros2 topic echo /odom --once
```

`spawn_entity.py` is an *ephemeral* ROS node: it exits after successful spawning; it may not appear in `ros2 node list` later. Gazebo plugins are not necessarily separate ROS nodes. Nav2 is NOT started by this launch.

## Notes

- `~/mecanum_safe_cmd_relay.py` is an old separate file, **not** the one used by this launch; no changes are made to that home copy. You can optionally back it up and copy the updated package script over it if you still use it manually.
- Do not run `spawn_robot:=false` or `use_relay:=false` if you expect automatic spawn/relay.
- This patch doesn't add a camera, pedestrians or Nav2.
- If you cannot find the hospital models, check `~/Downloads/d_hospital_world/models` and `fuel_models`.
