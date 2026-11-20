# Nurse Robot — Robot di động Mecanum 4 bánh (ROS 2 Humble)

> **Tài liệu bắt đầu từ số 0** · Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 · RViz2  
> Repository: <https://github.com/dungphung27/nurse-robot>  
> Cập nhật tài liệu: 20/11/2026. Nội dung được đối chiếu với mã nguồn trên nhánh `main` tại thời điểm kiểm tra; việc chạy trên một máy mới vẫn phải được xác nhận bằng các bước kiểm tra ở dưới.

## 0. Đọc trước khi bắt đầu: có HAI hệ thống khác nhau

Dự án có **một robot thật** (Mini PC + OpenCR + động cơ + encoder + IMU + RPLIDAR C1) và **một robot mô phỏng** (Gazebo Classic + RViz2) dùng chung một repository nhưng **không dùng chung cấu hình ROS khi đang chạy**.

| | **Mô phỏng trên PC** | **Robot thật trên Mini PC** |
|---|---|---|
| `ROS_DOMAIN_ID` | **31** | **30** |
| `ROS_LOCALHOST_ONLY` | **1** | **0** (nếu cần giao tiếp với PC qua mạng) |
| `use_sim_time` | **true** — lấy thời gian từ `/clock` | **false** — thời gian thực |
| Nguồn vận tốc / odometry | Gazebo Planar Move | OpenCR → Serial Bridge → EKF |
| Nguồn `/scan` | LiDAR ray sensor trong Gazebo | Driver RPLIDAR C1 thực |
| `robot_state_publisher` | URDF mô phỏng | URDF robot thật |
| Có thể chạy ngay sau khi clone? | Có thể, nếu đã cài đầy đủ môi trường/phụ thuộc và model | **Không.** Cần phần cứng, firmware, quyền Serial, cấu hình driver và kiểm tra an toàn |

> ⚠️ **Không chạy bridge phần cứng, launch robot thật hoặc thử lệnh vận tốc thật trong môi trường mô phỏng.** Không dùng Domain 31 để điều khiển robot thật. Dự án hiện chưa chứng minh có watchdog vận tốc độc lập trên OpenCR; cần kiểm tra và bổ sung cơ chế dừng an toàn trước khi chạy động cơ.

### Phạm vi đã hiện thực

- Mô phỏng robot Mecanum, khung hai tầng, bốn bánh, LiDAR và IMU trong **Gazebo Classic 11**.
- Tích hợp **RViz2**, TF, `/odom`, `/joint_states`, `/scan`, `/imu/data`.
- Ba World: **hành lang**, **khúc**, **bệnh viện** (AWS Hospital World).
- Bridge ROS 2 ↔ OpenCR, thuật toán điều khiển động cơ và đọc encoder cho robot thật.
- EKF kết hợp vận tốc wheel odometry và tốc độ quay IMU trên robot thật.

**Phân biệt giới hạn:** plugin `gazebo_ros_planar_move` dịch chuyển thân robot trên mặt phẳng. Bánh Mecanum được quay để *hiển thị*, không phải mô phỏng đầy đủ lực ma sát/con lăn. Các chức năng Nav2/SLAM có liên quan đến robot thật, nhưng repository này **chưa cung cấp một quy trình Nav2 hoàn chỉnh, sẵn chạy trên máy mới**. Không nên coi Nav2 là thành phần tự động được khởi chạy bởi ba World.

---

## 1. Cấu trúc dự án

```text
nurse-robot/                           # Thư mục Git có thể đặt tên mecanum_robot_ws
├── src/                                # ROS 2 packages (colcon)
│   ├── mecanum_robot_viz/
│   │   ├── urdf/                        # URDF robot thật & bản mô phỏng
│   │   ├── meshes/                      # DAE / STL của robot
│   │   ├── launch/                      # Launch hiển thị/đời cũ
│   │   └── package.xml
│   ├── mecanum_visual_animator/
│   │   └── src/mecanum_visual_animator.cpp
│   ├── mecanum_simulation/
│   │   ├── launch/
│   │   │   ├── world_base.launch.py    # Launch chung cho các World
│   │   │   ├── corridor.launch.py      # World hành lang
│   │   │   ├── khuc.launch.py          # World khúc
│   │   │   ├── hospital.launch.py      # World bệnh viện AWS
│   │   │   └── simulation.launch.py    # Launch legacy/mặc định, không chọn World trên
│   │   ├── worlds/
│   │   │   ├── my_map_corridor.world
│   │   │   ├── khuc.world
│   │   │   └── hospital.world
│   │   ├── models/
│   │   │   └── hospital/               # Model AWS đã được import
│   │   │       ├── ASSET_MANIFEST.json
│   │   │       ├── _licenses/
│   │   │       └── <các model: model.sdf, model.config, meshes...>
│   │   └── scripts/mecanum_safe_cmd_relay.py
│   ├── mecanum_driver_bridge/          # ROS2 ↔ OpenCR (chỉ robot thật)
│   └── mecanum_bringup/                # Launch / EKF / tiện ích robot thật
├── firmware/opencr/opencr_new/         # Arduino C++ firmware OpenCR; KHÔNG phải ROS package
├── scripts/
│   ├── setup/sim_env.sh               # Biến môi trường mô phỏng
│   └── simulation/import_hospital_assets.py
├── hardware/                           # Bản vẽ, cơ khí, điện (nếu được bổ sung)
├── config/ docs/ tools/ tests/         # Tài nguyên hỗ trợ
├── HOSPITAL_INTEGRATION.md             # Ghi chú tích hợp lịch sử (một số bước đã cũ)
├── HOSPITAL_LAUNCH_FIX_README.md       # Ghi chú patch lịch sử
├── PROJECT_CODE_AUDIT.md              # Audit trước đây
├── README.md                           # Tài liệu này
└── .gitignore
```

`build/`, `install/`, `log/` do `colcon` tạo tại máy cục bộ; **không đưa lên GitHub**. Những thư mục rỗng có thể không xuất hiện trên Git vì Git chỉ theo dõi file.

### Vai trò của năm package ROS 2

| Package | Chức năng | Chế độ |
|---|---|---|
| `mecanum_robot_viz` | URDF, mesh, cấu trúc TF robot | Cả hai; **dùng URDF khác nhau** |
| `mecanum_visual_animator` | Plugin Gazebo C++ quay visual bánh và xuất `/joint_states` | Mô phỏng |
| `mecanum_simulation` | World, Gazebo, spawn, RViz2, Safe Command Relay | Mô phỏng |
| `mecanum_driver_bridge` | Nhận/gửi Serial OpenCR, công bố IMU, odometry, encoder | Robot thật |
| `mecanum_bringup` | Khởi động node robot thật, RPLIDAR, EKF | Robot thật |

**Các URDF đang sử dụng:**

| Công việc | URDF |
|---|---|
| Gazebo spawn | `src/mecanum_robot_viz/urdf/mecanum_robot_gazebo_scan_measured_imu_data.urdf` |
| RViz2 cho **mô phỏng** | `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_sim.urdf` |
| RViz2/TF **robot thật** | `src/mecanum_robot_viz/urdf/mecanum_robot_rviz_wheels_imu.urdf` |

Các URDF này **không hoán đổi trực tiếp cho nhau**: mô phỏng dùng gốc `base_link`, các joint bánh vật lý `fixed` + visual animator; robot thật có gốc URDF `odom_base_link`, joint bánh `continuous` và hệ TF mở rộng. Những URDF tên `before_*`, `*_test` hoặc `*_old` là phiên bản thử nghiệm, **không mặc định là bản hoạt động hiện tại**.

---

## 2. Cài đặt môi trường từ Ubuntu mới

### 2.1. Hệ điều hành và ROS 2

Mục tiêu của repository là **Ubuntu 22.04 (Jammy) + ROS 2 Humble**. Nếu đang dùng Ubuntu 24.04/26.04 thì không áp dụng nguyên xi các lệnh dưới đây. Gazebo Classic 11 đã hết vòng đời hỗ trợ; dự án giữ nó để tương thích các plugin hiện có, **không** dùng `gz sim` (Gazebo đời mới) thay trực tiếp.

**Bước 1.** Cài ROS 2 Humble Desktop theo tài liệu chính thức, bao gồm thiết lập ROS 2 APT repository và locale:

<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>

**Bước 2.** Sau khi thêm ROS 2 APT repository theo hướng dẫn chính thức, chạy:

```bash
sudo apt update
sudo apt install -y \
  git build-essential cmake \
  python3-colcon-common-extensions python3-rosdep python3-serial \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-robot-localization
```

Plugin `mecanum_visual_animator` biên dịch với Gazebo Classic C++ API (`find_package(gazebo REQUIRED)`), do đó máy build phải có Gazebo development headers, thường từ `libgazebo11-dev`. Nếu thiếu:

```bash
sudo apt install libgazebo11-dev
```

Nếu APT không tìm thấy gói Gazebo Classic trên máy mới, cần kiểm tra lại nguồn APT/phân phối; không đổi dự án sang Gazebo Harmonic mà chưa port plugin.

**Bước 3.** Kiểm tra:

```bash
source /opt/ros/humble/setup.bash
ros2 --help | head
gazebo --version
colcon --help | head
```

Kỳ vọng ROS 2 Humble và Gazebo Classic 11 có thể chạy. Không cần OpenCR hoặc LiDAR thật để mô phỏng.

### 2.2. Clone repository

Đặt tên thư mục cục bộ là `mecanum_robot_ws` để dễ đối chiếu tài liệu; **tên folder cục bộ không cần trùng tên repo GitHub**.

```bash
mkdir -p ~/Projects
cd ~/Projects

git clone https://github.com/dungphung27/nurse-robot.git mecanum_robot_ws
cd mecanum_robot_ws
```

Nếu đã cấu hình SSH GitHub thì có thể dùng `git@github.com:dungphung27/nurse-robot.git` thay cho HTTPS.

### 2.3. Build **phần mô phỏng** trước

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash

colcon list
# Mong đợi thấy: mecanum_robot_viz, mecanum_visual_animator,
# mecanum_simulation, mecanum_driver_bridge, mecanum_bringup

colcon build --symlink-install --packages-select \
  mecanum_robot_viz mecanum_visual_animator mecanum_simulation

source install/setup.bash
ros2 pkg prefix mecanum_simulation
ros2 pkg prefix mecanum_visual_animator
```

Không cần khởi động các package robot thật chỉ để chạy Gazebo. Tại thời điểm kiểm tra, `mecanum_bringup/package.xml` còn tham chiếu các package legacy `mecanum_description`, `mecanum_gazebo` không có trong danh sách năm package; **tránh chạy `rosdep install` toàn bộ `src/` rồi coi mọi lỗi phụ thuộc đều là lỗi Gazebo**. Khi triển khai robot thật, cần xử lý các phụ thuộc đó riêng.

---

## 3. World bệnh viện đã được đóng gói — cách xác minh

### 3.1. Cái gì đã có trên GitHub?

Phiên bản mới chứa:

```text
src/mecanum_simulation/worlds/hospital.world
src/mecanum_simulation/models/hospital/ASSET_MANIFEST.json
src/mecanum_simulation/models/hospital/<model-name>/model.sdf
src/mecanum_simulation/models/hospital/<model-name>/model.config
src/mecanum_simulation/models/hospital/<model-name>/meshes/...
src/mecanum_simulation/models/hospital/_licenses/...
```

`ASSET_MANIFEST.json` khai báo **69 model** trực tiếp/gián tiếp được sử dụng; model của AWS/Fuel có thể có giấy phép khác nhau, cần bảo toàn thông báo và giấy phép upstream. Mã nguồn importer hiện ưu tiên **copy model thật** thay vì link đến `~/Downloads`.

### 3.2. Kiểm tra sau khi clone — KHÔNG cần tải thêm nếu đạt

```bash
cd ~/Projects/mecanum_robot_ws
python3 scripts/simulation/import_hospital_assets.py \
  --workspace "$PWD" --check
```

Kết quả thành công phải có các dòng dạng:

```text
[OK] World: .../worlds/hospital.world
[OK] ... referenced model directories are bundled ...
[OK] No symbolic links inside hospital assets
```

Kiểm tra bổ sung các mesh có mặt trong checkout (vì kiểm tra manifest/model.sdf **chưa thay thế việc chạy Gazebo thực tế**):

```bash
MODELS=src/mecanum_simulation/models/hospital
ls "$MODELS/aws_robomaker_hospital_floor_01_floor/meshes/"
find -L "$MODELS" -type l -print
```

`find -L ... -type l` không nên báo các link hỏng. Nếu file 3D thực bị thiếu, kiểm tra commit/download; đừng mặc định rằng `.world` đã chứa toàn bộ mesh.

### 3.3. Nếu thiếu model, mới import từ nguồn AWS cục bộ

Đây là **bước phục hồi tùy chọn**, không phải điều kiện bắt buộc cho một repository đã đóng gói đủ. Khi có thư mục nguồn `~/Downloads/d_hospital_world` chứa `worlds/`, `models/`, `fuel_models/`:

```bash
cd ~/Projects/mecanum_robot_ws
python3 scripts/simulation/import_hospital_assets.py \
  --source "$HOME/Downloads/d_hospital_world" \
  --workspace "$PWD"

python3 scripts/simulation/import_hospital_assets.py \
  --workspace "$PWD" --check
```

Script **không yêu cầu** thư mục Downloads tồn tại sau khi copy thành công. Chỉ dùng `--refresh-models` sau khi đã sao lưu vì tùy chọn này thay thế các thư mục model đã import.

### 3.4. Lưu ý cấu hình `GAZEBO_MODEL_PATH` hiện tại

Trong phiên bản đang kiểm tra, `hospital.launch.py` bổ sung thư mục `.../models/` vào đường dẫn Gazebo nhưng **model thực nằm ở `.../models/hospital/`**. Gazebo cần tìm trực tiếp các thư mục có `model.config` theo tên `model://...`.

Sau khi `source` môi trường mô phỏng (mục 4), **hãy chạy thêm dòng sau trong cùng Terminal trước `hospital.launch.py`**:

```bash
SIM_SHARE="$(ros2 pkg prefix --share mecanum_simulation)"
export GAZEBO_MODEL_PATH="$SIM_SHARE/models/hospital:${GAZEBO_MODEL_PATH:-}"
```

Đây là cách tương thích với mã launch hiện tại **không cần sửa code hoặc tải lại model**. Nếu sau này `hospital.launch.py` đã được sửa để thêm `pkg / 'models/hospital'` thì dòng export này có thể bỏ.

---

## 4. Cách khởi động Gazebo + RViz2: một lệnh cho từng World

### 4.1. Thiết lập môi trường mô phỏng

**Mỗi Terminal liên quan đến mô phỏng phải chạy:**

```bash
cd ~/Projects/mecanum_robot_ws
source scripts/setup/sim_env.sh
```

Script thiết lập `ROS_DOMAIN_ID=31`, `ROS_LOCALHOST_ONLY=1`, source workspace đã build, thiết lập đường dẫn plugin. Kiểm tra trước khi phát lệnh:

```bash
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
ros2 pkg prefix mecanum_simulation
```

Kỳ vọng `31`, `1`, và prefix thuộc workspace vừa clone. **Không dùng terminal đã source môi trường robot thật để chạy Gazebo.**

### 4.2. World hành lang

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
ros2 launch mecanum_simulation corridor.launch.py
```

Gazebo tải `my_map_corridor.world`, rồi `world_base.launch.py` khởi động robot Mecanum, RViz2 và Safe Command Relay.

### 4.3. World `khuc`

Đóng phiên Gazebo cũ (`Ctrl+C` ở Terminal launch), mở Terminal mới:

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
ros2 launch mecanum_simulation khuc.launch.py
```

### 4.4. World bệnh viện AWS

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh

# Cần thiết cho bố cục models/hospital/ của repository hiện tại:
SIM_SHARE="$(ros2 pkg prefix --share mecanum_simulation)"
export GAZEBO_MODEL_PATH="$SIM_SHARE/models/hospital:${GAZEBO_MODEL_PATH:-}"

ros2 launch mecanum_simulation hospital.launch.py
```

Mặc định `hospital.launch.py` dùng pose `x=0`, `y=2`, `z=0.25`, `yaw=0` và trì hoãn spawn 5 giây để World lớn có thời gian tải. Người dùng phải quan sát xem vị trí spawn có vướng vật cản không.

Nếu muốn **chỉ xem World, chưa spawn robot**:

```bash
ros2 launch mecanum_simulation hospital.launch.py \
  spawn_robot:=false rviz:=false use_relay:=false
```

Nếu muốn đổi điểm đặt robot:

```bash
ros2 launch mecanum_simulation hospital.launch.py \
  x:=1.0 y:=3.0 z:=0.25 yaw:=0.0
```

`x=1.0, y=3.0` chỉ là **ví dụ cú pháp**, không phải vị trí đã được xác nhận trống trong mọi phiên bản World. Quan sát mặt bằng trước khi sử dụng.

Đối với `hospital.launch.py`, bạn cũng có thể điều chỉnh `spawn_delay:=5.0`, `spawn_timeout:=120.0`, `rviz:=false`, `spawn_robot:=false`, `use_relay:=false`. `corridor.launch.py` và `khuc.launch.py` hiện chỉ truyền mặc định `rviz` đến launch chung; không mặc định cung cấp các argument spawn trực tiếp như Hospital wrapper.

**Không mở hai phiên World đồng thời trên cùng Gazebo master nếu chưa cấu hình tách biệt.** Không chạy thủ công `spawn_entity.py` hoặc relay lần hai, vì `world_base.launch.py` đã làm điều đó.

### 4.5. Bên trong `world_base.launch.py` có gì?

```text
corridor.launch.py / khuc.launch.py / hospital.launch.py
                          │
                          ▼
                  world_base.launch.py
                          │
             ┌────────────┼────────────┬───────────┐
             ▼            ▼            ▼           ▼
         Gazebo       spawn_entity   Safe Relay   RViz2
             │            │            │           ▲
             │            ▼            │           │
             │         Gazebo robot    │           │
             └───── /clock, sensors    │           │
                                      │           │
                       /cmd_vel ──────┤           │
                                      ▼           │
                              /cmd_vel_gazebo     │
                                      │           │
                              ┌───────┴───────┐   │
                              ▼               ▼   │
                         Planar Move   Visual Animator
                              │               │   │
                         /odom + TF      /joint_states
                              │               │   │
                              └────┬──────────┘   │
                                   ▼              │
                          robot_state_publisher ───┘
```

Plugin Visual Animator tự xuất `/joint_states`; **không chạy song song** script legacy `mecanum_rviz_joint_states.py`. Tốc độ visual bánh được tính từ vận tốc mô phỏng, không phải từ encoder thật.

---

## 5. Cách sử dụng RViz2 sau khi launch

`world_base.launch.py` tự mở RViz2 nếu `rviz:=true`. Nếu RViz2 mở trống, thêm các display thủ công:

| Display | Giá trị |
|---|---|
| Global Options → **Fixed Frame** | `odom` |
| **RobotModel** | Description Source: **Topic**, `/robot_description` |
| **TF** | Bật |
| **LaserScan** | Topic `/scan`, Reliability **Best Effort** nếu cần |
| **Odometry** | Topic `/odom` |
| **Grid** | Bật |
| **Map** | Tắt nếu chưa chạy SLAM |

Gazebo là nơi mô phỏng World, vật cản và cảm biến. RViz2 là nơi hiển thị trạng thái ROS (`TF`, `LaserScan`, `Odometry`, `RobotModel`), **không tự nạp cảnh bệnh viện như Gazebo**.

### 5.1. Kiểm tra topic mô phỏng (Terminal thứ hai)

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh

ros2 node list
ros2 topic list -t
ros2 topic hz /clock
ros2 topic hz /scan
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 topic echo /imu/data --once
ros2 run tf2_ros tf2_echo odom base_link
```

Kỳ vọng `/joint_states` chỉ có **một publisher** là plugin mô phỏng. `/clock` chạy khi physics không bị pause. Lệnh `tf2_echo` sẽ tiếp tục chạy cho đến khi nhấn `Ctrl+C`.

### 5.2. Thử điều khiển an toàn **chỉ trong Domain 31**

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
# Chỉ phát lệnh khi chắc chắn đang ở môi trường mô phỏng.
if [ "$ROS_DOMAIN_ID" = 31 ] && [ "$ROS_LOCALHOST_ONLY" = 1 ]; then
  # Tiến chậm 0.05 m/s. Nhấn Ctrl+C để dừng phát liên tục.
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.05, y: 0.0}, angular: {z: 0.0}}'
else
  echo 'Sai domain/localhost — KHONG gui lenh'
fi
```

Sau `Ctrl+C`, phát lệnh dừng:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0}, angular: {z: 0.0}}'
```

Trong mô phỏng, Safe Command Relay nhận `/cmd_vel`, giới hạn gia tốc, phát `/cmd_vel_gazebo`; nếu không nhận lệnh mới trong khoảng 0.3 giây, nó đưa mục tiêu về 0. Ngoài ra plugin bánh có giới hạn vận tốc riêng. Đây là **an toàn cho mô phỏng**, không được suy rộng sang OpenCR thật.

---

## 6. Hệ tọa độ TF: mô phỏng khác robot thật

### 6.1. TF của Gazebo + RViz2 (Domain 31)

```text
odom                       ← Planar Move phát transform động
└── base_link
    ├── Link006              ← khung thân robot
    │   ├── Link001           ← bánh 1, joint Joint002 (RViz continuous)
    │   ├── Link003           ← bánh 2, joint Joint003
    │   ├── Link004           ← bánh 3, joint Joint006
    │   ├── Link005           ← bánh 4, joint Joint005
    │   └── Link008           ← cụm LiDAR
    │       └── lidar_scan_frame
    ├── imu_link
    └── base_footprint        ← frame phụ trong RViz URDF
```

**Lưu ý:** URDF *vật lý* Gazebo có bốn wheel joint `fixed`, còn URDF dùng cho `robot_state_publisher` có bốn wheel joint `continuous`. Plugin Gazebo làm quay **mesh** các bánh và xuất góc bánh trên `/joint_states`, do đó RViz2 có thể hiển thị bánh quay mà không cần joint vật lý quay trong Gazebo.

### 6.2. TF của robot thật (Domain 30)

```text
map                              ← chỉ có nếu SLAM/localization phát map→odom
└── odom
    └── odom_base_link           ← EKF (transform động)
        ├── Link006              ← thân robot từ CAD
        │   ├── Link001          ← Joint006 (URDF robot thật)
        │   ├── Link003          ← Joint005
        │   ├── Link004          ← Joint002
        │   ├── Link005          ← Joint003
        │   └── Link008
        │       └── lidar_scan_frame
        ├── imu_link
        └── chassis_center
            └── base_footprint
                └── base_link
```

Các frame **đều quan trọng**, dù `base_link` đôi khi không có mesh visual nên không hiện thành vật thể riêng. Khi debug, bật TF trong RViz2, hoặc:

```bash
ros2 run tf2_ros tf2_echo odom odom_base_link
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link lidar_scan_frame
```

Trên robot thật, EKF cấu hình `odom_frame=odom`, `base_link_frame=odom_base_link`, `world_frame=odom`, `publish_tf=true`; bridge Serial được launch với `publish_tf=false` khi dùng EKF để tránh hai nguồn TF odometry. Khi tắt EKF qua launch chính, bridge có thể phát TF thay thế. **Chỉ một nguồn được quyền phát cạnh odom→odom_base_link.**

Hai URDF có thể dùng **cùng tên robot**, nhưng frame và joint khác nhau. Không phát chúng chung một ROS domain mà chưa có namespaces/TF prefixes riêng.

### 6.3. Vì sao mapping joint khác nhau?

| | Gazebo/RViz mô phỏng | Robot thật |
|---|---|---|
| `Link001` | `Joint002` | `Joint006` |
| `Link003` | `Joint003` | `Joint005` |
| `Link004` | `Joint006` | `Joint002` |
| `Link005` | `Joint005` | `Joint003` |

Đây là ánh xạ được đọc từ **hai URDF trong repository**, không phải khẳng định thứ tự encoder vật lý. Chú thích thứ tự bánh trong launch robot thật có thể không khớp các tên joint hình học; nếu bánh trong RViz2 quay sai, phải xác minh encoder và chiều quay thực tế, **không đổi ánh xạ trên robot thật khi robot đang vận hành ổn định**.

---

## 7. Robot thật: phần cứng, firmware, bringup (Domain 30)

> ⚠️ **Chương này dành cho người đã có phần cứng và biết quy trình dừng khẩn cấp.** Để học dự án, hãy bắt đầu bằng Gazebo trước. **Không** dùng `scripts/setup/sim_env.sh` khi chạy Mini PC robot thật.

### 7.1. Sơ đồ chức năng

```text
                    Mini PC — ROS 2 Humble (Domain 30)
                     │
         ┌───────────┼──────────────────────┐
         ▼           ▼                      ▼
   Serial Bridge   RPLIDAR C1             EKF
         │           │                      ▲
         │           └── /scan              │
         ▼                                  │
       OpenCR                               │
         │                                  │
         ├── Motor PWM/DIR → 4 động cơ      │
         ├── Encoder 4 bánh ── /odom ───────┤
         ├── IMU ────────── /imu/data ──────┘
         └── /joint_states
                                              │
                                   /odometry/filtered + TF
```

**Phân công:** OpenCR chạy PID tốc độ bánh, lấy encoder, IMU và tính vận tốc thân xe; Serial Bridge tiếp nhận gói dữ liệu, tích phân odometry và xuất các topic ROS; EKF hợp nhất vận tốc wheel odom với yaw rate IMU. RPLIDAR C1 được đọc bằng driver USB riêng, không phải qua gói `L,...` mặc định trong launch chính.

### 7.2. Firmware OpenCR

Mã Arduino/C++ ở `firmware/opencr/opencr_new/` (chỉ nạp khi đúng phần cứng):

- `config.h`: chân PWM/DIR, chân encoder, tham số PID/động học, baud.
- `mecanum_driver.cpp` và header: điều khiển các bánh và xử lý chuyển động.
- `ros2_bridge.cpp` và header: giao thức Serial giữa OpenCR và ROS 2.
- `opencr_new.ino`: khởi tạo firmware, chu kỳ xử lý/cập nhật.

Một số thông số nguồn hiện tại trong `config.h`: baud Serial PC **115200**, vòng PID **20 ms**, đường kính bánh **0.095 m**, các hệ số encoder/PID/động học ở mức đã hiệu chỉnh. **Không sao chép máy móc các thông số này sang động cơ khác hoặc nạp firmware khi robot đang vận hành.**

Giao thức được Serial Bridge mô tả:

```text
Mini PC → OpenCR:  V,<vx>,<vy>,<wz>       # lệnh vận tốc
                    S                     # lệnh dừng
OpenCR → Mini PC:  I,...                 # IMU
                    O,vx,vy,wz,t1..t4,... # odometry + encoder + RPM + PWM
```

Bridge còn có đường xử lý `L,...` dành cho LiDAR Serial, nhưng launch robot thật mặc định remap đầu ra scan từ OpenCR sang `/scan_from_opencr_unused`; `/scan` chính đến từ node `rplidar_ros`.

### 7.3. Thiết lập môi trường Mini PC

Ví dụ khi Mini PC dùng ROS 2 Humble đã cài tại `/opt/ros/humble`:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
```

Kiểm tra thiết bị trước:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

Port mặc định của launch robot thật: **OpenCR `/dev/ttyACM0`**, RPLIDAR C1 **`/dev/ttyUSB0`**. Không mặc định đúng trên mọi máy; cần xác minh bằng `udevadm info` hoặc kiểm tra kết nối USB. Cấp quyền `dialout` theo quy định trên máy nếu thiếu, sau đó đăng xuất/đăng nhập lại.

Package `rplidar_ros` hỗ trợ C1 **không nằm trong năm package chính của repository**; phải cài bản driver tương thích, có `rplidar_c1_launch.py`, trước khi bật `use_rplidar:=true`. Dùng `ros2 pkg prefix rplidar_ros` để kiểm tra.

**Giới hạn portability:** `real_robot_new.launch.py` hiện dùng đường dẫn tuyệt đối `/home/robot/ros2_ws/src/mecanum_bringup/config/ekf_new.yaml`. Điều này phù hợp máy Mini PC gốc, nhưng người mới clone vào `~/Projects/mecanum_robot_ws` sẽ phải **sửa hoặc tham số hóa đường dẫn trên bản triển khai của họ**. README không coi lệnh robot thật là chạy được ngay sau clone.

### 7.4. Kiểm tra không điều khiển động cơ

Với môi trường thật **đã được triển khai hợp lệ trên Mini PC**, lệnh sau chỉ khởi động mô hình và publisher hiển thị, tắt Bridge, LiDAR và EKF:

```bash
ros2 launch mecanum_bringup real_robot_new.launch.py \
  use_bridge:=false use_rplidar:=false use_ekf:=false
```

**Chỉ sử dụng nếu file launch trên máy đã được cấu hình đúng** (bao gồm việc tìm `rplidar_ros` và EKF config). Khi bật đầy đủ phần cứng, launch chính dùng `robot_state_publisher`, Serial Bridge, RPLIDAR C1 và EKF; mặc định nhận điều khiển trên `/cmd_vel_test_disabled` thay vì `/cmd_vel` để giảm nguy cơ động cơ chạy ngoài ý muốn.

**Không cung cấp trong README lệnh gửi tốc độ lên robot thật để thử trực tiếp.** Trước khi chạy động cơ: có E-stop phần cứng, chặn mất kết nối, kiểm tra dấu bánh, bánh nhấc khỏi sàn khi cần, và người giám sát an toàn. Đặc biệt, Serial Bridge hiện có cảnh báo không tự gửi lệnh `S` khi nguồn `/cmd_vel` mất; cần xác nhận watchdog OpenCR hoặc cơ chế dừng tương đương độc lập.

### 7.5. Xem robot thật từ một PC khác bằng RViz2

Trên máy PC dùng cùng mạng, bật Domain 30 và cho phép DDS qua mạng:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0

ros2 node list
ros2 topic list -t
rviz2
```

RViz2 dùng **Fixed Frame=`odom`**, RobotModel từ `/robot_description`, TF, LaserScan `/scan`, Odometry `/odometry/filtered` nếu EKF đang chạy. **Không khởi động `robot_state_publisher`, Bridge hoặc EKF lần thứ hai trên PC** nếu Mini PC đã phát các dữ liệu đó.

### 7.6. Chú ý về Nav2/SLAM

Một số file launch cũ (`real_robot.launch.py`, `real_robot_slam.launch.py`) còn phụ thuộc `mecanum_description` hoặc cấu hình không tương đương `real_robot_new.launch.py`. Các file này là **legacy/experimental** cho đến khi được chuẩn hóa và kiểm chứng. Không chạy chúng thay thế launch chính theo suy đoán. Nav2/SLAM cần thêm phụ thuộc, map, cấu hình frame và controller tương thích; chưa được tích hợp như một nút khởi động mặc định của World bệnh viện trong repository này.

---

## 8. Khắc phục lỗi thường gặp

| Triệu chứng | Kiểm tra / hướng xử lý |
|---|---|
| `ros2: command not found` | Cài ROS 2 Humble rồi `source /opt/ros/humble/setup.bash`. |
| `Package 'mecanum_simulation' not found` | Build package, `source install/setup.bash`, kiểm tra `colcon list`. |
| `Gazebo plugin not found: libmecanum_visual_animator.so` | Build `mecanum_visual_animator`; source `scripts/setup/sim_env.sh`, kiểm tra `GAZEBO_PLUGIN_PATH`. |
| World bệnh viện chỉ hiện nền, thiếu đồ nội thất | Chạy importer `--check`; thêm `.../models/hospital` vào `GAZEBO_MODEL_PATH`; kiểm tra mesh/model SDF. |
| Gazebo báo lỗi XML Unicode encoding | Chạy qua `world_base.launch.py` (đã tạo URDF tạm và bỏ XML declaration); đừng đưa trực tiếp URDF robot thật có XML declaration vào `spawn_entity.py`. |
| RViz chỉ thấy khung tọa độ, không thấy robot | Kiểm tra `/robot_description`, plugin RobotModel, TF, đường dẫn mesh; `Fixed Frame=odom`. |
| RViz báo lỗi `No transform from ...` | Kiểm tra publisher TF; **không** tự chạy thêm một publisher có cùng child frame. |
| Bánh xe RViz không quay | `ros2 topic info /joint_states -v`, kiểm tra plugin C++ có phát data và `use_sim_time`/`/clock`. |
| Robot ở Gazebo đứng yên | Kiểm tra `/cmd_vel` → Safe Relay → `/cmd_vel_gazebo`, Gazebo có đang Pause không. |
| Gazebo rất chậm ở Hospital | Kiểm tra GPU/driver và tải mesh; thử `rviz:=false`, `spawn_robot:=false` để tách lỗi. |
| Không thấy Mini PC ROS nodes ở Domain 30 | Kiểm tra Domain, `ROS_LOCALHOST_ONLY`, cùng mạng và discovery DDS/firewall. |
| Robot thật không có `/scan` | Kiểm tra `rplidar_ros`, USB port, driver C1 và quyền thiết bị. |
| `git clone` xong thiếu thư mục | Git không theo dõi thư mục rỗng; phụ thuộc model kiểm tra bằng `--check`. |

Một số pose trong `hospital.world` hiện có tọa độ Z rất lớn âm (ví dụ `-7.57769e+08`) ở vài đồ vật; đó có thể là asset bị đặt lệch ngoài cảnh. Không kết luận lỗi toàn bộ World chỉ từ những dòng đó, nhưng cần kiểm tra trong Gazebo GUI nếu thiếu vài vật thể.

### Các lệnh chẩn đoán hữu ích

```bash
ros2 topic list -t
ros2 node list
ros2 topic info /joint_states -v
ros2 topic echo /odom --once
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link  # chỉ mô phỏng
```

---

## 9. Phát triển và đóng góp

- Muốn thêm World: đưa `.world` vào `src/mecanum_simulation/worlds/`; tạo một wrapper `.launch.py` tương tự `corridor.launch.py` và dùng chung `world_base.launch.py`. Nếu World dùng model ngoài, nhập chúng vào `models/` và cập nhật `GAZEBO_MODEL_PATH`.
- Muốn thay đổi hình học robot thật: chỉnh **bản URDF robot thật**, kiểm tra joint/frame/encoder riêng; không ép mô phỏng đổi theo khi chưa xác minh plugin visual.
- Muốn thêm cảm biến/plugin Gazebo: chỉnh URDF mô phỏng và xây lại package tương ứng.
- Muốn chỉnh OpenCR hoặc Nav2 robot thật: làm việc ở Domain 30 trên bản triển khai/hardware test, giữ E-stop và cơ chế rollback.

Sau khi sửa mã nguồn:

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  mecanum_robot_viz mecanum_visual_animator mecanum_simulation
source scripts/setup/sim_env.sh
```

Để cập nhật repository do bạn sở hữu, kiểm tra thay đổi trước khi push:

```bash
git status --short
git diff --check
git add README.md
git commit -m 'docs: document simulation, bundled hospital assets and real robot'
git push
```

> **Ghi chú về tài nguyên bên thứ ba:** mô hình bệnh viện có nguồn từ AWS RoboMaker Hospital World và các model Fuel liên quan. Giữ lại file giấy phép và thông báo nguồn của từng asset. File giấy phép của **toàn dự án** chưa được xác nhận là đã thiết lập đầy đủ; không coi giấy phép một model AWS là giấy phép tự động cho toàn repository.

### Tài liệu liên quan

- ROS 2 Humble Ubuntu installation: <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>
- RPLIDAR ROS driver: <https://github.com/Slamtec/rplidar_ros>
- AWS RoboMaker Hospital World upstream: <https://github.com/aws-robotics/aws-robomaker-hospital-world>
- Audit cũ: [`PROJECT_CODE_AUDIT.md`](PROJECT_CODE_AUDIT.md)
- Ghi chú tích hợp cũ: [`HOSPITAL_INTEGRATION.md`](HOSPITAL_INTEGRATION.md) và [`HOSPITAL_LAUNCH_FIX_README.md`](HOSPITAL_LAUNCH_FIX_README.md) — **một số hướng dẫn trong đó còn giả định model chưa được đóng gói**, nên ưu tiên README hiện tại khi thiết lập mới.

---

**Thứ tự khuyến nghị cho người mới:** cài Ubuntu/ROS → clone → build 3 package mô phỏng → kiểm tra model bệnh viện (`--check`) → source môi trường Domain 31 → chạy `corridor.launch.py` → chạy `khuc.launch.py` → thêm model path và chạy `hospital.launch.py` → kiểm tra RViz/TF/topic → **chỉ sau đó** tìm hiểu robot thật Domain 30 và OpenCR.
