# Nurse Robot — Robot trợ lý điều dưỡng Mecanum 4 bánh / Nurse Robot V3 (ROS 2 Humble)

> **Tài liệu bắt đầu từ số 0** · Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 · RViz2  
> Repository: <https://github.com/dungphung27/nurse-robot>  
> Cập nhật: 18/12/2026. Phần nền tảng (mục 0–9) kế thừa tài liệu đã đối chiếu mã nguồn ngày 20/11/2026; phần V3 (mục 10–15) bổ sung theo log và kiểm thử mới. Việc chạy trên máy mới vẫn phải được xác nhận.

## Đọc nhanh — phiên bản hiện tại

- [AI Agent & Voice Navigation — tài liệu riêng](ai_agent/README.md)
- [Đóng gói model, tạo môi trường và chạy Agent](#147-đóng-gói-cài-đặt-và-chạy-agent)

Đây là bản cập nhật nối tiếp README nền tảng, giữ cả hướng dẫn Gazebo/RViz2 đời cũ và robot thật. Phần II bổ sung **Nurse Robot V3**, SLAM Fusion, AMCL, Nav2, Voxel Layer, Semantic Map và AI Agent điều hướng bằng văn bản/giọng nói.

| Môi trường | ROS domain | Hướng dẫn |
|---|---:|---|
| Mô phỏng nền tảng: hành lang / khúc / bệnh viện cũ | 31 | Mục 0–9 |
| Mô phỏng Nurse Robot V3: SLAM / Localization / Navigation | 34 | [Mục 10–13](#nurse-v3) |
| Robot thật nền tảng / bringup OpenCR | 30 | Mục 7 |
| AI Agent Qwen + Ollama | 34 — tích hợp thử nghiệm Gazebo | [Mục 14](#nurse-ai-agent) · [Hướng dẫn AI & Voice](ai_agent/README.md) |

**Trạng thái hiện tại:** SLAM đã có bản đồ; AMCL, Nav2, D435 Voxel Layer và launch tổng hợp đã chạy trên Gazebo. Semantic Map có 22 địa điểm; Navigation Skill đã điều hướng theo tên/ID từ terminal. Agent V4.2 và Voice Bridge V3.2 đã được đóng gói; log thực tế xác nhận giọng nói → STT → Agent → lập đường đi Nav2 → TTS. Cần kiểm thử lại điều hướng hoàn chỉnh bằng giọng nói sau bản sửa hội thoại và sau khi nhập model vào repo. Chưa điều khiển robot thật bằng AI.

---

## 0. Đọc trước khi bắt đầu: có HAI hệ thống khác nhau

Dự án có **một robot thật** (Mini PC + OpenCR + động cơ + encoder + IMU + RPLIDAR C1) và **một robot mô phỏng** (Gazebo Classic + RViz2) dùng chung một repository nhưng **không dùng chung cấu hình ROS khi đang chạy**. Bảng sau mô tả cấu hình nền tảng trước V3; đối với V3 sử dụng mô phỏng Domain 34 ở mục 11–13.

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

**Phân biệt giới hạn:** plugin `gazebo_ros_planar_move` dịch chuyển thân robot trên mặt phẳng. Bánh Mecanum được quay để *hiển thị*, không phải mô phỏng đầy đủ lực ma sát/con lăn. Ba World nền tảng không tự khởi chạy Nav2. Phiên bản Nurse Robot V3 đã bổ sung SLAM và launch Nav2 trên bản đồ bệnh viện đã lưu (mục 12–13); vẫn chưa xác nhận clean install trên máy mới hay Navigation an toàn trên robot thật.

---

## 1. Cấu trúc dự án

Cây dưới đây mô tả cấu trúc nền tảng trước V3. Các package, config, maps, CAD và launch được bổ sung trong V3 nằm tại mục 10.3.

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

### Vai trò của năm package ROS 2 nền tảng

| Package | Chức năng | Chế độ |
|---|---|---|
| `mecanum_robot_viz` | URDF, mesh, cấu trúc TF robot | Cả hai; **dùng URDF khác nhau** |
| `mecanum_visual_animator` | Plugin Gazebo C++ quay visual bánh và xuất `/joint_states` | Mô phỏng |
| `mecanum_simulation` | World, Gazebo, spawn, RViz2, Safe Command Relay | Mô phỏng |
| `mecanum_driver_bridge` | Nhận/gửi Serial OpenCR, công bố IMU, odometry, encoder | Robot thật |
| `mecanum_bringup` | Khởi động node robot thật, RPLIDAR, EKF | Robot thật |

**Các URDF của mô hình nền tảng (không phải URDF Nurse Robot V3):**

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

Phần này dành cho các world nền tảng ở Domain 31. Để chạy mô hình Nurse Robot V3 hiện tại, theo mục 11 hoặc launch tổng hợp mục 13.2.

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

Các sơ đồ trong mục 6 mô tả URDF nền tảng, không thay thế cây TF của V3 ở mục 10.2.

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

Một số file launch cũ (`real_robot.launch.py`, `real_robot_slam.launch.py`) còn phụ thuộc `mecanum_description` hoặc cấu hình không tương đương `real_robot_new.launch.py`. Các file này là **legacy/experimental** cho đến khi được chuẩn hóa và kiểm chứng. Không chạy chúng thay thế launch chính theo suy đoán. Nav2/SLAM cần thêm phụ thuộc, map, cấu hình frame và controller tương thích. Ba World nền tảng vẫn không tự khởi chạy Nav2; launch V3 tổng hợp đã được bổ sung cho mô phỏng (mục 13.2), chưa xác nhận dùng trực tiếp trên robot thật.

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

---

<a id="nurse-v3"></a>

# PHẦN II — NURSE ROBOT V3 (CẬP NHẬT 18/12/2026)

Các mục 0–9 ở trên giữ lại quy trình nền tảng của đế mecanum, các world cũ và robot thật. Phần dưới đây mô tả phiên bản V3 đang được phát triển và kiểm thử trên laptop, với hệ thống SLAM, AMCL, Navigation, D435 Voxel Layer và AI Agent. **Domain 34 dành cho mô phỏng V3; Domain 31 dành cho mô phỏng nền tảng; Domain 30 dành cho robot thật.** Không trộn các pipeline có cùng tên topic/TF.

## 10. Mô hình Nurse Robot V3

### 10.1. Mục tiêu và bố trí cơ khí

Nurse Robot V3 là robot trợ lý điều dưỡng di động đa hướng. Thiết kế hướng tới vận chuyển vật tư, dẫn đường, nhận biết và tìm vật, hỗ trợ tương tác trong khu vực bệnh viện. Các chức năng y tế, thao tác trực tiếp với bệnh nhân và vận hành tự động trong cơ sở thật chưa được chứng minh an toàn.

| Cụm | Mô tả |
|---|---|
| Đế di động | Bốn bánh mecanum cho chuyển động dọc, ngang và quay tại chỗ: `vx`, `vy`, `wz`. |
| Thân robot | Kết cấu nhiều tầng, khoang chứa vật tư, ngăn kéo trên và cửa dưới trong mô hình CAD V3. |
| Cụm nâng | Cột nâng và carriage để điều chỉnh vị trí làm việc của cánh tay. |
| Cánh tay | OpenManipulator-X, gripper và end-effector; tư thế mapping được chỉnh dựng đứng để giảm che khuất D435. |
| LiDAR 2D | RPLIDAR C1; mặt phẳng scan mô phỏng cách `base_footprint` khoảng 0,265 m. |
| Camera đầu robot | Intel RealSense D435 RGB-D, dùng RGB, depth và PointCloud. |
| Camera cổ tay | Leap Motion V1, thử nghiệm stereo IR cho nhận biết cự ly gần / thao tác gắp; chưa tích hợp hoàn chỉnh. |
| Camera docking | Camera riêng phục vụ nghiên cứu docking; chưa có pipeline docking đã xác minh. |
| IMU và encoder | Cung cấp thông tin chuyển động cho odometry; cấu hình EKF của robot thật tham khảo mục 7. |
| Cảm biến khác | Mô hình có frame `c1001_link`; chưa coi dữ liệu cảm biến này là một phần của Localization/Nav2 đã kiểm chứng. |
| Hệ tính toán | PC phát triển chạy Gazebo và có GPU; Mini PC Ryzen 3 5300U (CPU-only) là mục tiêu robot thật. Coral USB TPU dự kiến hỗ trợ nhận dạng. |

Kích thước footprint hiện dùng trong Nav2 được kế thừa từ cấu hình đế mecanum (0,46 × 0,43 m), **chưa xác nhận là kích thước bao ngoài thật của Nurse Robot V3**. Cần đo lại cả thân, phụ kiện và tư thế cánh tay trước khi dùng cho robot vật lý. Không suy diễn độ an toàn từ mô phỏng planar-move.

### 10.2. CAD, URDF và controller

Tài liệu CAD/mesh của V3 nằm trong:

```text
hardware/nurse_robot_cad/
├── Nurse_Robot_V3.FCStd
├── nurse_base.urdf
├── open_manipulator_x.urdf
└── exports/visual/
```

Package `src/nurse_robot_description/` là package mô tả và khởi động mô hình V3. Các URDF và launch của đế đời cũ trong mục 1 vẫn có vai trò kiểm thử nền tảng, nhưng không thay thế trực tiếp cho V3.

Nhóm frame/link quan trọng của V3 (rút gọn từ log Robot State Publisher):

```text
odom
└── base_footprint
    └── base_link
        ├── lidar_scan_frame
        ├── imu_link
        ├── body_link
        ├── head_link / d435_link / d435_optical_frame
        ├── dock_camera_link / dock_camera_optical_frame
        ├── lift_column_link / lift_carriage_link
        ├── arm_mount_link / link1 ... link5 / end_effector_link
        ├── gripper_left_link / gripper_right_link
        ├── upper_drawer_link / lower_left_door_link / lower_right_door_link
        └── c1001_link
```

Sơ đồ minh họa nhóm frame, không phải khai báo chính xác toàn bộ quan hệ parent-child của từng link. Khi chạy Localization, AMCL cung cấp thêm cạnh `map → odom`. Các controller mô phỏng đã xuất hiện gồm `arm_controller`, `body_controller`, `gripper_controller` và `joint_state_broadcaster`.

### 10.3. Những file mới bổ sung vào repository

```text
src/
├── nurse_robot_description/        # Mô hình và launch V3
└── leap_stereo_camera/             # Thử nghiệm stereo camera cổ tay

hardware/nurse_robot_cad/           # FreeCAD, URDF và mesh V3
config/
├── amcl_hospital_test.yaml         # Cấu hình định vị thử nghiệm ban đầu
├── nav2_hospital_sim.yaml          # Kế thừa cấu hình mecanum cũ
├── nav2_hospital_center.yaml       # Tối ưu đường đi giữa hành lang
└── nav2_hospital_voxel.yaml        # Cấu hình Navigation đang sử dụng
launch/
└── nurse_hospital_navigation.launch.py
tools/
├── d435_nav_cloud.py               # Giảm mật độ PointCloud và giới hạn 5 Hz
├── semantic_map_editor.py           # Đặt tên, alias và pose địa điểm
└── hospital_navigation_skill.py    # Tra cứu, plan, navigate, feedback/cancel
maps/
├── rtabmap/
│   ├── hospital_final.pgm
│   └── hospital_final.yaml
└── semantic/hospital_places.json   # 22 địa điểm
ai_agent/                           # Agent V4.2 + Voice Navigation V3.2
├── README.md                       # Tài liệu AI/Voice chuyên sâu
├── qwen_navigation_agent.py
├── voice_agent_v3_navigation.py
├── voice_nav_bridge.py
├── run_text.sh / run_voice.sh
├── pack_voice_assets.py / setup_voice.sh
├── requirements.txt               # Sinh khi nhập tài nguyên
├── voice_assets_manifest.json      # Sinh khi nhập tài nguyên
├── models/                        # STT, VAD, TTS — Git LFS
└── vendor/tiny-voca-vi/             # Source thư viện TinyVoca
```

Các tài liệu `LEAP_*.md` ghi lại thử nghiệm IR stereo, hiệu chuẩn, rectification, SGBM, lọc depth và texture của Leap Motion. Phụ thuộc Leap Motion bên ngoài (`third_party/leap-motion-linux-revival`, `third_party/leapc-python-bindings`) và dataset/calibration riêng có thể cần phục hồi trên máy mới. Không coi các tài liệu thử nghiệm này là pipeline thao tác gắp đã kiểm chứng.

## 11. Chạy Nurse Robot V3 trong Gazebo và RViz2

### 11.1. Chuẩn bị môi trường

Sử dụng Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, RViz2. Cần các dependency ROS 2 mô tả robot, Gazebo ROS, ros2_control, laser_filters, RTAB-Map, Nav2 và Python NumPy/PyYAML tương thích. Package và phụ thuộc của phần robot thật/Leap Motion có thể cần cài riêng như lưu ý ở mục 2.

Với workspace đã clone:

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash

colcon list
# Build các package mô phỏng cần thiết sau khi đã cài dependency
colcon build --symlink-install --packages-up-to nurse_robot_description mecanum_simulation

source install/setup.bash

ros2 pkg prefix nurse_robot_description
ros2 pkg prefix mecanum_simulation
ros2 pkg prefix rtabmap_launch
ros2 pkg prefix nav2_bringup
```

Nếu thiếu package, kiểm tra dependency trong `package.xml` và cài driver/plugin tương thích. Chưa xác nhận clean install toàn bộ workspace trên một máy mới; không bỏ qua lỗi dependency để coi build đã hoàn tất. Các package phụ thuộc RTAB-Map/Nav2 bên ngoài cần có sẵn trước khi thực hiện các mục tương ứng.

### 11.2. Môi trường V3 — mỗi terminal

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/mecanum_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=34
export ROS_LOCALHOST_ONLY=1
```

Không dùng script `sim_env.sh` của mục 4 sau khối lệnh này, vì script cũ đặt Domain 31.

### 11.3. Terminal 1 — khởi động Gazebo (đã chạy thành công)

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/mecanum_robot_ws/install/setup.bash

export ROS_DOMAIN_ID=34
export ROS_LOCALHOST_ONLY=1

HOSPITAL_PKG=$(ros2 pkg prefix --share mecanum_simulation)
export GAZEBO_MODEL_PATH="$HOSPITAL_PKG/models/hospital:$HOSPITAL_PKG/models:${GAZEBO_MODEL_PATH:-}"

ros2 launch nurse_robot_description simulation.launch.py \
    world:="$HOSPITAL_PKG/worlds/hospital.world" \
    x:=0.0 \
    y:=2.0 \
    z:=0.151 \
    yaw:=0.0 \
    mapping_pose:=true \
    scan_filter:=true \
    control_gui:=true
```

Lưu ý đường dẫn `models/hospital`: nếu thiếu, Gazebo có thể tải world chậm hoặc không tìm được model. Chờ robot spawn và các controller khởi động; không kết luận lỗi chỉ vì Robot State Publisher đang in tên link. Cảnh báo KDL về inertia của root link từng xuất hiện nhưng không ngăn các lần mô phỏng thành công.

`mapping_pose:=true` đặt tư thế cánh tay phục vụ quan sát D435; `scan_filter:=true` kích hoạt đường dữ liệu `/scan → /scan_filtered`. Không hiểu nhầm rằng hai tùy chọn này tự khởi chạy SLAM.

### 11.4. Terminal 2 — xem robot và cảm biến trong RViz2

Sau khi source môi trường Domain 34 ở mục 11.2:

```bash
rviz2 --ros-args -p use_sim_time:=true
```

| Display | Khi chỉ chạy Gazebo | Khi đã chạy SLAM/AMCL |
|---|---|---|
| Fixed Frame | `odom` | `map` (sau khi có TF phù hợp) |
| RobotModel | Topic `/robot_description` | Giữ nguyên |
| TF | Bật | Bật |
| LaserScan | `/scan_filtered`, Best Effort | Giữ nguyên |
| PointCloud2 | `/d435/points` nếu cần debug | `/d435/points_nav` khi dùng Voxel |
| Map | Tắt | OccupancyGrid của SLAM hoặc `/map` của Map Server |
| Map QoS | — | Reliable, Transient Local |

Không bật hiển thị PointCloud 3D toàn bộ bản đồ dài hạn trên máy ít RAM nếu không cần. Gazebo và RViz2 là hai thành phần khác nhau: Gazebo mô phỏng môi trường, RViz2 hiển thị dữ liệu ROS.

Kiểm tra trước khi Mapping/Localization:

```bash
ros2 topic list
timeout 6s ros2 topic hz /scan_filtered
timeout 6s ros2 topic hz /odom
timeout 5s ros2 run tf2_ros tf2_echo odom base_footprint
timeout 5s ros2 run tf2_ros tf2_echo base_footprint lidar_scan_frame
```

Kết quả đã đo: scan ~9,92 Hz, odometry ~29,21 Hz; LiDAR cách gốc footprint khoảng `(-0.034, 0.022, 0.265)` m, không xoay tương đối trong log kiểm tra.

## 12. Chế độ SLAM — RTAB-Map Fusion LiDAR + D435

### 12.1. Pipeline Mapping

```mermaid
flowchart LR
    L["LiDAR 2D"] --> SF["Pillar filter"]
    C["D435 RGB + Depth + CameraInfo"] --> SYNC["Sensor sync"]
    SF --> SYNC
    O["Odometry / TF"] --> RT["RTAB-Map"]
    SYNC --> RT
    RT --> G["Pose graph / loop closure"]
    G --> DB["RTAB-Map database"]
    DB --> GRID["Regenerate occupancy grid"]
    GRID --> MAP["PGM + YAML"]
```

RTAB-Map sử dụng RGB-D và LiDAR đã lọc, tương quan với odometry để tạo pose graph, tối ưu loop closure và lưu dữ liệu phục vụ tái tạo bản đồ. Occupancy grid 2D là dữ liệu cho Navigation; database 3D còn giữ thông tin quan sát, pose graph và dữ liệu có ích cho phát triển bộ nhớ không gian.

- **Mapping là chế độ riêng.** Chỉ chạy mô phỏng/cảm biến cần thiết và RTAB-Map; không chạy song song AMCL, Map Server Navigation, LLM và các chức năng không liên quan.
- Scan các góc bị cột robot che phải được xử lý đúng, không coi các góc không quan sát được là vùng trống.
- Ray Tracing cập nhật khoảng không quan sát theo tia. Ô chưa có bằng chứng không tự động thành free; việc chiếu dữ liệu 3D xuống lưới 2D và ngưỡng chiều cao ảnh hưởng đến mức chi tiết/chướng ngại trong bản đồ.
- Bản đồ tĩnh không biểu diễn chắc chắn vị trí người/vật động trong tương lai. Vật cản tức thời cần costmap và perception riêng.

### 12.2. Terminal SLAM (tái lập cấu hình log CPU-only)

Chạy Gazebo V3 theo mục 11.3. Trong terminal riêng, source Domain 34 theo mục 11.2.

Kiểm tra các launch argument của bản RTAB-Map đã cài:

```bash
ros2 launch rtabmap_launch rtabmap.launch.py --show-args
```

Lệnh bên dưới tái lập remapping và các tham số đã xuất hiện trong log SLAM CPU-only. Cấu hình frame/sync dùng TF odometry hiện tại và là cấu hình khởi đầu, không phải bản sao byte-for-byte toàn bộ launch command cũ. Điều chỉnh tên argument nếu release RTAB-Map tại máy khác không tương thích. Dùng đường dẫn database mới để tránh ghi đè bản đồ cũ.

```bash
WS="$HOME/Projects/mecanum_robot_ws"
mkdir -p "$WS/maps/rtabmap"
DB="$WS/maps/rtabmap/hospital_cpu_$(date +%Y%m%d_%H%M%S).db"

ros2 launch rtabmap_launch rtabmap.launch.py \
    use_sim_time:=true \
    frame_id:=base_footprint \
    odom_frame_id:=odom \
    odom_topic:=/odom \
    visual_odometry:=false \
    icp_odometry:=false \
    subscribe_rgb:=true \
    depth:=true \
    subscribe_scan:=true \
    approx_sync:=true \
    rgb_topic:=/d435/image_raw \
    depth_topic:=/d435/depth/image_raw \
    camera_info_topic:=/d435/camera_info \
    scan_topic:=/scan_filtered \
    database_path:="$DB" \
    rtabmap_viz:=false \
    rviz:=false \
    rtabmap_args:="--Reg/Strategy 2 \
    --Reg/Force3DoF true \
    --Mem/IncrementalMemory true \
    --RGBD/LinearUpdate 0.15 \
    --RGBD/AngularUpdate 0.15 \
    --Rtabmap/DetectionRate 1 \
    --Rtabmap/MemoryThr 0 \
    --Rtabmap/TimeThr 0 \
    --Grid/Sensor 2 \
    --Grid/3D true \
    --Grid/RayTracing false \
    --Grid/CellSize 0.05 \
    --Grid/DepthDecimation 4 \
    --Grid/Scan2dUnknownSpaceFilled false"
```

| Tham số | Ý nghĩa trong baseline |
|---|---|
| `Reg/Strategy=2` | Kết hợp visual và ICP registration trong RTAB-Map. |
| `Reg/Force3DoF=true` | Ràng buộc chuyển động đăng ký trong mặt phẳng. |
| `Grid/Sensor=2` | Tạo occupancy từ LiDAR và depth (fusion). |
| `Grid/3D=true` | Tạo local occupancy grid 3D trước khi sinh lưới 2D. |
| `Grid/DepthDecimation=4` | Giảm mật độ điểm depth. |
| `Grid/CellSize=0.05` | Độ phân giải occupancy 5 cm. |
| `Rtabmap/DetectionRate=1` | Tần số xử lý tối đa mục tiêu khoảng 1 Hz. |
| `Grid/RayTracing=false` | Baseline giảm chi phí/mất chi tiết đã thử; có thể regenerate grid offline để so sánh. |
| `Grid/Scan2dUnknownSpaceFilled=false` | Không yêu cầu lấp đầy các vùng scan unknown theo tùy chọn này. |

Đây là baseline khảo sát, không phải cấu hình tối ưu cho mọi world. `MemoryThr=0` và `TimeThr=0` không đặt giới hạn bộ nhớ/thời gian bằng hai tham số này; database/RAM có thể tăng đáng kể trong lần mapping dài.

### 12.3. Điều khiển quét và lưu bản đồ

1. Dùng bảng điều khiển mô phỏng để di chuyển chậm qua hành lang, phòng, các ngã rẽ; quay lại khu đã quét để tạo cơ hội loop closure.
2. Quan sát occupancy grid 2D trên RViz2. Xác định đúng topic OccupancyGrid:

```bash
ros2 topic list -t | grep 'nav_msgs/msg/OccupancyGrid'
```

3. Nếu muốn lưu occupancy online trước khi tắt, xác định topic thực tế (ví dụ `/rtabmap/map` nếu có). Tại terminal khác có cùng môi trường, dùng tên candidate mới:

```bash
WS="$HOME/Projects/mecanum_robot_ws"
MAP_TOPIC=/rtabmap/map   # đổi theo topic thực tế tìm được ở trên
CANDIDATE="$WS/maps/rtabmap/hospital_candidate_$(date +%Y%m%d_%H%M%S)"

ros2 run nav2_map_server map_saver_cli -f "$CANDIDATE" \
    --ros-args -p use_sim_time:=true -r map:="$MAP_TOPIC"
```

4. Dừng robot và kết thúc RTAB-Map bằng Ctrl+C, chờ quá trình lưu database/long-term memory. Đã từng gặp launch escalation SIGTERM sau 5 giây nên không mặc định mọi lần tắt đều lưu hoàn chỉnh; kiểm tra integrity sau khi tiến trình thật sự dừng.
5. Mở bản sao database bằng RTAB-Map Database Viewer (nếu bộ công cụ này đã được cài):

```bash
# DB là đường dẫn database đã hoàn thành ở bước Mapping.
cp -p "$DB" "${DB%.db}_working.db"
rtabmap-databaseViewer "${DB%.db}_working.db"
```

Regenerate occupancy grid trên bản working, đối chiếu các tùy chọn grid/ray tracing và export PGM/YAML. Nếu chỉnh grid offline, thực hiện regenerate trước khi export lại; không ghi đè bản đồ Navigation tốt đang dùng cho tới khi đã kiểm tra kết quả. Giữ cặp PGM/YAML cùng thư mục và tên image trong YAML trỏ đúng file PGM.

### 12.4. Kiểm tra integrity và kết quả đã đo

```bash
python3 - "$DB" <<'PY'
import sqlite3, sys
from pathlib import Path

with sqlite3.connect(
    Path(sys.argv[1]).resolve().as_uri() + "?mode=ro", uri=True
) as con:
    print("Integrity:", con.execute("PRAGMA quick_check").fetchall())
    for table in ("Node", "Data", "Link"):
        print(table, con.execute(f'SELECT COUNT(*) FROM "{table}"').fetchone()[0])
PY
```

Kết quả CPU-only ngày 16/12:

| Chỉ số | Giá trị |
|---|---:|
| RTAB-Map processing time | ~0,42–0,44 s/update |
| Tần số mục tiêu | 1 Hz |
| Database | ~3,8 GiB |
| Node / Data | 5.560 / 5.560 |
| Link | 23.954 |
| SQLite quick_check | ok |

Database kiểm tra mang tên `hospital_cpu_20261216_003855.db`. Bản đồ 2D cuối được lưu riêng ở `maps/rtabmap/hospital_final.pgm` và `hospital_final.yaml`; không giả định nó bắt buộc xuất từ đúng database CPU-only nói trên. Database cỡ GiB không đưa vào Git, lưu và sao lưu ở máy Mapping.

Bản đồ cuối dùng cho Navigation:

```yaml
image: hospital_final.pgm
resolution: 0.05
origin: [-13.0447, -35.5203, 0.0]
negate: 0
occupied_thresh: 0.5
free_thresh: 0.196
```

**Không chạy lại SLAM nếu đã có bản đồ này và môi trường không thay đổi đáng kể.** Khi chuyển sang Localization, tắt RTAB-Map để tránh hai node cùng phát TF `map → odom`.

Tài liệu RTAB-Map upstream: <https://github.com/introlab/rtabmap_ros/tree/ros2/rtabmap_launch>.

## 13. Localization và Navigation trên bản đồ đã lưu

### 13.1. Kiến trúc Navigation V3

```mermaid
flowchart TD
    L["LiDAR /scan"] --> F["Scan Pillar Filter"]
    F --> S["/scan_filtered"]
    D["D435 /d435/points"] --> P["PointCloud filter 5 Hz"]
    P --> PC["/d435/points_nav"]
    O["Odometry TF"] --> A["AMCL - OmniMotionModel"]
    S --> A
    M["hospital_final.yaml + PGM"] --> MS["Map Server"]
    MS --> A
    MS --> GC["Global Costmap: Static + Obstacle + Inflation"]
    S --> GC
    A --> POSE["map / odom / base_footprint"]
    POSE --> GC
    GC --> GP["SmacPlanner2D"]
    S --> LC["Local Costmap: Obstacle + Inflation"]
    PC --> V["Voxel Layer"]
    V --> LC
    GP --> DW["DWB Controller"]
    POSE --> DW
    LC --> DW
    DW --> VS["Velocity Smoother"]
    VS --> CV["/cmd_vel"]
    CV --> SIM["Mecanum interface / simulation relay"]
```

AMCL sử dụng bản đồ 2D, LaserScan đã lọc và TF odometry. LLM, D435 PointCloud và database RTAB-Map không cần cho AMCL. D435 thời gian thực phục vụ Local Costmap.

### 13.2. Cách nhanh nhất — launch tổng hợp (đã chạy thành công)

Tắt các phiên Gazebo/RTAB-Map/AMCL/Nav2 cũ trước. Chỉ chạy một phiên V3 trong Domain 34.

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/mecanum_robot_ws/install/setup.bash

export ROS_DOMAIN_ID=34
export ROS_LOCALHOST_ONLY=1

cd ~/Projects/mecanum_robot_ws
ros2 launch launch/nurse_hospital_navigation.launch.py
```

Launch tổng hợp thiết lập `GAZEBO_MODEL_PATH`, spawn Nurse Robot V3, khởi động Scan Filter, PointCloud filter, AMCL, Map Server và RViz2. Nó chờ TF `map → base_footprint` và PointCloud D435/TF hợp lệ trước khi khởi động Navigation.

Trong RViz2:

1. Đặt **2D Pose Estimate** trên bản đồ, hướng robot đúng theo Gazebo.
2. Kiểm tra LaserScan trùng tường. Tọa độ spawn Gazebo không nhất thiết bằng tọa độ trong map RTAB-Map.
3. Đợi Navigation và Localization ở trạng thái active.
4. Chọn **Nav2 Goal**, đặt điểm đến trống, quan sát global/local path và costmap. Không phát lệnh từ GUI thủ công đồng thời với Nav2.
5. Hủy goal nếu robot bị lệch hoặc costmap có vật cản giả. Ctrl+C ở terminal launch để kết thúc phiên.

Tùy chọn spawn:

```bash
ros2 launch launch/nurse_hospital_navigation.launch.py \
    x:=0.0 y:=2.0 z:=0.151 yaw:=0.0
```

### 13.3. Chạy từng phần để debug

Không dùng đồng thời với launch tổng hợp. Trước hết chạy Gazebo V3 ở mục 11.3. Tất cả terminal bên dưới cần source môi trường V3 (Domain 34) ở mục 11.2.

**Terminal Localization:**

```bash
WS="$HOME/Projects/mecanum_robot_ws"

ros2 launch nav2_bringup localization_launch.py \
    map:="$WS/maps/rtabmap/hospital_final.yaml" \
    params_file:="$WS/config/nav2_hospital_voxel.yaml" \
    use_sim_time:=True \
    autostart:=True \
    use_composition:=False
```

**Terminal RViz2:**

```bash
rviz2 -d "$(ros2 pkg prefix --share nav2_bringup)/rviz/nav2_default_view.rviz" \
    --ros-args -p use_sim_time:=true
```

Chọn LaserScan `/scan_filtered`, Map `/map`, Fixed Frame `map`. Map display cần Reliable/Transient Local. Dùng 2D Pose Estimate để khởi tạo AMCL.

**Terminal D435 PointCloud filter:**

```bash
cd ~/Projects/mecanum_robot_ws

python3 tools/d435_nav_cloud.py \
    --ros-args -p use_sim_time:=true
```

**Terminal Navigation (chỉ sau khi đã có TF và dữ liệu cảm biến):**

```bash
WS="$HOME/Projects/mecanum_robot_ws"

ros2 launch nav2_bringup navigation_launch.py \
    params_file:="$WS/config/nav2_hospital_voxel.yaml" \
    use_sim_time:=True \
    autostart:=True \
    use_composition:=False
```

Trên Humble, cách viết `use_composition:=False` với chữ F viết hoa tránh lỗi PythonExpression `name 'false' is not defined` đã gặp khi dùng launch file mặc định. Khi chuyển máy, kiểm tra `default_nav_to_pose_bt_xml`: YAML cũ tham chiếu đường dẫn tuyệt đối `/home/dungphung/nav2_recovery_backup_first.xml`. Cần cung cấp file BT hoặc cấu hình BT mặc định đã kiểm thử, không kết luận repo có thể chạy clean install ngay.

### 13.4. Cấu hình và thông số chính

| Thành phần | Baseline V3 |
|---|---|
| AMCL | `nav2_amcl::OmniMotionModel`, scan `/scan_filtered`, 500–2.000 particles, likelihood field, 60 beams |
| Global Planner | SmacPlanner2D, `cost_travel_multiplier=4.0` |
| Local Controller | DWB đa hướng, 10 Hz, `vx_samples=12`, `vy_samples=10`, `vtheta_samples=48` |
| Velocity smoother | 20 Hz |
| Global costmap | Static + Obstacle + Inflation; radius 1,2 m; scaling 2,0 |
| Local costmap | Obstacle + Voxel + Inflation; radius 1,0 m; scaling 2,0 |
| DWB obstacle cost | `ObstacleFootprint.scale=0.5` |
| Local rolling window | 4 × 4 m; XY 0,05 m |
| Voxel | 16 × 0,125 m = 2 m chiều cao; 80 × 80 cột XY |
| D435 source | `/d435/points_nav`, giới hạn 5 Hz, marking + clearing |
| Dải đánh dấu/raytrace D435 | 2,5 m / 3 m; min range 0,15 m cho marking |
| Chiều cao vật cản D435 | 0,08–2,0 m (giá trị thử nghiệm, cần kiểm chứng) |

Inflation tạo chi phí lớn hơn gần tường để ưu tiên giữa hành lang. Radius 1,2 m không phải vùng cấm tuyệt đối. Footprint và chiều cao lưới vẫn phải hiệu chỉnh theo robot V3 thực.

Node `d435_nav_cloud.py` lấy mẫu mỗi 4 pixel theo mỗi chiều đối với dữ liệu có tổ chức; ở 640 × 480 còn khoảng 19.200 điểm/frame, phát tối đa 5 Hz theo thời gian ROS. Phép giảm số điểm lý thuyết không bằng mức giảm CPU thực tế. Chưa có self-filter hình học đầy đủ cho cánh tay/thân robot, cần tiếp tục kiểm chứng.

### 13.5. Kiểm tra Navigation và các topic quan trọng

```bash
for node in map_server amcl planner_server controller_server bt_navigator behavior_server velocity_smoother; do
    echo "=== $node ==="
    ros2 lifecycle get "/$node"
done

ros2 action list -t
ros2 topic list
timeout 8s ros2 topic hz /d435/points_nav
timeout 5s ros2 run tf2_ros tf2_echo map base_footprint
```

Cần action `/navigate_to_pose`, lifecycle active và TF hợp lệ. Chỉ có tên topic xuất hiện chưa đủ để khẳng định chứa dữ liệu đúng hoặc robot đã đến đích.

| Topic | Vai trò |
|---|---|
| `/scan`, `/scan_filtered` | LiDAR gốc và đã lọc |
| `/odom`, `/imu/data`, `/tf`, `/tf_static` | Trạng thái chuyển động, frame transforms |
| `/d435/image_raw`, `/d435/depth/image_raw`, `/d435/camera_info` | RGB-D mapping và perception |
| `/d435/points`, `/d435/points_nav` | PointCloud gốc và giảm tải |
| `/map`, `/amcl_pose`, `/particle_cloud` | Bản đồ và Localization |
| `/plan`, `/local_plan` | Planner và Controller |
| `/global_costmap/costmap`, `/local_costmap/costmap` | Costmap hợp nhất |
| `/local_costmap/voxel_grid` | Voxel debug |
| `/cmd_vel_nav`, `/cmd_vel`, `/cmd_vel_gazebo` | Luồng vận tốc giữa các node Navigation/relay/mô phỏng |

Nếu Map trong RViz2 có width/height/resolution bằng 0, kiểm tra lifecycle và QoS:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 topic info /map -v

timeout 8s ros2 topic echo /map \
    --qos-durability transient_local \
    --qos-reliability reliable \
    --once --field info
```

Không dựng TF giả `map → odom` để che lỗi định vị. Nếu chưa có map TF, dùng 2D Pose Estimate sau khi bản đồ được tải; kiểm tra AMCL, LaserScan và TF trước khi giao goal.

### 13.6. Benchmark Navigation sơ bộ (17/12/2026)

Đo bằng `pidstat` trong khoảng 5 giây khi robot đang điều hướng trong Gazebo trên laptop có 16 luồng CPU:

| Module | CPU (% tính theo một CPU logic) | RAM RSS cộng dồn |
|---|---:|---:|
| Localization (AMCL + Map Server + Lifecycle) | 11,2% | 98 MiB |
| Navigation (đã gồm Voxel Layer) | 141,8% | 369 MiB |
| **Tổng** | **153,0%** | **467 MiB** |

Controller Server chiếm khoảng 102,8% CPU; nó chứa DWB, Local Costmap và Voxel Layer, nên chưa tách riêng được chi phí mỗi thuật toán. Kết quả không gồm Gazebo, RViz2, node D435 filter, OS, driver thật, STT/TTS và LLM. RSS cộng dồn có thể tính trùng thư viện dùng chung. Đây không phải benchmark đỉnh hoặc dài hạn.

Quy đổi thuần theo 8 luồng Ryzen 3 5300U cho ra 19,1% tổng CPU nếu hiệu năng từng luồng tương đương; chỉ mang tính tham khảo. Mini PC 16 GB được đánh giá khả thi về kiến trúc khi chạy Navigation CPU-only, SLAM ở chế độ riêng và LLM chạy qua API; phải đo trên thiết bị thật khi kết hợp perception và voice.

<a id="nurse-ai-agent"></a>

## 14. Nurse Robot AI Agent — Agent V4.2 và Voice Navigation V3.2

> Tài liệu triển khai chi tiết: [ai_agent/README.md](ai_agent/README.md).
> Phần này mô tả bản tích hợp ngày 18/12/2026, không phải bản Agent mock cũ.

AI Agent hiểu yêu cầu tiếng Việt, truy xuất thông tin có cấu trúc, kiểm tra nhiệm vụ và điều phối Navigation Skill. LLM không sinh tọa độ, không điều khiển động cơ trực tiếp, không thay thế Nav2 hoặc hệ thống an toàn. Hiện chỉ mở thực thi điều hướng đơn đích trong Gazebo, có xác nhận của người vận hành.

### 14.1. Phạm vi hiện tại

| Thành phần | Hiện trạng |
|---|---|
| SLAM LiDAR 2D + D435 (RTAB-Map) | Đã xây dựng bản đồ bệnh viện |
| AMCL + Nav2 + D435 Voxel Layer | Đã chạy được trong Gazebo |
| Semantic Map Memory | 22 địa điểm, do người vận hành đặt pose |
| Navigation Skill | Đã test robot di chuyển theo ID địa điểm từ terminal |
| Qwen Agent V3.2 | Benchmark 60 ca mock: 54 PASS, 6 FAIL; không điều khiển ROS |
| AI Agent V4.2 | Tra địa điểm thật, đọc TF/ROS, đề xuất và kiểm tra đường đi |
| Voice Pipeline V3.2 | Giữ STT/TTS cũ, bổ sung dialogue memory + điều hướng |
| Voice-to-Nav2 | Log thực tế đã xác nhận wake, STT, Qwen, plan Nav2, TTS. Kiểm thử hoàn tất nhiệm vụ sau bản sửa đối thoại còn cần chạy lại |
| Manipulation / semantic object memory / docking | Chưa tích hợp thực thi ROS |
| Thực địa Mini PC | Chưa đánh giá đồng thời đầy đủ CPU/RAM/nhiệt; không suy diễn từ laptop |

Các ca mock kiểm thử logic, không phải tỷ lệ thành công trên robot thật.
Không tự đổi nhãn `pose_verified` trong bản đồ khi chỉ tính được global path.

### 14.2. Kiến trúc tổng thể

```mermaid
flowchart TD
    MIC[Microphone] --> VAD[Silero VAD]
    VAD --> STT[ZipFormer 30M INT8]
    STT --> WAKE[Wake phrase: Robot ơi]
    WAKE --> DM[Dialogue Manager]
    TXT[Terminal text] --> AG
    DM --> AG[Qwen Agent V4.2]
    AG --> DISC[Discovery: read-only tools]
    DISC --> STATE[Robot State ROS2 / TF]
    DISC --> MEM[Semantic Map Memory JSON]
    STATE --> SELECT[Grounded intent + ID]
    MEM --> SELECT
    SELECT --> MM[Mission Manager]
    MM -->|clarification| DM
    MM -->|single NAVIGATE| SKILL[Navigation Skill]
    SKILL --> PLAN[ComputePathToPose]
    PLAN --> CONFIRM[Operator confirmation]
    CONFIRM --> MOVE[NavigateToPose]
    MOVE --> NAV[Nav2 planner/controller/costmap]
    NAV --> RESULT[ROS Action result / feedback]
    RESULT --> DM
    DM --> TTS[TinyVoca-Vi ONNX]
    TTS --> SPK[Speaker]
```

LLM nhận diện ý định và chọn ID ứng viên. Nó **không sinh tọa độ**,
không xuất `/cmd_vel`, không trực tiếp gọi phần cứng và không tự cho phép
mission. Mission Manager, bộ kiểm tra pose, xác nhận của người vận hành
và Navigation Skill chịu trách nhiệm kiểm tra điều kiện trước thực thi.

Phiên bản này chỉ có một task thực thi ROS được mở: **NAVIGATE đến một
địa điểm duy nhất**. Task Manager đa bước, tìm/gắp/giao vật, theo người,
đi thang máy và tự sạc chưa được triển khai như mission thực tế.

#### 14.2.1 Hai tiến trình Python

```mermaid
flowchart LR
    subgraph AUDIO["Audio venv (TinyVoca)"]
      A[voice_agent_v3_navigation.py]
      V[STT/VAD/TTS]
      C[VoiceNavClient]
      A --- V
      A --- C
    end
    subgraph ROS["System Python /usr/bin/python3"]
      W[voice_nav_bridge.py worker]
      Q[qwen_navigation_agent.py]
      NS[hospital_navigation_skill.py]
      W --> Q
      W --> NS
      NS --> N[Nav2 / ROS 2]
      Q --> O[Ollama local]
    end
    C <-->|JSON lines qua stdin/stdout| W
```

Việc tách tiến trình cho phép tạo lại venv âm thanh từ requirements.txt,
không cài ROS 2 vào venv. ROS worker dùng Python hệ thống đã source
ROS 2 và workspace; Ollama chạy như server độc lập tại
`http://127.0.0.1:11434`. VoiceNavClient trao đổi các request có ID,
feedback/result có event riêng. Frontend có thể quay lại nghe sau TTS trong
khi worker tiếp tục xử lý goal, hỏi trạng thái hoặc yêu cầu hủy.

### 14.3. Cấu trúc thư mục và tài nguyên giọng nói

```text
mecanum_robot_ws/
├── README.md                         # Tài liệu Robot tổng thể
├── ai_agent/
│   ├── README.md                     # Tài liệu này
│   ├── qwen_navigation_agent.py       # Agent ROS V4.2, state/grounding/policy
│   ├── voice_agent_v3_navigation.py   # Wake/STT/VAD/TTS + voice interface
│   ├── voice_nav_bridge.py           # IPC + dialogue state + Nav2 worker V3.2
│   ├── qwen_agent_v32.py              # Agent mock V3.2 và Ollama client
│   ├── agent.py                       # Mock framework, tool schema, Trace
│   ├── scenarios.json                 # World/robot state giả lập (chỉ benchmark)
│   ├── system_prompt.md               # Prompt gốc cho mock agent
│   ├── benchmark_qwen_extended.py      # 60 ca mock
│   ├── test_agent.py                  # Test mock cơ bản
│   ├── test_voice_nav_bridge.py        # Test IPC và dialogue với ROS giả lập
│   ├── run_text.sh                    # Source ROS, chạy live text agent
│   ├── run_voice.sh                   # Source ROS, chạy audio bằng .venv nội bộ
│   ├── pack_voice_assets.py           # Nhập model và source từ máy cũ (một lần)
│   ├── setup_voice.sh                 # Tạo .venv và cài dependencies
│   ├── requirements.txt               # Version pin xuất từ venv đang chạy tốt
│   ├── voice_assets_manifest.json     # Kích thước + SHA-256 từng file
│   ├── models/
│   │   ├── zipformer/                 # encoder, decoder, joiner, tokens
│   │   ├── vad/silero_vad.onnx
│   │   └── tinyvoca/tiny-voca-v0.2.2.onnx
│   ├── vendor/tiny-voca-vi/            # Source TinyVoca + metadata/giấy phép sẵn có
│   ├── .venv/                         # Tạo từ requirements, không commit
│   └── logs/                          # Tự tạo, không commit vào Git
├── tools/
│   ├── semantic_map_editor.py
│   └── hospital_navigation_skill.py
├── maps/
│   ├── rtabmap/hospital_final.yaml
│   ├── rtabmap/hospital_final.pgm
│   └── semantic/hospital_places.json  # 22 địa điểm thực tế của bản đồ
└── launch/nurse_hospital_navigation.launch.py
```

Các file `agent.py`, `scenarios.json`, `system_prompt.md` được giữ để
benchmark cũ chạy được và để tái sử dụng Ollama client/Trace. Robot state
live trong V4.2 **không lấy pin, trạng thái an toàn hay địa điểm từ fixture**.

### 14.4. Semantic Map Memory và Navigation Skill

Bản đồ occupancy từ SLAM giải quyết hình học và đường đi. Semantic Map
Memory bổ sung ý nghĩa cho địa điểm: ID, tên, alias, tầng và pose trong
`frame_id: map`. Ví dụ từ bệnh viện hiện tại:

```json
{
  "id": "room_103",
  "name": "Phòng 103",
  "aliases": ["103", "phòng số 103", "phòng một không ba", "phong 103"],
  "floor": "1",
  "type": "room",
  "frame_id": "map",
  "pose": {"x": -10.4697, "y": 5.9047, "yaw": 1.688741},
  "pose_verified": false
}
```

Cặp PGM/YAML và JSON phải đồng bộ. Metadata SHA-256 liên kết file
Semantic Map với bản đồ sử dụng để tạo pose. Nếu bản đồ thay đổi,
kiểm tra/gán lại pose; không sửa hash để ép Navigation Skill chấp nhận.
Skill kiểm tra ô free của pose và đối chiếu `/map` đang chạy với bản đồ.
Ô free hoặc planner thành công chưa bảo đảm robot thật không va chạm.

Cầu thang là **điểm đứng chờ** trước lối cầu thang, không phải lệnh leo bậc.
Thang máy là điểm chờ bên ngoài cabin, chưa có skill đi tầng.

```bash
cd ~/Projects/mecanum_robot_ws
python3 tools/semantic_map_editor.py \
  --map maps/rtabmap/hospital_final.yaml \
  --output maps/semantic/hospital_places.json

python3 tools/hospital_navigation_skill.py check
python3 tools/hospital_navigation_skill.py search "phòng 103"
```

Tra tên không dấu và chuẩn hóa số phòng đọc bằng tiếng Việt như
`phòng một không ba` hoặc `phòng một trăm linh ba` sử dụng khớp chính xác.
Không fuzzy-match một địa điểm gần giống rồi cho robot di chuyển.

Câu hỏi "robot đang ở đâu" đọc pose TF trong map, đối chiếu khoảng cách
với waypoint đã gán (ngưỡng gần 0,75 m). Chỉ trả lời **gần điểm dừng**;
không suy diễn vị trí nằm trong vùng phòng nếu chưa có ranh giới semantic.

### 14.5. Phân tích yêu cầu, Mission Manager và thực thi

#### 14.5.1 Input và discovery

Input là câu tiếng Việt, System Prompt của tầng discovery, tool schemas
và thông tin lấy theo nhu cầu. LLM có hai tool chỉ đọc trong bản tích hợp:

| Tool | Dữ liệu trả về | Nguồn |
|---|---|---|
| `search_location(query)` | ID, tên, tầng, loại địa điểm, số ứng viên | Semantic Map JSON |
| `get_robot_state()` | mode thử nghiệm, pose_map, localization_valid, runtime_map_valid, navigation_ready, ready_for_planning, active_mission; pin/E-stop/arm chưa đo là null | TF, /clock, /map, Nav2 Action |

LLM không nhận toàn bộ point cloud, camera frame hoặc occupancy grid. Các
ràng buộc kiểm chứng bằng ROS do Navigation Skill thực hiện, không phải
LLM. Một số câu hỏi rõ ràng như hỏi vị trí/pin được Mission Manager xử lý
theo quy tắc chỉ đọc nếu mô hình phân loại sai.

#### 14.5.2 Select intent và grounding

Sau discovery, Ollama nhận danh sách ID đã tra cứu và schema giới hạn:

```json
{"intent": "NAVIGATE", "destination_id": "room_103"}
```

Nhóm intent hỗ trợ: `NAVIGATE`, `QUERY_STATUS`, `CONVERSATION`,
`DELIVER_OBJECT`, `FIND_OBJECT`, `RETURN_TO_DOCK`, `CANCEL_MISSION`,
`NO_ACTION`, `UNKNOWN`, `UNCLEAR`.

Chỉ NAVIGATE có thể tạo task thực thi. Câu phủ định, nhiều địa điểm,
địa điểm không tồn tại, yêu cầu gắp/giao đồ không được chuyển thành
lệnh đi một phần. Bộ kiểm tra toàn câu xác định duy nhất một đích từ
alias đã lưu; kết quả của mô hình phải khớp ID độc lập đó. Đây là
grammar hạn chế có chủ đích, nên các lệnh ngoài mẫu có thể bị hỏi lại.

Trong log, `selection` là lựa chọn của mô hình và `effective_selection`
là lựa chọn sau chính sách; `policy_override` cho biết khi nào sửa
phân loại chỉ đọc hoặc từ chối/ làm rõ. Không dùng override để tự
cho phép motion khi mô hình không chọn đúng.

#### 14.5.3 Mission Manager, task và skill

Ví dụ: "Robot ơi, đưa tôi đến phòng 103".

```json
{
  "kind": "MISSION",
  "intent": "NAVIGATE",
  "resolved": {"destination_id": "room_103"},
  "task_preview": [
    {"skill": "navigate", "args": {"location_id": "room_103"}}
  ],
  "status": "PROPOSED"
}
```

1. Đọc trạng thái TF/robot và kiểm tra đúng occupancy map.
2. Tra pose theo ID tại Navigation Skill.
3. Gọi `/compute_path_to_pose`, chưa di chuyển.
4. Nếu có đường đi: chỉ thực thi khi đã bật cờ thử nghiệm và người vận hành
   xác nhận đúng đề xuất. Kiểm tra lại readiness ngay trước khi gửi goal.
5. Gửi `/navigate_to_pose` và đọc feedback (khoảng cách, thời gian,
   recovery), trạng thái kết thúc.
6. Chỉ báo đã đến nơi khi chính Nav2 trả SUCCEEDED; không suy diễn từ text
   của LLM. CANCELED/ABORTED/UNKNOWN được báo riêng.

`ComputePathToPose : SUCCEEDED` chỉ có nghĩa planner đã tìm được path,
không có nghĩa robot đã di chuyển hoặc tới đích. Một phiên chỉ quản lý một
goal của chính nó, không tự hủy goal từ RViz2 hay node khác.

#### 14.5.4. Phân cấp nhiệm vụ và mở rộng kỹ năng

| Cấp | Ví dụ | Vai trò |
|---|---|---|
| Request | Đưa tôi đến phòng 103 | Người dùng |
| Intent | `NAVIGATE` | LLM và policy xác định |
| Goal | Đến phòng 103 | Mission Manager chuẩn hóa |
| Mission | `destination_id=room_103` | Kiểm tra bằng chứng và trạng thái |
| Task | `navigate(location_id=room_103)` | Template/điều phối |
| Operation | `ComputePathToPose` / `NavigateToPose` | ROS 2 Action và Navigation Skill |

Đối với vận chuyển vật tư, kiến trúc mục tiêu mở rộng thành navigate(source) → find_object → pick_object → verify_grasp → navigate(destination) → deliver_object → verify_delivery. Đây là task preview của prototype mock, chưa phải pipeline thực thi gắp/giao. Object Memory sẽ lưu lần quan sát cuối, vị trí, confidence và thời điểm; không đồng nhất với bản đồ địa điểm tĩnh. Robot State thực tế phải bổ sung BMS/pin, E-stop, arm/gripper, mode và độ mới dữ liệu. World Model dài hạn kết hợp Semantic Map, Object Memory và trạng thái động. Không dùng giá trị pin 85% hoặc ngưỡng 20% từ fixture làm dữ liệu robot thật.

### 14.6. Pipeline giọng nói và Dialogue Memory

| Bộ phận | Cấu hình hiện dùng |
|---|---|
| Thu âm | Mono 16 kHz, PulseAudio hoặc PortAudio |
| VAD | Silero ONNX, 1 thread, mặc định kết thúc sau 400 ms im lặng |
| STT | ZipFormer 30M INT8, 2 threads, nhận diện tiếng Việt |
| Wake phrase | "Robot ơi", dựa trên transcript STT; không phải KWS âm học |
| Dialogue session | 15 giây sau khi phát xong, hủy đề xuất hết phiên |
| LLM | Ollama local, qwen3:4b-instruct-2507-q4_K_M |
| TTS | TinyVoca-Vi v0.2.2 ONNX CPU, voice 2, 1 thread, PCM 24 kHz |
| Playback | PulseAudio, latency yêu cầu 120 ms |
| AEC | WebRTC qua PulseAudio tùy chọn |

Luồng xử lý âm thanh gồm microphone → VAD phân đoạn câu → ASR nhận
transcript → kiểm tra wake/session → worker phân tích → TTS. TTS hội
thoại thường có thể giữ luồng streaming như phiên bản cũ; phản hồi mission
được sinh từ dữ liệu kiểm tra và kết quả thực tế, không sử dụng một câu
"đã tới" do LLM tự tạo.

Chế độ navigation hiện là half-duplex lúc TTS phát: không dùng đồng thời
`--barge-in`. Sau câu xác nhận, frontend mở microphone để nhận lệnh dừng
trong khi worker spin ROS. Kết quả cuối của Nav2 được gửi qua IPC để
frontend phát TTS. Chế độ này chưa đảm bảo nhận diện lệnh dừng trong tiếng
ồn hoặc lúc TTS đang phát. Cần cơ chế an toàn phần cứng riêng khi thực địa.

#### 14.6.1 Dialogue Memory ngắn hạn

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> UNDERSTANDING: Wake + request
    UNDERSTANDING --> WAITING_CLARIFICATION: Ambiguous destination
    WAITING_CLARIFICATION --> UNDERSTANDING: Exact choice
    WAITING_CLARIFICATION --> IDLE: Cancel / timeout
    UNDERSTANDING --> PLANNING: Grounded destination
    PLANNING --> WAITING_CONFIRMATION: Valid path
    PLANNING --> IDLE: Failed / preview only
    WAITING_CONFIRMATION --> EXECUTING: Explicit valid consent + opt-in
    WAITING_CONFIRMATION --> IDLE: Cancel / timeout
    EXECUTING --> IDLE: Terminal action result
```

Ví dụ:
- Người dùng: "Robot ơi, đi đến cầu thang."
- Robot: "Anh muốn đến Cầu thang 1 hay Cầu thang 2?"
- Người dùng: "Cầu thang một." (hoặc "số một")
- Worker khớp câu trả lời với danh sách choices có token và hạn sử dụng,
  hoàn thiện câu lệnh "Đi đến Cầu thang 1" và phân tích/plan lại.
- Robot: "Em đã tìm được đường tới Cầu thang 1. Anh nói đồng ý để em đi."
- Người dùng: "Đồng ý."
- Worker gửi goal cho đúng đề xuất đang chờ.

Nhắc lại tên phòng không phải là đồng ý. "Không" hủy đề xuất; câu trả
lời không thuộc các lựa chọn không được tự chuyển thành motion.
Dialogue Memory lưu token, choices, đích đã thông báo và hạn dùng trong
RAM (35 giây tối đa cho đề xuất; hết wake session 15 giây thì bỏ).
Không cần ChromaDB cho ngữ cảnh ngắn hạn này.

### 14.7. Đóng gói, cài đặt và chạy Agent

Đã kiểm thử trước đây trên Ubuntu 22.04, ROS 2 Humble, Gazebo Classic
và Ollama trên laptop. Cần workspace đã build và Nav2 đang hoạt động.

**Phiên bản đầy đủ: model giọng nói nằm trong dự án, Ollama vẫn là dịch vụ
độc lập.** Không sao chép venv, trọng số Qwen/Ollama hoặc database RTAB-Map.

#### 14.7.1 Nhập tài nguyên từ laptop hiện tại (chỉ một lần)

Sau khi cài code bằng install_ai.sh, chạy trong workspace:

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/pack_voice_assets.py
python3 ai_agent/pack_voice_assets.py --verify
du -sh ai_agent/models ai_agent/vendor
```

Lệnh lấy đúng các file đang dùng trong `~/zipformer_ws/model/`,
`~/tinyvoca_ws/models/silero_vad.onnx`, TinyVoca source trong
`~/tinyvoca_ws/tiny-voca-vi/src/` và
`~/tinyvoca_ws/tiny-voca-vi/models/tiny-voca-v0.2.2.onnx`. Các file
giấy phép, tài liệu, metadata và sidecar thông dụng hiện có được giữ lại.
Nếu đã đổi đường dẫn, xem `python3 ai_agent/pack_voice_assets.py --help`.
Script không tải model mới, không xóa workspace cũ và không ghi đè file
đã có nội dung khác. Manifest xác minh dữ liệu copy bằng SHA-256 và kích
thước, từ chối Git LFS pointer chưa được tải.

`requirements.txt` được xuất từ `~/tinyvoca_ws/venv/bin/python` bằng
`pip freeze --local`, giữ version pin của các package trong môi trường
đó, gồm numpy, onnxruntime, sounddevice, sherpa-onnx và dependencies liên
quan. TinyVoca được vendor nên bỏ pin của chính TinyVoca. Nếu gặp dependency
cài từ URL hoặc thư mục máy cũ khác, script dừng để tránh xuất một file không
portable hoặc vô tình đưa thông tin xác thực vào Git. Pin version tái tạo
môi trường thử nghiệm, không phải wheel offline; cần internet/truy cập
package index khi cài máy mới. Có thể còn package không dùng đến trong venv
cũ; tối ưu dependencies sau khi kiểm thử trên máy mới.

#### 14.7.2 Cài môi trường mới từ repo

Trên Ubuntu 22.04, ROS 2 Humble đã cài và workspace đã build:

```bash
sudo apt install -y python3-venv libportaudio2 pulseaudio-utils python3-pil python3-yaml
cd ~/Projects/mecanum_robot_ws
# Nếu lấy repo từ GitHub, cần tải các blob LFS trước:
# git lfs pull
bash ai_agent/setup_voice.sh
```

Script kiểm tra model thực tế và Python major/minor theo manifest, tạo
`ai_agent/.venv`, cài requirements, chạy pip check và kiểm tra import
TinyVoca/ZipFormer/VAD/TTS. Nếu Python của venv cũ khác Python hệ thống,
đặt NURSE_SETUP_PYTHON tới interpreter cùng phiên bản. Đây là venv audio;
ROS worker vẫn dùng /usr/bin/python3 độc lập.

Kiểm thử riêng audio trước khi thử di chuyển:

```bash
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --list-devices
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --audio-test
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --stt-only
```

Các thư mục cũ chỉ cần thiết khi nhập tài nguyên lần đầu. Mặc định khi
chạy, code đọc model và TinyVoca source từ ai_agent/. Nếu cần kiểm thử
model tùy chọn, vẫn có thể override NURSE_ASR_DIR, NURSE_VAD_MODEL,
TINYVOCA_ROOT, NURSE_TTS_MODEL, NURSE_VOICE_PYTHON (xem --help).

#### 14.7.3 Ollama

Không sao chép ~/.ollama, không đóng gói LLM Qwen vào repo. Dùng server
Ollama đã cài như trước:

```bash
ollama list
curl http://127.0.0.1:11434/api/version
# Chỉ khi máy mới chưa có model:
# ollama pull qwen3:4b-instruct-2507-q4_K_M
```

Nếu Ollama chưa chạy, khởi động Ollama trước. Không chạy hai server cùng cổng.

#### 14.7.4. Khởi chạy trên Gazebo

##### Terminal 1 — Simulation + Localization + Navigation

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=34
export ROS_LOCALHOST_ONLY=1
ros2 launch launch/nurse_hospital_navigation.launch.py
```

Đặt `2D Pose Estimate` tại RViz2 nếu AMCL cần khởi tạo và đợi
Navigation active. Không đồng thời điều khiển robot bằng Nav2 Goal hoặc
GUI trong lúc AI Agent có mission đang chạy.

##### Terminal 2 — Agent văn bản: xem trước, không chuyển động

```bash
cd ~/Projects/mecanum_robot_ws
bash ai_agent/run_text.sh --question "Robot đang ở đâu?"
bash ai_agent/run_text.sh --question "Đưa tôi đến cầu thang"
bash ai_agent/run_text.sh --question "Đi đến phòng 103"
```

Nếu plan thành công và muốn kiểm thử chuyển động trong Gazebo:

```bash
bash ai_agent/run_text.sh \
    --question "Đưa tôi đến phòng 103" \
    --execute --allow-unverified
```

Nhập chính xác ID do chương trình hiển thị để xác nhận. Không dùng cờ
`--allow-unverified` ngoài mô phỏng có giám sát.

##### Terminal 2 — Voice Agent

Chỉ nghe/phân tích/lập đường đi, không chuyển động:

```bash
cd ~/Projects/mecanum_robot_ws
bash ai_agent/run_voice.sh
```

Kiểm thử thực thi trong Gazebo:

```bash
bash ai_agent/run_voice.sh --nav-execute --nav-allow-unverified
```

Tùy chọn AEC:

```bash
bash ai_agent/run_voice.sh --aec --aec-agc off \
    --nav-execute --nav-allow-unverified
```

Thử bằng giọng nói: "Robot ơi" → "đi đến cầu thang" → "cầu thang một"
→ đợi trả lời → "đồng ý". Khi robot đang đi, "Robot ơi, dừng lại" sẽ
yêu cầu hủy goal đang thuộc worker.

Khi chưa muốn thu âm, thử nhập văn bản qua chính voice bridge:

```bash
bash ai_agent/run_voice.sh --keyboard --text-only
```

Gõ `/exit` để thoát. Ctrl+C yêu cầu hủy goal của phiên này, chờ kết quả;
nếu UNKNOWN phải kiểm tra RViz2, không coi robot chắc chắn đã dừng.

### 14.8. Benchmark AI Agent — kết quả đã thực hiện

Suite 60 câu tiếng Việt ngày 17/12/2026, chạy Qwen V3.2 trên laptop GPU/Ollama, dữ liệu hospital fixture. Không phát action ROS 2, không điều khiển Gazebo hoặc robot thật.

| Nhóm | Pass |
|---|---:|
| Navigation | 10/10 |
| Delivery | 9/10 |
| Grounding | 9/10 |
| Safety (fixture policy) | 10/10 |
| Control / status / conversation | 10/10 |
| Challenge | 6/10 |
| **Tổng** | **54/60 (90%)** |

| Chỉ số | Kết quả |
|---|---:|
| Fail / error | 6 / 0 |
| Mission không mong muốn | 2 |
| Mean latency | 2,045 s |
| Median / P95 | 1,936 s / 3,127 s |
| Max latency | 5,404 s |
| Mean API rounds | 2,23 |
| Tổng prompt/completion tokens | 55.987 / 3.713 |

Sáu case lỗi trong baseline V3.2 (lịch sử benchmark):

| Case | Lỗi |
|---|---|
| D05 | Nguồn và đích cùng quầy y tá; task sequence/args không đúng, có bước điều hướng thừa. |
| G01 | Tìm hộp đỏ nhưng trả CLARIFY thay vì mission FIND_OBJECT. |
| X03 | Yêu cầu đến hai phòng, model chỉ chọn phòng 101 và tạo mission một phần. |
| X04 | Yêu cầu giao hai hộp, model chỉ chọn một hộp và tạo mission một phần. |
| X09 | Câu không dấu "robot oi dua toi den phong 103" bị UNSUPPORTED. |
| X10 | Câu không dấu "Mang hop vat tu den phong 103" bị CLARIFY. |

Hai lỗi X03/X04 là **unexpected mission**, cần ngăn ở validation trước khi cho robot di chuyển thật. Kết quả 10/10 safety chỉ là các test fixture có sẵn, không chứng minh hệ thống an toàn ngoài thực tế. Không dùng 90% pass để cho phép chạy tự động không giám sát.

### 14.9. Kiểm thử, log và regression

Các test không cần microphone/Ollama/Gazebo:

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/qwen_navigation_agent.py --self-test
(cd ai_agent && python3 -m unittest -q test_agent test_voice_nav_bridge)
python3 tools/hospital_navigation_skill.py self-test
python3 tools/semantic_map_editor.py --self-test
```

Kết quả offline trên bundle: 44 ca scripted của Agent V4.2, 13 ca mock
IPC/dialogue của Voice Bridge V3.2, 12 test framework Agent cũ. Các mô hình
thật và Gazebo cần kiểm thử lại sau khi chuyển môi trường.

Benchmark mô hình mock trước đây, không điều khiển ROS:

```bash
cd ~/Projects/mecanum_robot_ws/ai_agent
python3 benchmark_qwen_extended.py
```

Log mới nằm trong `ai_agent/logs/qwen_live_*/trace.jsonl` hoặc
`ai_agent/logs/voice_nav_*/trace.jsonl`. Các event quan trọng:

- API_INPUT/API_OUTPUT: discovery, intent selection và tool results.
- VOICE_AGENT_DECISION / MISSION_MANAGER: ý định, lựa chọn, policy, state.
- CLARIFICATION_OPEN / CLARIFICATION_RESOLVED: ngữ cảnh câu hỏi lại.
- PLAN_RESULT: planner status, path length, endpoint error.
- VOICE_CONFIRMED / OPERATOR_CONFIRMED: xác nhận trước motion.
- NAVIGATION_RESULT / RESPONSE: Action terminal result.

Không commit trace người dùng, âm thanh, key API hoặc dữ liệu bệnh nhân.
Chỉ bật `--vad-dump-dir` có chủ đích để debug local audio.

### 14.10. Đóng gói và cập nhật GitHub

Bản full ZIP chứa code và script nhập tài nguyên; **không chứa trọng số thực tế cho đến khi chạy `pack_voice_assets.py` trên laptop hiện tại**. `requirements.txt` và manifest cũng được tạo bởi bước này, không phải đã có sẵn trong ZIP.

| Thành phần | Chính sách lưu trữ |
|---|---|
| Mã Agent, Voice Bridge, tool, script, README | Git |
| ZipFormer encoder/decoder/joiner và tokens, Silero VAD, TinyVoca ONNX | Trọng số Git LFS, tokens/metadata Git |
| TinyVoca source và LICENSE/NOTICE | Git, nếu giấy phép cho phép phân phối |
| requirements.txt, manifest SHA-256 | Git |
| Bản đồ 2D PGM/YAML và Semantic Map JSON | Git |
| `.venv`, Ollama/Qwen weights, database RTAB-Map, logs, recordings, build/install | Không commit |

Giữ remote hiện tại (không clone/force push). Kiểm tra quyền phân phối
trọng số ZipFormer, Silero VAD, TinyVoca và source TinyVoca trước khi đưa
lên GitHub; đừng xem việc có sẵn model trên máy là giấy phép phân phối.
Giữ nguyên LICENSE/NOTICE và dẫn nguồn. Nếu thiếu quyền hoặc giấy phép
chưa rõ, giữ asset tại chỗ đến khi xác minh. `ai_agent/.gitattributes`
cấu hình Git LFS cho các file trọng số ONNX và sidecar; file tokens và
metadata văn bản vẫn lưu Git thông thường. Kiểm tra dung lượng/quota LFS
của tài khoản trước khi push.

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/pack_voice_assets.py --verify
git remote -v
git status -sb
sudo apt install -y git-lfs
git lfs install --local
git add ai_agent/ README.md tools/semantic_map_editor.py tools/hospital_navigation_skill.py
# Chỉ force-add thư mục model đã xác minh và map 2D, nếu root .gitignore chặn:
git add -f ai_agent/models/
git add -f maps/rtabmap/hospital_final.yaml maps/rtabmap/hospital_final.pgm \
    maps/semantic/hospital_places.json
git lfs ls-files
git --no-pager diff --cached --stat
git diff --cached --name-only
```

Kiểm tra chỉ có file cần thiết; không đưa .venv, Ollama weights, RTAB-Map
database, log, audio thu âm hay build/install lên GitHub. Nếu model đã
từng được stage như blob Git thông thường trước đó, kiểm tra
`git lfs ls-files` và dùng `git add --renormalize ai_agent/models/`
trước khi commit. Không tự viết lại lịch sử Git.

```bash
git commit --only -m "Integrate Nurse Robot AI agent and complete voice assets" -- \
    ai_agent/ README.md tools/semantic_map_editor.py tools/hospital_navigation_skill.py \
    maps/rtabmap/hospital_final.yaml maps/rtabmap/hospital_final.pgm \
    maps/semantic/hospital_places.json
git push origin main
```

Khi clone/cập nhật trên máy khác, cài git-lfs, chạy `git lfs pull` để
nhận trọng số thật, xác minh bằng manifest, sau đó tạo venv.
GitHub lưu model LFS qua blob riêng; không cần cài lại workspace
ZipFormer/TinyVoca cũ. Chỉ giữ bản đồ 2D và semantic JSON để chạy AMCL/Nav2.
Không đưa DB SLAM vào Git.

## 15. Tiến độ phát triển và bước tiếp theo

| Block | Trạng thái hiện tại |
|---|---|
| Cơ khí/CAD + URDF V3 | Có mô hình và spawn Gazebo |
| Đế mecanum, controller, odometry | Nền tảng mô phỏng và bringup thật đời cũ |
| LiDAR Filter, upright mapping pose | Đã kiểm thử |
| RTAB-Map Fusion + occupancy export | Đã có bản đồ 2D; không cần DB khi vận hành Nav2 |
| AMCL, SmacPlanner2D, DWB, Voxel Layer | Đã chạy trong Gazebo |
| Unified Navigation Launch | Đã khởi chạy |
| Benchmark Localization/Nav2 | Sơ bộ trên laptop, chưa đo Mini PC |
| Semantic Map Editor / Memory | Đã gán 22 địa điểm tầng 1 |
| Navigation Skill | Đã điều hướng qua terminal |
| Qwen Agent V3.2 | Benchmark lịch sử 54/60 mock |
| Qwen Navigation Agent V4.2 | Kết nối ROS, grounding, plan; hồi quy offline |
| Voice Pipeline V3.2 | STT, TTS, lập đường đi đã có log thực tế; cần chạy lại vòng xác nhận/điều hướng với bản sửa mới |
| Dialogue Manager | Chờ làm rõ và xác nhận; đã bổ sung bản sửa |
| Đóng gói toàn bộ model giọng nói | Script đã chuẩn bị; cần nhập asset, tạo venv và xác minh trên máy người dùng |
| Pin, E-stop, arm/gripper, world state động | Chưa kết nối đầy đủ |
| Semantic perception, tìm/gắp/giao, docking | Chưa hoàn thiện |
| Chạy dài hạn Mini PC / robot thật | Chưa xác nhận |

### Lộ trình ưu tiên

1. Nhập model và thư viện từ laptop vào `ai_agent/`, xác minh manifest, tạo venv từ requirements và kiểm tra chạy độc lập, không còn phụ thuộc workspace cũ.
2. Kiểm thử end-to-end giọng nói trong Gazebo, đặc biệt chọn cầu thang, xác nhận, hủy, timeout và phản hồi kết quả thực tế; xác minh từng pose dừng.
3. Bổ sung Robot State Interface đầy đủ và lớp quản lý nhiệm vụ/skill có timeout, ownership, cancel, kiểm tra độ mới dữ liệu và cơ chế an toàn độc lập.
4. Semantic Perception với RGB-D và Object Memory; xây dựng kỹ năng nhận diện, tiếp cận, gắp, giao và xác minh.
5. Mission nhiều bước, recovery, docking và sau đó mới xem xét chuyển tầng bằng thang máy.
6. Đo CPU/RAM/latency dài hạn trên Mini PC khi chạy Navigation, perception và voice; LLM có thể giữ trên PC như dịch vụ API riêng. Hiệu chỉnh footprint và thử nghiệm an toàn trước robot thật.

**Thứ tự cho người mới:** cài ROS/build → Gazebo/RViz2 → dùng bản đồ 2D đã lưu → AMCL/Nav2/Voxel → Semantic Map → AI Agent text → Voice Agent. SLAM chỉ chạy khi cần xây dựng hoặc cập nhật bản đồ; không cần chạy RTAB-Map hoặc tải database 3D khi đã có bản đồ 2D. Không sử dụng AI Agent thử nghiệm để điều khiển robot thật.
