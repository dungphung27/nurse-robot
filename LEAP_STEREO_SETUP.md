# Leap Motion V1 → Stereo IR → Rectification → Disparity → Depth → PointCloud2

**Dành cho** `~/Projects/mecanum_robot_ws`, Ubuntu, ROS 2 Humble, Leap Motion Controller V1 (`lsusb: f182:0003`).

## Nguyên tắc dự án

- Mã do chúng ta viết nằm hoàn toàn ở `src/leap_stereo_camera/` trong workspace; không tham chiếu `~/Downloads` trong runtime.
- Không sửa URDF robot, Gazebo Hospital World hoặc `hospital.launch.py`. Sensor V1 được thử riêng trước.
- Các binary/driver LeapC **là dependency hệ thống** cần cài cho Ubuntu (giống ROS2/Gazebo), không được sao chép firmware hoặc thư viện độc quyền lên GitHub.
- Không flash firmware LeapUVC. Đọc ảnh IR qua **LeapC ImageEvent**, không phải UVC webcam.
- Process dùng Leap SDK chạy trong `.venv_leap` riêng. Node `rclpy` chạy bằng **Python ROS 2 hệ thống**; truyền ảnh PNG lossless qua TCP `127.0.0.1:18933` để tránh lỗi xung đột dependency Python.
- Chưa hiệu chuẩn thì **chỉ xuất ảnh IR**, tuyệt đối không công bố Depth Map theo mét giả.

## 1. Áp dụng PATCH

Tải `leap_stereo_ws_patch.zip` về máy và giải nén vào workspace. File zip được tổ chức theo đường dẫn tương đối:

```bash
cd ~/Projects/mecanum_robot_ws
unzip -o ~/Downloads/leap_stereo_ws_patch.zip -d .
find src/leap_stereo_camera -maxdepth 3 -type f | sort
```

## 2. Kiểm tra driver đang có

Không cần cài thêm nếu máy đã có LeapC và service tương thích:

```bash
lsusb -d f182:0003
systemctl list-unit-files | grep -iE 'leap|ultraleap'
systemctl status ultraleap-hand-tracking-service --no-pager 2>/dev/null || true
ldconfig -p | grep -i leap
ls -l /usr/include/LeapC.h /usr/lib/ultraleap-hand-tracking-service/libLeapC.so 2>/dev/null
```

Nếu chưa có SDK: dự án cộng đồng `ohora23/leap-motion-linux-revival` đã thử thành công trên V1 + Ubuntu 24.04. Ubuntu 22.04/Humble trên máy bạn **cần kiểm tra riêng**; các link Wayback và bộ binary có thể thay đổi, nên **đọc script trước khi dùng `sudo`**. Mã nguồn tham chiếu có thể tải vào **thư mục `third_party/` ngay trong workspace**:

```bash
cd ~/Projects/mecanum_robot_ws
mkdir -p third_party

git clone https://github.com/ohora23/leap-motion-linux-revival.git \
    third_party/leap-motion-linux-revival

git clone https://github.com/ohora23/leapc-python-bindings.git \
    third_party/leapc-python-bindings

sed -n '1,260p' third_party/leap-motion-linux-revival/install.sh
```

Nếu đã xem xét và chấp nhận license của SDK nhị phân và nội dung script, làm theo hướng dẫn của repository để cài **system driver + udev**. Không chạy `install.sh` khi chưa kiểm tra nội dung. **Không đưa `.deb`, binary LeapC hay `.venv_leap` lên GitHub.**

## 3. Tạo Python venv riêng cho Leap SDK

Tài liệu binding `leapc-python-bindings` hỗ trợ cách build như sau. `LeapC.h`/`libLeapC.so` phải hiện hữu trên hệ thống:

```bash
cd ~/Projects/mecanum_robot_ws
python3 -m venv .venv_leap
source .venv_leap/bin/activate

python -m pip install --upgrade pip wheel build
python -m pip install -r third_party/leapc-python-bindings/requirements.txt
python -m pip install PyYAML

cd third_party/leapc-python-bindings
python -m build leapc-cffi
python -m pip install leapc-cffi/dist/leapc_cffi-0.0.1-*.whl
python -m pip install -e leapc-python-api
cd ~/Projects/mecanum_robot_ws

python -c 'import leap, leapc_cffi, cv2, numpy, yaml; print("Leap Python bindings OK")'
```

Nếu source binding thay đổi phiên bản `.whl`, dùng đúng tên file nằm trong `leapc-cffi/dist/`. `third_party/` nằm trong workspace nhưng việc quản lý / commit mã bên thứ ba cần tôn trọng license và giữ nguồn; **thư mục driver có thể được lấy theo hướng dẫn và pin commit**.

> Nếu service không chạy, đọc `journalctl -u ultraleap-hand-tracking-service -n 50 --no-pager`. Thông báo không có thiết bị có thể do udev/permissions; `lsusb` **không** chứng minh truy cập ảnh SDK đã thành công.

## 4. Kiểm tra 2 ảnh IR thật (chưa ROS 2)

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/leap_capture.py \
  --no-stream --preview --max-fps 15
```

Cửa sổ hiển thị `LEFT | RIGHT`. Di chuyển một vật nhỏ trước camera và kiểm tra **hai góc nhìn khác nhau**.

- `q`: thoát.
- Nếu không có ảnh: kiểm tra service, log và `ImageEvent`.
- Nếu Python báo `ImageEvent has <2 images>`: bản SDK/driver chỉ cấp một ảnh, phải giải quyết trước khi dùng stereo.
- Nếu ảnh lặp lại hoặc quá đen: kiểm tra ánh sáng IR, thiết bị và độ tương phản. Đừng nhầm dữ liệu hand landmarks với depth.

## 5. Build ROS 2 và truyền 2 ảnh IR

**Terminal 1: ROS receiver** (cần `python3-opencv python3-numpy python3-yaml`):

```bash
# Không để (.venv) / (.venv_leap) trước lệnh ROS
 deactivate 2>/dev/null || true
sudo apt install -y python3-opencv python3-numpy python3-yaml
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select leap_stereo_camera
source scripts/setup/sim_env.sh
ros2 launch leap_stereo_camera leap_stereo.launch.py
```

**Terminal 2: LeapC sender** (dùng `.venv_leap`, không import `rclpy`):

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/leap_capture.py \
  --host 127.0.0.1 --port 18933 --preview --max-fps 20
```

**Terminal 3: kiểm tra ROS 2** (trong Domain 31 của `sim_env.sh`):

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
ros2 topic list | grep /leap
ros2 topic hz /leap/left/image_raw
ros2 topic echo /leap/left/camera_info --once
```

Bạn có thể xem ảnh bằng:

```bash
sudo apt install -y ros-humble-rqt-image-view
ros2 run rqt_image_view rqt_image_view
```

Chọn `/leap/left/image_raw` và `/leap/right/image_raw`.

**Ở giai đoạn chưa calibration, không có `/leap/depth` hoặc `/leap/points` được publish.** Đó là hành vi đúng.

## 6. Thu ảnh hiệu chuẩn 2 camera

Dừng sender trước đó (Ctrl+C). In bàn cờ có đủ độ tương phản **trong ảnh IR**, ví dụ 7×5 **góc trong**, và đo cạnh ô thật (mét) bằng thước. Đặt bảng ở **nhiều góc, hướng và khoảng cách**, sao cho cả hai camera cùng nhìn thấy, lưu ~20–40 cặp để chọn >=12 cặp tốt.

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/leap_capture.py \
  --no-stream --preview \
  --save-dir datasets/leap_calibration_pairs \
  --max-fps 15
```

Nhấn `s` để lưu **cùng thời điểm** hai ảnh `left_XXXX.png` / `right_XXXX.png`, `q` thoát.

Ví dụ nếu bàn cờ có **thực sự** 7×5 góc trong và **cạnh ô đo được 20 mm**:

```bash
python src/leap_stereo_camera/tools/calibrate_stereo.py \
  --input datasets/leap_calibration_pairs \
  --output src/leap_stereo_camera/config/leap_v1_calibrated.yaml \
  --cols 7 --rows 5 --square-m 0.020
```

Thay `0.020` bằng giá trị đo thực của bạn! Báo cáo trả `RMS`, baseline, và `T_x`. Nếu `RMS` lớn hoặc baseline bất hợp lý, thu ảnh tốt hơn; **không ép thủ công baseline 40 mm** để trông hợp lý.

> Lưu ý: ống kính Leap V1 góc rộng mạnh; calibration chessboard standard `cv2.calibrateCamera` có thể không mô hình hóa hết méo ảnh, đặc biệt ở biên. Phải đo lỗi epipolar thực tế trên ảnh rectified. Nếu kết quả kém, chuyển sang mô hình fisheye hoặc sử dụng distortion map của LeapC.

## 7. Bật Depth Map và PointCloud2 thực sự

**Terminal 1:**

```bash
cd ~/Projects/mecanum_robot_ws
# Thoát venv Python trước khi chạy ROS
 deactivate 2>/dev/null || true
source scripts/setup/sim_env.sh
ros2 launch leap_stereo_camera leap_stereo.launch.py \
  calibration:="$PWD/src/leap_stereo_camera/config/leap_v1_calibrated.yaml" \
  num_disparities:=96 cloud_stride:=4
```

**Terminal 2:**

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/leap_capture.py \
  --preview --max-fps 20
```

**Terminal 3:**

```bash
source ~/Projects/mecanum_robot_ws/scripts/setup/sim_env.sh
ros2 topic hz /leap/depth
ros2 topic echo /leap/points --once
rviz2
```

Trong RViz2, chọn **Fixed Frame = `leap_left_optical_frame`** và thêm display **PointCloud2** với topic `/leap/points`. Không yêu cầu TF của robot lúc này.

ROS topic:

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/leap/left/image_raw` | sensor_msgs/Image mono8 | IR trái |
| `/leap/right/image_raw` | sensor_msgs/Image mono8 | IR phải |
| `/leap/left/camera_info` | CameraInfo | K=0 nếu chưa hiệu chuẩn |
| `/leap/right/camera_info` | CameraInfo | K=0 nếu chưa hiệu chuẩn |
| `/leap/left/image_rect` | Image mono8 | IR trái sau chỉnh méo/căn hàng |
| `/leap/right/image_rect` | Image mono8 | IR phải sau chỉnh méo/căn hàng |
| `/leap/disparity` | Image 32FC1 | Disparity tính pixel, NaN nếu invalid |
| `/leap/depth` | Image 32FC1 | Chiều sâu **mét**, NaN nếu invalid |
| `/leap/points` | PointCloud2 xyz | Point cloud trong `leap_left_optical_frame` |

Giới hạn ban đầu: `min_depth_m=0.12`, `max_depth_m=1.50`, cloud stride 4, ROS receiver xử lý tối đa 20Hz; điều chỉnh theo sai số đo thực tế. `ImageEvent` dùng timestamp từ máy khi nhận callback, không phải hardware-exposure timestamp; chưa phù hợp fusion chính xác với LiDAR khi robot đang chạy nhanh. Không dùng PointCloud này cho tránh va chạm an toàn khi chưa kiểm chứng định lượng.

## 8. Bài kiểm tra không cần thiết bị (đã chạy trong môi trường tạo mã)

```bash
python3 src/leap_stereo_camera/tests/test_synthetic_stereo.py
```

Đây là test **ảnh giả lập**, không phải đo chính xác Leap Motion thật. Kết quả kỳ vọng với disparity 12 px, fx 240px, baseline 0.04m là `depth ≈ 0.8 m`.

## 9. Khắc phục lỗi thường gặp

- `ModuleNotFoundError: numpy` trong ROS: đã chạy ROS bằng `.venv_leap`/`.venv`; thoát venv, kiểm tra `/usr/bin/python3` và `python3-numpy`.
- Không có image callbacks: kiểm tra `ultraleap-hand-tracking-service`, udev, `PolicyFlag.Images`, số ảnh trong `ImageEvent`.
- ROS receiver không thấy sender: chỉ `127.0.0.1:18933`, chạy receiver trước sender, cùng máy.
- Calib thất bại: bảng không có tương phản IR, ít góc quan sát, ảnh nhòe, không đủ cặp ảnh đồng bộ.
- Stereo depth âm/trống: có thể đảo thứ tự left/right, calibration sai, quá ít texture hoặc object quá xa.
- Bản đồ depth không ổn định: công thức disparity nhạy với độ sâu; không tự suy ra 3D vật bị che.
- Sau này chuyển sang camera RGB-D: giữ package này làm thí nghiệm phụ, không ép Leap V1 làm cảm biến hành lang.

## 10. Kiểm thử thực tế đề xuất

Đặt mặt phẳng phẳng cách camera 0.20, 0.30, 0.40, 0.50, 0.70, 1.00m (đo thước). Tại mỗi điểm, lấy >=30 frame, báo median depth, MAD, số pixel hợp lệ và sai số so với thước. Thử cả bề mặt có texture/ít texture và vật mảnh. Chỉ quyết định tích hợp vào robot sau khi báo cáo được **độ chính xác và độ phủ độ sâu**.

### Nguồn tham khảo
- LeapC image policy, event: https://docs.ultraleap.com/api-reference/tracking-api/leapc-guide/images.html
- Linux V1 ImageEvent + CFFI buffer: https://github.com/ohora23/leap-motion-linux-revival
- SDK Python binding: https://github.com/ohora23/leapc-python-bindings
- ROS2 stereo precedent (Foxy, tham khảo): https://github.com/TaISLab/leap_motion

**Ghi chú dữ liệu rectified:** Ngoài `camera_info` gốc, khi đã hiệu chuẩn có thêm `/leap/left/camera_info_rect` và `/leap/right/camera_info_rect`, dùng projection `P1/P2` tương ứng với `image_rect`.
