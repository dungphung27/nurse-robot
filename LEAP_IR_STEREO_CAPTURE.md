# Leap Motion V1 — xem đồng thời hai camera IR và lưu cặp ảnh đồng bộ

Đây là patch cho `~/Projects/mecanum_robot_ws`. Áp dụng vào `src/leap_stereo_camera/tools/leap_capture.py` có sẵn từ patch `leap_stereo_ws_patch.zip`. Không chỉnh sửa ROS/Gazebo, URDF hoặc SDK/firmware.

## 1. Áp dụng

```bash
cd ~/Projects/mecanum_robot_ws
cp -a src/leap_stereo_camera/tools/leap_capture.py src/leap_stereo_camera/tools/leap_capture.py.bak
unzip -o ~/Downloads/leap_ir_stereo_capture_patch.zip -d .
```

## 2. Chạy camera (không cần ROS)

Đóng cửa sổ `live_visualizer.py` cũ (`q`) để quan sát kết quả rõ ràng. Trong terminal:

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python -c 'import leap, leapc_cffi, cv2, numpy; print("SDK ready")'
python src/leap_stereo_camera/tools/leap_capture.py \
  --no-stream \
  --preview \
  --view clahe \
  --max-fps 15 \
  --save-dir datasets/leap_stereo/ir_pairs
```

Sau khi chạy, màn hình xuất hiện hai ảnh:

```text
+----------------------+----------------------+
| LEFT / image[0]      | RIGHT / image[1]     |
| (ảnh IR thứ nhất)    | (ảnh IR thứ hai)     |
+----------------------+----------------------+
```

Phím: **`c`** đổi chế độ hiển thị `clahe` → `raw` → `auto`; **`s`** lưu đồng thời hai ảnh gốc; **`q` hoặc Esc** thoát.

Đặt một bàn tay/đồ vật có hoa văn ở khoảng **20–30 cm** phía trên mặt kính thiết bị. Hai ảnh phải cùng xuất hiện vật nhưng lệch góc nhìn; thử đưa vật qua lại để so sánh. Cảnh quá xa/tối có thể làm hai ảnh gần như đen.

**Lưu ý**: `image[0]` và `image[1]` là hai kênh LeapC. Nhãn LEFT/RIGHT là quy ước ban đầu của phần mềm; phải xác nhận hướng vật lý và thứ tự camera khi hiệu chuẩn. Không có dữ liệu depth/metre ở bước này.

## 3. Kiểm tra ảnh đã lưu

Nhấn `s` một vài lần. Chương trình tạo:

```text
datasets/leap_stereo/ir_pairs/
├── left_000000.png
├── right_000000.png
├── left_000001.png
├── right_000001.png
└── pairs.csv
```

- Mỗi cặp được sao chép từ **cùng một callback `ImageEvent`** (không ghép hai frame được đọc vào hai thời điểm khác nhau).
- `left_*.png` và `right_*.png` là **mono8 nguyên bản, lưu PNG lossless**. Chế độ CLAHE/AUTO chỉ dùng để dễ xem; không thay đổi tập ảnh hiệu chuẩn.
- `pairs.csv` ghi `host_timestamp_ns`, timestamp SDK nếu API cung cấp, số sự kiện và tên file tương ứng. Timestamp host là **thời gian nhận dữ liệu**, không phải timestamp chụp phần cứng được đồng bộ với LiDAR.
- Tên file tự tăng khi chạy lại nên không ghi đè cặp cũ.

Kiểm tra bằng:

```bash
find datasets/leap_stereo/ir_pairs -maxdepth 1 -name 'left_*.png' | wc -l
find datasets/leap_stereo/ir_pairs -maxdepth 1 -name 'right_*.png' | wc -l
head -n 4 datasets/leap_stereo/ir_pairs/pairs.csv
```

## 4. Test mã nguồn không cần thiết bị

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tests/test_ir_pair_capture.py
python src/leap_stereo_camera/tests/test_tcp_protocol.py
```

## 5. Bước sau

Thu 20–40 cặp ảnh bàn cờ có kích thước ô đo bằng thước để thực hiện stereo calibration. Do kính góc rộng và ảnh IR ít texture, bước hiệu chuẩn có thể khó. Phải kiểm tra chất lượng rectification trước khi bật `/leap/depth` và `/leap/points`.

**Cấu trúc tự chứa**: mã và ảnh lưu trong workspace; chỉ cài SDK/driver là dependency hệ thống. Khuyến nghị giữ ảnh thử nghiệm/bàn cờ dưới `datasets/` trong workspace, nhưng không commit dữ liệu ảnh dung lượng lớn lên GitHub nếu chưa cần.
