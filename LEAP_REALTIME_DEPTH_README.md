# Leap Motion V1 — test Depth Map thời gian thực

Bản PATCH bổ sung chương trình mới, **không chỉnh sửa** `leap_capture.py`,
`stereo_core.py`, ROS 2 launch hay file YAML hiệu chuẩn cũ.

## Yêu cầu

- Ubuntu, Ultraleap Hand Tracking Service đang chạy, Leap Motion V1 kết nối.
- Workspace: `~/Projects/mecanum_robot_ws`.
- `.venv_leap` đã cài LeapC Python bindings, `numpy`, `opencv-python`, `PyYAML`.
- Đã có `src/leap_stereo_camera/tools/leap_capture.py` từ bản PATCH thu IR.
- Đã có `src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml`
  (kết quả baseline khoảng 41.93 mm, RMS khoảng 0.407 px).

## 1. Giải nén

```bash
cd ~/Projects/mecanum_robot_ws
unzip -o ~/Downloads/leap_realtime_depth_patch.zip -d .
source .venv_leap/bin/activate
```

## 2. Chạy Depth Map trực tiếp

Chỉ bật một chương trình LeapC thu camera tại một thời điểm. Thoát `leap_capture.py`
nếu nó còn đang chạy.

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.7 \
  --num-disparities 96 \
  --block-size 5 \
  --min-depth 0.12 \
  --max-depth 1.20 \
  --max-fps 12
```

Cửa sổ 2×2 gồm **Left IR (rectified)**, **Right IR (rectified)**,
**Disparity (px)** và **Depth (m)**. Vùng đen = không có giá trị depth hợp lệ.
Màu đỏ = gần, màu xanh = xa, theo thang cố định 0.12–1.20 m.

Giữ bàn cờ hoặc vật có họa tiết ở khoảng cách 20–50 cm để bắt đầu.

## Phím thao tác

| Phím | Chức năng |
|---|---|
| `q` hoặc `Esc` | Thoát |
| `s` | Lưu cùng cặp IR gốc + dashboard PNG + disparity/depth dạng `.npy` |
| `c` | Chuyển Raw / CLAHE để so sánh |
| `1` | `numDisparities=64` |
| `2` | `numDisparities=96` (khuyên dùng cho thử nghiệm ở ~20 cm) |
| `3` | `numDisparities=128` |
| `4` | `numDisparities=192` (vật rất gần, có thể mất vùng biên) |
| `[` / `]` | Giảm / tăng `alpha` 0.1 |
| Nhấp chuột vào vùng Depth (góc dưới bên phải) | Hiện chiều sâu trung vị trong vùng 7×7 quanh pixel |

Vùng chữ nhật xanh ở Depth Map là ROI giữa ảnh, được tính chiều sâu trung vị.
Nếu thiếu texture hoặc bị phản xạ IR, depth có thể thành `--` (không đo được).

Snapshots mặc định ở `datasets/leap_stereo/live_depth/`.
Chương trình luôn lưu ảnh IR gốc, không lưu ảnh CLAHE đè lên ảnh gốc.

## 3. Replay để thử giao diện mà không cần camera

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --replay-dir datasets/leap_stereo/ruler_validation \
  --max-fps 3
```

Replay các ảnh `left_*.png` và `right_*.png`, tự lặp lại.
**Replay không phải đo thời gian thực từ phần cứng.**

## 4. Kiểm thử tính toán offline

```bash
python src/leap_stereo_camera/tests/test_leap_depth_live_synthetic.py
```

Kết quả kiểm thử trên ảnh tổng hợp: disparity 64 px, tiêu cự 400 px,
baseline 40 mm → depth đúng 0.25 m. **Không chứng minh độ chính xác phần cứng**.

## 5. Giới hạn kỹ thuật

- Cặp ảnh lấy từ cùng một `LeapC ImageEvent`, buffer được copy bên trong callback.
- Callback không chạy SGBM hoặc UI: thread giao diện lấy frame **mới nhất**, bỏ các frame cũ
  nếu CPU không xử lý kịp. Vì vậy FPS xử lý thấp hơn FPS camera là bình thường.
- Độ sâu tính bởi `Z=fx_rect * baseline_rect / disparity` (mét).
- Trong công cụ này, `minDisparity=0` và `numDisparities` thay đổi khi bấm phím.
- Chất lượng phụ thuộc hiệu chuẩn, độ sáng IR, độ tương phản, góc nhìn,
  thời gian phơi sáng và khoảng cách. Depth từ Leap V1 hiện **chưa được kiểm chứng đủ**
  để dùng cho collision avoidance hoặc điều hướng an toàn.
- Không bắt buộc chạy ROS 2 và **không cần thay đổi firmware Leap Motion**.
