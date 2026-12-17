# Leap Motion V1 — Real-time Depth Filtering PATCH

Cập nhật **đúng file đang dùng**: `src/leap_stereo_camera/tools/leap_depth_live.py`.
Không sửa `leap_capture.py`, calibration YAML, ROS 2 hay các launch file.

**Mục đích:** giảm nhấp nháy disparity/depth khi camera và cảnh gần như cố định,
loại bớt kết quả matching không tin cậy. Không cam kết tăng tầm đo quang học.

## 1. Cài đặt (Ubuntu / workspace)

```bash
cd ~/Projects/mecanum_robot_ws
cp src/leap_stereo_camera/tools/leap_depth_live.py \
   src/leap_stereo_camera/tools/leap_depth_live.py.backup
unzip -o ~/Downloads/leap_depth_live_filtered_patch.zip -d .
source .venv_leap/bin/activate
```

## 2. Chạy đúng cấu hình hiện tại (ND=256)

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.8 \
  --num-disparities 256 \
  --block-size 5 \
  --min-depth 0.12 \
  --max-depth 1.50 \
  --max-fps 12 \
  --temporal-window 5 \
  --temporal-gate-px 1.5 \
  --spatial-window 3 \
  --spatial-gate-px 2.0
```

Khi chạy lệnh này: spatial+temporal bật, kiểm tra trái–phải **tắt mặc định** để
hạn chế mất vùng ảnh và tốc độ ở ND=256. Nhấn **`l`** trong cửa sổ để bật/tắt
left–right consistency, hoặc thêm `--lr-check` vào câu lệnh.

### Chạy thiên về khoảng cách xa

Nếu trường nhìn bị đen nhiều ở ND=256, thử ND=64 hoặc 96 **với cảnh có disparity
nằm trong dải đó**. `numDisparities` thấp hơn giảm vùng biên tìm kiếm mất dữ liệu,
nhưng không thể đo một vật rất gần có disparity lớn hơn dải tìm kiếm.

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.8 --num-disparities 64 --block-size 5 \
  --min-depth 0.12 --max-depth 1.50 --max-fps 12 \
  --temporal-window 5 --spatial-window 3
```

## 3. Phím điều khiển

- `t`: bật/tắt temporal median (lịch sử tối đa 5 frame; kích thước tùy CLI)
- `f`: bật/tắt spatial edge-aware median
- `l`: bật/tắt left–right consistency (đo lại cả chiều ngược, **có thể giảm FPS**)
- `1`,`2`,`3`,`4`: ND=64/96/128/192
- `[`, `]`: alpha -/+0.1
- `c`: RAW/CLAHE; `s`: lưu ảnh+dữ liệu; `h`: trợ giúp; `q`: thoát

**Quan trọng:** Mỗi lần thay `alpha`, ND, contrast, LR hoặc spatial, chương trình
xóa lịch sử temporal để không trộn số đo từ các cấu hình khác nhau. Khi có
đứt quãng khung hình > 0,75 s, lịch sử cũng được đặt lại.

## 4. Xử lý tín hiệu

1. **StereoSGBM**: `uniquenessRatio=10`, `speckleWindowSize=75`, `speckleRange=1`
   (mặc định mới, có thể chỉnh bằng cờ CLI).
2. **L/R check tùy chọn**: tính right matcher với disparity âm, đối chiếu
   `d_left(x,y) + d_right(x - d_left, y) ≈ 0`, threshold 1,5 px.
3. **Spatial**: masked 3×3 median, chỉ dùng các lân cận khác disparity ≤2 px,
   không điền các pixel đã mất số đo.
4. **Temporal**: median 5 frame disparity, nhưng chỉ áp dụng khi pixel **hiện tại
   hợp lệ** và chênh lệch với trung vị lịch sử ≤1,5 px. Khi cảnh thay đổi lớn,
   giữ phép đo hiện tại chứ không cố kéo về số đo cũ.
5. **Depth**: `Z = fx * rectified_baseline / disparity`, lọc dải độ sâu; pixel
   không hợp lệ giữ `NaN`, hiển thị màu đen.

**Cảnh báo:** Các frame KHÔNG được bù chuyển động. Khi camera gắn lên robot đang
chạy, temporal median có thể làm mờ chuyển động. Nếu thử trên robot đang di
chuyển: dùng `--temporal-window 1` để tắt, hoặc tạm thời bấm `t`. Depth
chưa được chứng thực cho tránh va chạm.

## 5. Kiểm thử KHÔNG cần Leap Motion

```bash
python src/leap_stereo_camera/tests/test_leap_depth_live_synthetic.py
python src/leap_stereo_camera/tests/test_leap_depth_filtering.py
```

Các bài test kiểm tra ảnh stereo tổng hợp với depth 0,25 m; L/R check;
median theo thời gian; giữ vật thể mới khi chuyển động; không tạo depth ảo tại
pixel thiếu; kích thước 640×240; reset lịch sử khi đổi tham số.

Kiểm thử tổng hợp không chứng minh phép đo camera ngoài đời chính xác.
