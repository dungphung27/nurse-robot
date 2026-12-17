# Leap Motion V1 — Depth Live V3: LR + Texture Confidence

Bản cập nhật cho workspace `~/Projects/mecanum_robot_ws` (Ubuntu, `.venv_leap`).

## Mục tiêu

Giảm một phần điểm stereo ghép sai do bề mặt IR thiếu chi tiết, **trước khi** chuyển disparity thành depth. Không lấp các pixel invalid, không đổi calibration, không sửa callback LeapC.

### Các bước xử lý

1. Ảnh stereo LeapC -> `cv2.remap` stereo rectification.
2. StereoSGBM trái -> phải.
3. Nếu `--lr-check`: StereoSGBM phải -> trái; loại pixel không nhất quán.
4. Nếu `--texture-check`: đánh giá từng cặp pixel theo `x_R = round(x_L - disparity)`; tại **cả hai camera** đều phải đạt:
   - Độ lệch chuẩn cường độ trong cửa sổ 7×7 >= `texture-min-std` (mặc định 5 trên ảnh 8-bit).
   - Gradient ngang trung bình trong cửa sổ >= `texture-min-grad-x` (mặc định 1 intensity/pixel).
5. Tùy chọn spatial/temporal median; chỉ trên các điểm hiện tại đã hợp lệ.
6. Lọc depth 0.12–1m (hoặc theo CLI); không tô màu điểm invalid.

**Lưu ý:** Texture là tiêu chí heuristic, không phải xác suất hay bảo đảm độ sâu đúng. Bề mặt trơn thật có thể bị loại, bề mặt lặp lại có thể vẫn ghép sai. LR có thể tạo false negative trên phần che khuất. Những vùng đen phải coi là UNKNOWN, không phải khoảng trống an toàn.

## Cài đặt

```bash
cd ~/Projects/mecanum_robot_ws
cp src/leap_stereo_camera/tools/leap_depth_live.py \
   src/leap_stereo_camera/tools/leap_depth_live.py.backup
unzip -o ~/Downloads/leap_depth_texture_lr_v3_patch.zip -d .
source .venv_leap/bin/activate
```

## Chạy cấu hình đang dùng (LR ON, Temporal OFF, Spatial OFF)

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.9 \
  --num-disparities 64 \
  --block-size 5 \
  --min-depth 0.12 \
  --max-depth 1.00 \
  --max-fps 12 \
  --lr-check \
  --texture-check \
  --texture-window 7 \
  --texture-min-std 5.0 \
  --texture-min-grad-x 1.0 \
  --temporal-window 1 \
  --spatial-window 0
```

Muốn thử cấu hình cũ của bạn (alpha 0.8, ND 256), chỉ thay hai giá trị đó; tuy nhiên ND 256 sẽ tạo biên tìm kiếm không hợp lệ rất rộng ở trái ảnh và không phù hợp cho mục tiêu đo xa.

## Các phím

- `l`: bật/tắt Left–Right Consistency.
- `x`: bật/tắt Texture Confidence để so sánh trực tiếp trên cùng cảnh.
- `-` / `=`: giảm/tăng ngưỡng local standard deviation mỗi 1 đơn vị; không đổi ngưỡng gradient.
- `v`: đổi ô dưới trái từ disparity sang quality mask (màu **xanh lá** depth accepted, **tím** rejected LR, **cam** rejected texture, **xanh lam** loại bởi dải depth, đen là invalid khác).
- `t` / `f`: bật/tắt Temporal/Spatial; có thể bật ngay cả khi khởi động với `--temporal-window 1 --spatial-window 0`.
- `1`/`2`/`3`/`4`: ND 64/96/128/192; `[`/`]`: alpha; `c`: CLAHE/raw; `s`: save; `q`: quit.

Terminal in: `raw=..% LRkept=..% TEXkept=..% TEXrejected=..% valid=..%`.
`TEXrejected` là phần trăm bị loại bởi texture **trên các pixel đã qua LR**, không phải trên toàn ảnh. `TEXkept` là phần trăm trên toàn ảnh.

`save` sinh ảnh sensor gốc trái/phải, ảnh giao diện, `depth_m.npy`, `disparity_px.npy`, `quality_class.npy`.

## Cách đánh giá cải thiện

1. Giữ **camera và cảnh đứng yên**, chọn vật thể cách 20 cm, 50 cm, 1 m; dùng bảng có hoa văn không lặp lại để so.
2. LR ON, T OFF, S OFF; chạy `x` bật/tắt trên cùng cảnh. Quan sát FPS, tỷ lệ điểm depth hợp lệ và độ chính xác so với thước.
3. Bật `v` để xem camera loại pixel ở đâu; giảm `texture-min-std` từ 5 xuống 3 nếu loại cả người/vật thể thật; thử tăng lên 7–9 nếu background giả vẫn còn.
4. **Không chọn bộ lọc chỉ vì ít pixel hơn**. Nếu một vật cản thật biến mất, ngưỡng lọc quá mạnh cho mục tiêu đó.
5. Nếu phông nền có nhiều hoa văn bị ghép nhầm, texture check **không đủ**; cần đánh giá trực tiếp tính chính xác stereo, điều kiện chiếu sáng, biên độ tin cậy chi phí matching, và kiểm tra ở các mốc khoảng cách thực.

## Test offline không cần Leap

```bash
python src/leap_stereo_camera/tests/test_texture_confidence.py
python src/leap_stereo_camera/tests/test_leap_depth_filtering.py
python src/leap_stereo_camera/tests/test_leap_depth_live_synthetic.py
```

Kiểm thử tổng hợp KHÔNG xác nhận FPS/chất lượng trên phần cứng của bạn.

## Rollback

```bash
cp src/leap_stereo_camera/tools/leap_depth_live.py.backup \
   src/leap_stereo_camera/tools/leap_depth_live.py
```
