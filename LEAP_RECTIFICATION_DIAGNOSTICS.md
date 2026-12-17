# Leap Motion V1: kiểm tra ảnh rectification và phạm vi disparity

Chương trình chỉ đọc YAML hiệu chuẩn và một cặp ảnh IR, không thay đổi file cũ.

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
unzip -o ~/Downloads/leap_rectify_diagnostics_patch.zip -d .
python src/leap_stereo_camera/tools/compare_rectify_alpha.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --input datasets/leap_stereo/calibration \
  --pair 000011 \
  --num-disparities 192 \
  --output datasets/leap_stereo/alpha_diagnostics
```

Chương trình thử `alpha=0`, `0.5`, `1.0` với cùng ảnh; báo tiêu cự rectified, phần ảnh có ánh xạ hợp lệ, độ lệch epipolar, điểm depth hợp lệ, và ngưỡng khoảng cách thấp nhất theo dải disparity. Xuất ảnh rectified / disparity / depth và `.npy` cho mỗi alpha.

Để kiểm tra thêm tiền xử lý ảnh chỉ tại thời điểm matching:

```bash
python src/leap_stereo_camera/tools/compare_rectify_alpha.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --input datasets/leap_stereo/calibration \
  --pair 000011 --num-disparities 192 --contrast clahe \
  --output datasets/leap_stereo/alpha_diagnostics_clahe
```

**Không chọn cấu hình chỉ dựa trên phần trăm depth hợp lệ.** Kiểm tra độ ổn định của depth ở vùng vật có khoảng cách đo bằng thước và chất lượng rectification. Sai số epipolar theo pixel thay đổi theo focal length đầu ra; nên so sánh cả tỷ số error/fx.

**Lưu ý:** Calibration ảnh đã thu chưa phải kiểm thử độc lập. Hãy đánh giá lại bằng các cặp ảnh mới với vật thể ở khoảng cách đã đo.
