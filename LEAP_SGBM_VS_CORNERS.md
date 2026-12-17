# StereoSGBM versus chessboard-corner geometry — Leap Motion V1

This is a **read-only diagnostic** for the existing `src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml`. It **does not** modify `stereo_core.py`, calibration or camera settings.

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate
python src/leap_stereo_camera/tests/test_sgbm_corner_diagnostic.py
python src/leap_stereo_camera/tools/diagnose_sgbm_vs_corners.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --input datasets/leap_stereo/calibration \
  --pair 000011 \
  --alphas 0.0 0.5 0.7 \
  --num-disparities 64 96 128 192 \
  --output datasets/leap_stereo/sgbm_corner_diagnostics
```

Interpretation:
- **sparse_disparity**, **sparse_depth_m**: direct *indexed corner* matches after rectification, not StereoSGBM. Still based on calibration and **not** independent ground truth.
- **corner_matches**: among 35 chessboard corners, the number with a positive dense SGBM disparity near that coordinate.
- **corner_abs_err_med**: median absolute difference in disparity (pixels) between indexed corner geometry and dense SGBM at the same image location. Smaller is better.
- **near_upper**: percentage of positive SGBM disparities within 8 pixels of the search-range ceiling. High values (especially with implausibly short depth) suggest a boundary/mismatching problem.
- **valid**: raw SGBM positives within remap-valid pixels, not metric-depth accuracy.

The same world surface can map to **different pixel locations** for each `alpha`. Whole-image depth medians across alphas cannot be compared as the same physical points.

**Do not use this data for autonomous collision avoidance.** Validate distance against a physical measurement on a separate textured object.
