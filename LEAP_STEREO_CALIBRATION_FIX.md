# Leap Motion V1: fix corner order before stereo calibration

The existing 7x5 inner-corner checkerboard (8x6 squares) is 180-degree symmetric. Its corners can be indexed from opposite physical origins by `cv2.findChessboardCornersSB`. Per-camera calibration can show low RMS while stereo fitting fails. The new script checks **relative** corner axes for each simultaneous left/right pair and, if needed, reverses the right corner order (`corners[::-1]`). It uses the intrinsic matrices from the existing YAML and keeps the original unchanged. OpenCV confirms that a same-parity (w,h) pattern has this ambiguity.

## Run (inside the ROS workspace)

```bash
cd ~/Projects/mecanum_robot_ws
source .venv_leap/bin/activate

python src/leap_stereo_camera/tools/stereo_recalibrate_checked.py \
  --input datasets/leap_stereo/calibration \
  --intrinsics src/leap_stereo_camera/config/leap_v1_calibrated.yaml \
  --output src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --cols 7 --rows 5 --square-m 0.020 \
  --diagnostics datasets/leap_stereo/calibration_diagnostics
```

*Do not overwrite the previous `leap_v1_calibrated.yaml`.* The corrected calibration is saved **only if** stereo RMS <=2 px and resulting baseline is between 20 and 65 mm. Those are preliminary sanity gates, not a guarantee of correct depth.

Diagnostics show green marker at grid index 0 and red at last index in both views; check that markers designate the **same physical corner** of the board. Both images originate in the same LeapC image event according to the capture program.

## Interpretation

- `right-order reversals=N`: count of detected left/right mismatches corrected in code.
- `[PAIR] ... PnP_baseline=...`: independent per-image right-from-left translation estimate; repeated frames should give close results.
- `[FIT]`: stereo reprojection RMS, estimated baseline, median/p90 rectified vertical epipolar error.
- `[REJECT]`: no YAML written; do not run metric depth from this calibration.
- `f_x/f_y` near 2: investigate LeapC raw image pixel aspect and `LEAP_IMAGE_PROPERTIES.x_scale/y_scale` before interpreting it as a defective calibration. This script does not rescale pixels.

## If it still rejects

1. Check the visual diagnostics and compare board corners across left/right images. Ensure each image is an unchanged *raw* 640x240 frame (not an image stretched during display, no CLAHE saved for calibration).
2. Confirm printed squares are really 20 mm (measure using a ruler), and the board is flat.
3. Try a **non-180-symmetric** board: e.g. **8x5 inner corners (9x6 squares)**. The old images of a 7x5 board cannot be re-used with this different pattern. For OpenCV's checkerboard detector, different parity inner-corner dimensions make the physical origin distinguishable.
4. If severe wide-angle distortion remains, compare OpenCV fisheye calibration and/or use the LeapC SDK's published distortion maps. Do not assume an ordinary pinhole model describes all raw pixels.
5. Independently validate distances with a physical ruler and known objects before feeding any new YAML to ROS 2 or obstacle avoidance.

## Testing the geometry code, offline

```bash
python src/leap_stereo_camera/tests/test_corner_order_v2.py
```

This synthetic test does *not* validate your physical hardware, SDK, or recorded camera images.
