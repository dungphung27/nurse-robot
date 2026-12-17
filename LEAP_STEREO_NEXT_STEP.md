# Leap Motion V1 — Stereo rectification + offline depth check

This is an **offline diagnostic**, not a production depth driver. It reads raw `left_*.png` and `right_*.png` and runs the same `stereo_core.py` as the ROS receiver.

## Install (from `~/Projects/mecanum_robot_ws`)

```bash
unzip -o ~/Downloads/leap_stereo_rectify_inspection_patch.zip -d .
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/inspect_stereo_depth.py --help
```

## Test an existing calibration pair

```bash
python src/leap_stereo_camera/tools/inspect_stereo_depth.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --input datasets/leap_stereo/calibration \
  --pair 000011 \
  --output datasets/leap_stereo/inspection
```

The program writes `pair_000011_rectified.png` (green horizontal epipolar lines), `pair_000011_disparity.png`, `pair_000011_depth.png`, native `.npy` arrays, and `pair_000011_cloud.ply`. It prints RMS-independent epipolar corner errors and depth validity.

**Interpretation**: 0.407 px stereo RMS and 41.9 mm baseline are promising, but the separate median epipolar residual of 1.696 px must be visually checked, and an independent ruler test is required. Depth maps may be sparse or wrong. `--max-depth` defaults to 1.5 m.

## New validation samples (recommended)

Capture a **new** pair while holding a textured board at 0.30, 0.50 and 0.80 m with measured distances from the camera location (not from the board's center or laptop screen). Put the target near the center, click the preview, press `s`; ensure it prints `[SAVED]` and pairs.csv grows. Run the offline command with that new pair suffix. These new images must not be among the 33 training/calibration pairs.

## Existing ROS 2 launch (only after image-level validation)

Launch **without activating the Leap venv**:

```bash
cd ~/Projects/mecanum_robot_ws
source scripts/setup/sim_env.sh
ros2 launch leap_stereo_camera leap_stereo.launch.py \
  calibration:="$PWD/src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml"
```

In a second terminal, use `.venv_leap` and run the existing `leap_capture.py --preview --max-fps 15` **without `--no-stream`**. Verify `/leap/depth` and `/leap/points` before opening RViz. Leap Motion USB timestamps are wall-clock; do not set `use_sim_time=true` for the live Leap sensor without an explicit clock alignment approach.
