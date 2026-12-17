# Leap Motion V1 — V4 finer texture thresholds

This patch changes only `src/leap_stereo_camera/tools/leap_depth_live.py` and adds a self-test. It builds on the V3 texture/LR script and preserves the original calibration file.

## Why TEX=0 still removed ~62.5% of LR candidates

The V3 `-` key changed only the local intensity standard-deviation threshold (`std`) from 5 to 0. The **horizontal gradient threshold (`gradX`) remained at 1.0**. Both gates must pass in both rectified IR views. Hence the 0 displayed on screen did not mean the texture filter was disabled.

## V4 changes

- Default texture parameters reduced from `std=5.0` and `gradX=1.0` to `std=1.0` and `gradX=0.2` (used only when `--texture-check` is enabled).
- `-` / `=` change STD down/up by **0.25**.
- `,` / `.` change GradX down/up by **0.10**.
- HUD displays both live thresholds: `TEX std=... gradX=...`.
- Both thresholds cannot go below zero. Setting **both to 0.0** makes the texture evidence gate permissive, similar to `x` toggling it off; it does **not** guarantee correct depth.
- `l` toggles Left-Right consistency, `v` shows Quality Mask, other V3 keys unchanged.

## Install

```bash
cd ~/Projects/mecanum_robot_ws
cp src/leap_stereo_camera/tools/leap_depth_live.py \
   src/leap_stereo_camera/tools/leap_depth_live.py.before_v4
unzip -o ~/Downloads/leap_texture_threshold_v4_patch.zip -d .
source .venv_leap/bin/activate
```

## Start with permissive but nonzero texture thresholds

```bash
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.9 --num-disparities 64 --block-size 5 \
  --min-depth 0.12 --max-depth 1.00 --max-fps 12 \
  --lr-check --texture-check \
  --texture-min-std 0.5 --texture-min-grad-x 0.1 \
  --temporal-window 1 --spatial-window 0
```

Run tests:

```bash
python src/leap_stereo_camera/tests/test_texture_confidence.py
python src/leap_stereo_camera/tests/test_texture_threshold_v4.py
```

Observe depth-valid rate, wrong distant measurements, and FPS on the same fixed scene. A looser gate raises **coverage**, potentially increasing false matches. Depth remains unverified beyond previous ruler tests; never treat invalid/unknown as empty space for robot collision avoidance.
