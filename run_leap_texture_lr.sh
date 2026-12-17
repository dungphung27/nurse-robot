#!/usr/bin/env bash
set -euo pipefail
cd "$HOME/Projects/mecanum_robot_ws"
source .venv_leap/bin/activate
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
