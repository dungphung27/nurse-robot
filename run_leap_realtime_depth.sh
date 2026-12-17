#!/usr/bin/env bash
set -euo pipefail
cd "$HOME/Projects/mecanum_robot_ws"
source .venv_leap/bin/activate
exec python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.7 --num-disparities 96 --block-size 5 \
  --min-depth 0.12 --max-depth 1.20 --max-fps 12 "$@"
