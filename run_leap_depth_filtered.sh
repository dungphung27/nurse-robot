#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source .venv_leap/bin/activate
python src/leap_stereo_camera/tools/leap_depth_live.py \
  --calibration src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml \
  --alpha 0.8 --num-disparities 256 --block-size 5 \
  --min-depth 0.12 --max-depth 1.50 --max-fps 12 \
  --temporal-window 5 --temporal-gate-px 1.5 \
  --spatial-window 3 --spatial-gate-px 2.0 "$@"
