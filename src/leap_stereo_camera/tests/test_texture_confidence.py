#!/usr/bin/env python3
"""Deterministic CPU-only tests for the live texture confidence gate."""
import importlib.util
from pathlib import Path
import tempfile
import time

import numpy as np
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'leap_depth_live.py'
spec = importlib.util.spec_from_file_location('leap_depth_live', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def get_pipe(tmp):
    w, h, focal, baseline = 640, 240, 400.0, .04
    K = [[focal, 0, w/2], [0, focal, h/2], [0, 0, 1]]
    conf = dict(image_width=w, image_height=h,
                K1=K, K2=K, D1=[0]*5, D2=[0]*5,
                R=np.eye(3).tolist(), T_m=[[-baseline], [0], [0]])
    cal = tmp / 'synthetic_calibration.yaml'
    cal.write_text(yaml.safe_dump(conf), encoding='utf-8')
    return mod.LiveStereoDepth(cal, alpha=.7, num_disparities=96,
                min_depth=.10, max_depth=1.2,
                lr_check=True, texture_check=True,
                temporal_window=1, spatial_window=0,
                texture_window=7, texture_min_std=5.0,
                texture_min_grad_x=1.0)


def test():
    with tempfile.TemporaryDirectory() as d:
        pipe = get_pipe(Path(d))
        rng = np.random.default_rng(18)
        left = rng.integers(0, 256, (240, 640), dtype=np.uint8)
        right = np.zeros_like(left)
        right[:, :-64] = left[:, 64:]  # 64px true disparity
        disp_guess = np.full_like(left, 64.0, dtype=np.float32)
        good = pipe.texture_consistency_mask(left, right, disp_guess)
        assert good.shape == (240, 640)
        assert good[30:200, 200:580].mean() > .99, 'textured region should pass'
        flat_left = np.full_like(left, 70, dtype=np.uint8)
        flat_right = np.full_like(right, 70, dtype=np.uint8)
        flat_mask = pipe.texture_consistency_mask(flat_left, flat_right, disp_guess)
        assert flat_mask.sum() == 0, 'flat region must fail'
        flat_right[:, :] = right
        flat_mask2 = pipe.texture_consistency_mask(flat_left, flat_right, disp_guess)
        assert flat_mask2.sum() == 0, 'both sides must show texture'
        # Strongly textured left image + a region of uniformly gray right image
        # should be masked at corresponding xR=xL-64.
        right_patch = right.copy()
        right_patch[80:160, 180:240] = 90
        patch_gate = pipe.texture_consistency_mask(left, right_patch, disp_guess)
        assert not patch_gate[100:140, 260:290].any(), 'right correspondence is flat'
        # Actual SGBM+LR+texture pipeline on deterministic synthetic pair.
        start = time.perf_counter()
        l, r, disp, depth = pipe.compute(left, right)
        elapsed = time.perf_counter()-start
        region = depth[40:200, 260:520]
        region = region[np.isfinite(region)]
        assert len(region) > 25000, f'not enough valid matches {len(region)}'
        assert abs(float(np.median(region))-.25) < .015, 'depth should be 0.25m'
        assert pipe.last_stats['texture_valid'] <= pipe.last_stats['lr_valid']
        assert pipe.last_quality.shape == (240, 640)
        assert pipe.last_quality.dtype == np.uint8
        # Switching texture check resets history, and does not change camera geometry.
        pipe.history.append(np.ones((1, 1), dtype=np.float32))
        original_fx = pipe.fx
        pipe.set_texture_check(False)
        assert len(pipe.history) == 0 and pipe.fx == original_fx
        pipe.set_texture_check(True)
        pipe.set_texture_min_std(6.)
        assert len(pipe.history) == 0
        # Visual inspector renders without any camera or GUI device.
        dash = mod.Dashboard(pipe.width, pipe.height, pipe.min_depth, pipe.max_depth)
        dash.show_quality = True
        view, _, _ = dash.compose(l, r, disp, depth, fps=10,
                                   frame_num=2, pipeline=pipe)
        assert view.shape == (34+2*240+94, 2*640, 3)
        print(f'PASS texture confidence: pass true texture, reject flat both/one side, '
              f'correct xR=xL-d, shape 640x240, 0.250m depth, mask display. '
              f'one synthetic compute {elapsed:.3f}s')

if __name__=='__main__':
    test()
