#!/usr/bin/env python3
"""Regression: gradient and STD gates are independent and may be relaxed live."""
import importlib.util
import tempfile
from pathlib import Path
import numpy as np
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'leap_depth_live.py'
spec = importlib.util.spec_from_file_location('leap_depth_live', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

with tempfile.TemporaryDirectory() as td:
    p = Path(td) / 'calibration.yaml'
    K = [[400, 0, 320], [0, 400, 120], [0, 0, 1]]
    p.write_text(yaml.safe_dump(dict(image_width=640, image_height=240,
        K1=K, K2=K, D1=[0]*5, D2=[0]*5,
        R=np.eye(3).tolist(), T_m=[[-.04], [0], [0]])))
    pipe = mod.LiveStereoDepth(p, alpha=.7, num_disparities=96,
        texture_check=True, temporal_window=1, spatial_window=0,
        texture_min_std=5.0, texture_min_grad_x=1.0)
    # Low-contrast but horizontally textured pair, shifted by 32px.
    yy, xx = np.indices((240, 640))
    left = (125 + 1.5*np.sin(xx/4) + 1.0*np.sin(yy/5)).astype(np.uint8)
    right = np.zeros_like(left)
    right[:, :-32] = left[:, 32:]
    disparity = np.full((240, 640), 32, np.float32)
    strict = pipe.texture_consistency_mask(left, right, disparity)
    pipe.history.append(np.ones((240, 640), np.float32))
    pipe.set_texture_min_std(.5)
    assert len(pipe.history) == 0, 'threshold change must reset history'
    pipe.set_texture_min_grad_x(.10)
    relaxed = pipe.texture_consistency_mask(left, right, disparity)
    assert relaxed.shape == (240, 640)
    area = np.s_[20:220, 100:560]
    assert relaxed[area].sum() >= strict[area].sum()
    pipe.set_texture_min_std(0.0)
    pipe.set_texture_min_grad_x(0.0)
    permissive = pipe.texture_consistency_mask(left, right, disparity)
    assert permissive[area].all(), 'both zero should turn off the texture criterion'
    for attr, arg in [('set_texture_min_std', -0.1), ('set_texture_min_grad_x', -0.1)]:
        try:
            getattr(pipe, attr)(arg)
        except ValueError:
            pass
        else:
            raise AssertionError(f'{attr} should reject negatives')
    print('PASS texture thresholds V4: STD and GradX independent, adjustable to zero, '
          'looser settings never discard extra matches, history reset, 640x240 preserved')
