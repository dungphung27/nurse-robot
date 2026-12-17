#!/usr/bin/env python3
"""Offline deterministic verification: NOT a Leap Motion accuracy measurement."""
import sys
import tempfile
from pathlib import Path
import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from stereo_core import CalibratedStereo


def run():
    w, h, shift = 640, 240, 12
    fx, B = 240.0, 0.04
    rng = np.random.default_rng(123)
    # Correlated textured stereo images with known horizontal disparity.
    base = rng.integers(0, 256, (h, w), dtype=np.uint8)
    base = cv2.GaussianBlur(base, (3, 3), 0.8)
    left = base
    right = np.zeros_like(base)
    right[:, :-shift] = left[:, shift:]
    K = [[fx, 0, (w-1)/2], [0, fx, (h-1)/2], [0, 0, 1]]
    calib = dict(image_width=w, image_height=h, K1=K, K2=K,
                 D1=[0]*5, D2=[0]*5,
                 R=np.eye(3).tolist(), T_m=[-B, 0, 0],
                 note='SYNTHETIC TEST ONLY - NOT REAL LEAP CALIBRATION')
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'test_only.yaml'
        path.write_text(yaml.safe_dump(calib))
        cam = CalibratedStereo.load(path)
        l, r, disp, depth = cam.process(left, right, num_disparities=64,
                                          min_depth=0.1, max_depth=2.0)
        region = depth[40:200, 110:500]
        valid = region[np.isfinite(region)]
        median_depth = float(np.median(valid)) if valid.size else float('nan')
        target_depth = fx * B / shift
        points = cam.xyz(depth, stride=4)
        print(f'TEST SYNTHETIC: target={target_depth:.4f}m, '
              f'median={median_depth:.4f}m, valid_points={len(points)}, '
              f'valid_rate={(np.isfinite(depth).sum() / depth.size):.1%}')
        assert len(points) > 1000
        assert abs(median_depth - target_depth) < 0.07, (median_depth, target_depth)
        print('PASS: rectification + disparity + metric depth + point projection (synthetic)')


if __name__ == '__main__':
    run()
