#!/usr/bin/env python3
"""Synthetic regression smoke test, no Leap hardware required."""
from pathlib import Path
import csv
import subprocess
import sys
import tempfile
import numpy as np
import cv2
import yaml

script = Path(__file__).resolve().parents[1] / 'tools' / 'diagnose_sgbm_vs_corners.py'
with tempfile.TemporaryDirectory(prefix='leap_sgbm_test_') as temp:
    root = Path(temp)
    h, w, cell = 240, 640, 20
    left = np.full((h, w), 155, np.uint8)
    for iy in range(6):
        for ix in range(8):
            shade = 25 if (ix + iy) % 2 == 0 else 235
            cv2.rectangle(left, (200 + ix*cell, 60 + iy*cell),
                          (199 + (ix+1)*cell, 59 + (iy+1)*cell), shade, -1)
    right = np.full_like(left, 155)
    right[:, :-8] = left[:, 8:]
    assert cv2.findChessboardCornersSB(left, (7, 5))[0]
    assert cv2.findChessboardCornersSB(right, (7, 5))[0]
    cv2.imwrite(str(root/'left_000011.png'), left)
    cv2.imwrite(str(root/'right_000011.png'), right)
    K = [[200., 0., 320.], [0., 200., 120.], [0., 0., 1.]]
    cfg = {'image_width': w, 'image_height': h, 'K1': K, 'K2': K,
           'D1': [0.,0.,0.,0.,0.], 'D2': [0.,0.,0.,0.,0.],
           'R': np.eye(3).tolist(), 'T_m': [-0.04, 0., 0.]}
    (root/'calib.yaml').write_text(yaml.safe_dump(cfg), encoding='utf-8')
    subprocess.run([sys.executable, str(script),
                    '--calibration', str(root/'calib.yaml'),
                    '--input', str(root), '--pair', '000011',
                    '--output', str(root/'out'), '--alphas', '0.5',
                    '--num-disparities', '64', '96'], check=True,
                   capture_output=True, text=True)
    with (root/'out'/'diagnostics.csv').open() as f:
        records = list(csv.DictReader(f))
    assert len(records) == 2
    for rec in records:
        assert 7.5 < float(rec['sparse_corner_med_disp_px']) < 8.5
        assert 0.95 < float(rec['sparse_corner_med_depth_m']) < 1.05
        assert float(rec['corner_disp_abs_err_med_px']) < 0.15
        assert int(rec['valid_corner_hits']) >= 30
    print('PASS: synthetic board disparity=8px, baseline=40mm, depth=1m; dense SGBM agrees with sparse corners.')
