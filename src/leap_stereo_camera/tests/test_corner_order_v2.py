#!/usr/bin/env python3
"""Synthetic test; does not imply Leap V1 hardware calibration succeeded."""
import importlib.util
import sys
from pathlib import Path
import numpy as np
import cv2

path = Path(__file__).resolve().parents[1] / 'tools' / 'stereo_recalibrate_checked.py'
spec = importlib.util.spec_from_file_location('recal', path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
rng = np.random.default_rng(1401)
C, R = 7, 5
obj = np.zeros((C*R, 3), np.float32)
obj[:, :2] = np.mgrid[:C, :R].T.reshape(-1, 2)
obj *= .020
K1 = np.array([[220., 0, 320.], [0., 110., 120.], [0., 0., 1.]], np.float64)
K2 = K1.copy()
D = np.zeros((5, 1), np.float64)
Rright = np.eye(3)
Tright = np.array([[-.040], [0.], [0.]])
recs = []
for i in range(34):
    rv = rng.uniform(-0.21, 0.21, size=3)
    boardR, _ = cv2.Rodrigues(rv)
    tv = np.array([[rng.uniform(-.035, .035)], [rng.uniform(-.025, .025)], [rng.uniform(.28, .52)]])
    imgl, _ = cv2.projectPoints(obj, rv, tv, K1, D)
    imgr, _ = cv2.projectPoints(obj, cv2.Rodrigues(Rright @ boardR)[0], Rright @ tv + Tright, K2, D)
    imgl = (imgl + rng.normal(0, .1, imgl.shape)).astype(np.float32)
    imgr = (imgr + rng.normal(0, .1, imgr.shape)).astype(np.float32)
    is_flipped = i % 3 == 0
    if is_flipped:
        imgr = imgr[::-1].copy()
    fixed, flipped, _ = m.orient_right(imgl, imgr, C, R)
    assert flipped == is_flipped, f'flip incorrect for {i}'
    recs.append(dict(name=str(i), obj=obj.copy(), left=imgl, right=fixed))
rms, R_est, T_est = m.fit_stereo(recs, list(range(len(recs))), K1, D, K2, D, (640,240))
base = np.linalg.norm(T_est)
assert abs(base - .04) < .006, f'Baseline = {base}'
assert rms < 1.0, f'RMS = {rms}'
print(f'PASS synthetic 34 pairs: right orientation flips restored; baseline={base*1000:.1f}mm, stereo RMS={rms:.3f}px')
