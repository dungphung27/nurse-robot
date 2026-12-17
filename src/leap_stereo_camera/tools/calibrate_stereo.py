#!/usr/bin/env python3
"""Calibrate Leap V1 raw IR stereo images with a measured chessboard.

The `--square-m` parameter MUST equal the actual printed chessboard square size.
"""
import argparse
from pathlib import Path
import cv2
import numpy as np
import yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--input', required=True, help='Directory with paired left_0000.png/right_0000.png')
    ap.add_argument('--output', required=True, help='Calibration YAML destination in workspace')
    ap.add_argument('--cols', type=int, default=7, help='Inner corners per row')
    ap.add_argument('--rows', type=int, default=5, help='Inner corners per column')
    ap.add_argument('--square-m', type=float, required=True, help='Measured checker square size in METERS')
    ap.add_argument('--min-pairs', type=int, default=12)
    args = ap.parse_args()
    if not 0.003 <= args.square_m <= 0.1:
        raise SystemExit('--square-m must be actual measured metric length (e.g. 0.020)')
    directory = Path(args.input)
    left_paths = sorted(directory.glob('left_*.png'))
    obj_template = np.zeros((args.cols*args.rows, 3), dtype=np.float32)
    obj_template[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2)
    obj_template *= args.square_m
    obj_points, points_left, points_right = [], [], []
    wh = None
    for lp in left_paths:
        rp = directory / lp.name.replace('left_', 'right_', 1)
        if not rp.exists():
            continue
        l, r = cv2.imread(str(lp), 0), cv2.imread(str(rp), 0)
        if l is None or r is None or l.shape != r.shape:
            continue
        if wh and (l.shape[1], l.shape[0]) != wh:
            raise SystemExit('Mixed image sizes not supported')
        wh = (l.shape[1], l.shape[0])
        flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        ok_l, corners_l = cv2.findChessboardCornersSB(l, (args.cols, args.rows), flags)
        ok_r, corners_r = cv2.findChessboardCornersSB(r, (args.cols, args.rows), flags)
        if ok_l and ok_r:
            obj_points.append(obj_template.copy())
            points_left.append(corners_l.reshape(-1, 1, 2))
            points_right.append(corners_r.reshape(-1, 1, 2))
            print('[OK]', lp.name)
        else:
            print('[SKIP]', lp.name, '(checker not found in BOTH cameras)')
    if len(obj_points) < args.min_pairs:
        raise SystemExit(f'Only {len(obj_points)} good stereo pairs; need at least {args.min_pairs}. '
                         'Use more views with board tilted/translated across both cameras.')
    rms_l, K1, D1, _, _ = cv2.calibrateCamera(obj_points, points_left, wh, None, None)
    rms_r, K2, D2, _, _ = cv2.calibrateCamera(obj_points, points_right, wh, None, None)
    criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 150, 1e-7)
    rms_stereo, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(
        obj_points, points_left, points_right, K1, D1, K2, D2, wh,
        criteria=criteria, flags=cv2.CALIB_FIX_INTRINSIC)
    baseline = float(np.linalg.norm(T))
    if baseline < 0.005 or baseline > 0.3:
        raise SystemExit(f'Baseline {baseline:.4f}m implausible; check --square-m and images')
    d = dict(image_width=wh[0], image_height=wh[1],
             K1=K1.tolist(), D1=D1.ravel().tolist(),
             K2=K2.tolist(), D2=D2.ravel().tolist(),
             R=R.tolist(), T_m=T.ravel().tolist(),
             calibration_rms=float(rms_stereo), left_rms=float(rms_l), right_rms=float(rms_r),
             calibration_pairs=len(obj_points), checker_inner_corners=[args.cols, args.rows],
             square_m=args.square_m,
             note='Measured stereo calibration. Verify stereo baseline and rectified epipolar lines.')
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(d, f, sort_keys=False)
    print(f'[WROTE] {out} | pairs={len(obj_points)} | baseline={baseline:.4f}m '
          f'| rms={rms_stereo:.3f}px | T_x={T[0,0]:.4f}m')
    if T[0,0] >= 0:
        print('[WARNING] T_x positive: possible left/right camera reversal. '
              'The processing code will reject a reversed stereo pair.')
    if rms_stereo > 1.5:
        print('[WARNING] High calibration RMS: repeat with sharper images and more varied board poses.')


if __name__ == '__main__':
    main()
