#!/usr/bin/env python3
"""Non-destructive Leap Motion stereo disparity diagnostic.

On one checkerboard stereo pair, compare known indexed corner correspondences
with dense StereoSGBM at the SAME rectified coordinates. Neither is a ruler-based
accuracy test. Uses corrected candidate intrinsics/extrinsics from YAML.
"""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np
import yaml


def orient_pair(a, b, cols, rows):
    a = a.reshape(-1, 2)
    b = b.reshape(-1, 2)
    def unit(p):
        return p / max(np.linalg.norm(p), 1e-12)
    score = (np.dot(unit(a[cols - 1] - a[0]), unit(b[cols - 1] - b[0]))
             + np.dot(unit(a[(rows - 1) * cols] - a[0]),
                      unit(b[(rows - 1) * cols] - b[0])))
    return (b[::-1].copy() if score < 0 else b), bool(score < 0)


def sample_neighborhood(arr, x, y, rad=2):
    h, w = arr.shape
    cx, cy = int(round(x)), int(round(y))
    x0, x1 = max(0, cx - rad), min(w, cx + rad + 1)
    y0, y1 = max(0, cy - rad), min(h, cy + rad + 1)
    if x0 >= x1 or y0 >= y1:
        return np.nan
    t = arr[y0:y1, x0:x1]
    t = t[np.isfinite(t)]
    return float(np.median(t)) if t.size else np.nan


def as_matrix(cfg, key, shape=None):
    a = np.asarray(cfg[key], dtype=np.float64)
    return a.reshape(shape) if shape else a.reshape(-1)


def summary(arr):
    v = np.asarray(arr)
    v = v[np.isfinite(v)]
    return f'n={len(v)} med={np.median(v):.2f} p10={np.quantile(v, .10):.2f} p90={np.quantile(v, .90):.2f}' if len(v) else 'none'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--calibration', required=True)
    ap.add_argument('--input', required=True)
    ap.add_argument('--pair', default='000011')
    ap.add_argument('--output', default='datasets/leap_stereo/sgbm_corner_diagnostics')
    ap.add_argument('--alphas', nargs='+', type=float, default=[0.0, .5, .7])
    ap.add_argument('--num-disparities', nargs='+', type=int, default=[64, 96, 128, 192])
    ap.add_argument('--contrast', choices=['raw', 'clahe'], default='raw')
    ap.add_argument('--cols', type=int, default=7)
    ap.add_argument('--rows', type=int, default=5)
    args = ap.parse_args()
    if any(not 0 <= x <= 1 for x in args.alphas):
        ap.error('alpha must lie within 0..1')
    if any(n < 16 or n % 16 for n in args.num_disparities):
        ap.error('num disparities must be multiple of 16 and >=16')
    if args.cols < 3 or args.rows < 3:
        ap.error('board inner-corner grid too small')

    with open(args.calibration, encoding='utf-8') as f:
        c = yaml.safe_load(f)
    K1, K2 = as_matrix(c, 'K1', (3, 3)), as_matrix(c, 'K2', (3, 3))
    D1, D2 = as_matrix(c, 'D1'), as_matrix(c, 'D2')
    R = as_matrix(c, 'R', (3, 3))
    T = as_matrix(c, 'T_m', (3, 1))
    w, h = int(c['image_width']), int(c['image_height'])
    name = f'{int(args.pair):06d}'
    p = Path(args.input)
    left = cv2.imread(str(p / f'left_{name}.png'), cv2.IMREAD_GRAYSCALE)
    right = cv2.imread(str(p / f'right_{name}.png'), cv2.IMREAD_GRAYSCALE)
    if left is None or right is None or left.shape != (h, w) or right.shape != left.shape:
        ap.error(f'Missing / invalid stereo pair {name}; expected {w}x{h}')
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok1, a = cv2.findChessboardCornersSB(left, (args.cols, args.rows), flags)
    ok2, b = cv2.findChessboardCornersSB(right, (args.cols, args.rows), flags)
    if not ok1 or not ok2:
        ap.error('Checkerboard must be visible and found in both RAW images')
    a = a.reshape(-1, 2)
    b, was_reversed = orient_pair(a, b, args.cols, args.rows)
    print(f'[INPUT] pair={name} size={w}x{h} corners={len(a)} reversed_right={int(was_reversed)}')
    print(f'[CALIB] baseline={np.linalg.norm(T)*1000:.2f}mm; compare sparse corners vs SGBM.')
    print('[NOTE] Sparse depth uses the same calibration, and is NOT independent ground truth.')

    rows = []
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    for alpha in args.alphas:
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            K1, D1, K2, D2, (w, h), R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=alpha)
        fx = float(P1[0, 0])
        B = abs(float(P2[0, 3] / P2[0, 0]))
        al = cv2.undistortPoints(a.reshape(-1, 1, 2), K1, D1, R=R1, P=P1).reshape(-1, 2)
        br = cv2.undistortPoints(b.reshape(-1, 1, 2), K2, D2, R=R2, P=P2).reshape(-1, 2)
        dy = np.abs(al[:, 1] - br[:, 1])
        sparse_disp = al[:, 0] - br[:, 0]
        pts_in = ((al[:, 0] >= 0) & (al[:, 0] < w) & (al[:, 1] >= 0) & (al[:, 1] < h)
                  & (br[:, 0] >= 0) & (br[:, 0] < w) & (br[:, 1] >= 0) & (br[:, 1] < h))
        sparse_good = pts_in & np.isfinite(sparse_disp) & (sparse_disp > 0)
        sparse_z = fx * B / sparse_disp[sparse_good] if sparse_good.any() else np.asarray([])
        lm = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (w, h), cv2.CV_32FC1)
        rm = cv2.initUndistortRectifyMap(K2, D2, R2, P2, (w, h), cv2.CV_32FC1)
        lrect = cv2.remap(left, *lm, cv2.INTER_LINEAR)
        rrect = cv2.remap(right, *rm, cv2.INTER_LINEAR)
        mvalid = ((lm[0]>=0) & (lm[0]<w) & (lm[1]>=0) & (lm[1]<h)
                  & (rm[0]>=0) & (rm[0]<w) & (rm[1]>=0) & (rm[1]<h))
        if args.contrast == 'clahe':
            e = cv2.createCLAHE(clipLimit=2., tileGridSize=(8,8))
            lrect, rrect = e.apply(lrect), e.apply(rrect)
        tag = str(alpha).replace('.', 'p')
        cv2.imwrite(str(out / f'pair_{name}_alpha_{tag}_left_rect.png'), lrect)
        cv2.imwrite(str(out / f'pair_{name}_alpha_{tag}_right_rect.png'), rrect)
        print(f'\n[ALPHA {alpha:.2f}] fx={fx:.1f}px valid_map={100*mvalid.mean():.1f}% '
              f'sparse_disparity={summary(sparse_disp[sparse_good])} '
              f'sparse_depth_m={summary(sparse_z)}')
        print(f'[EPIPOLAR] corner_error_y med={np.median(dy):.2f}px p90={np.quantile(dy, .90):.2f}px')
        for nd in args.num_disparities:
            matcher = cv2.StereoSGBM_create(
                minDisparity=0, numDisparities=nd, blockSize=5,
                P1=8*25, P2=32*25, disp12MaxDiff=1,
                uniquenessRatio=8, speckleWindowSize=50, speckleRange=2,
                preFilterCap=31, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
            disp = matcher.compute(lrect, rrect).astype(np.float32) / 16.0
            valid = (disp > 0) & (disp < nd) & mvalid
            valid_frac = 100.0*float(valid.mean())
            dv = disp[valid]
            upper_frac = float(np.mean(dv >= (nd-8))) * 100 if dv.size else np.nan
            lower_frac = float(np.mean(dv <= 8)) * 100 if dv.size else np.nan
            dmasked = disp.copy()
            dmasked[~valid] = np.nan
            hits = []
            err = []
            for k in range(len(a)):
                if not sparse_good[k]:
                    continue
                d_dense = sample_neighborhood(dmasked, *al[k], rad=2)
                if np.isfinite(d_dense):
                    hits.append(d_dense)
                    err.append(abs(d_dense-sparse_disp[k]))
            rec = dict(alpha=alpha, num_disparities=nd, fx_px=fx,
                       valid_percent=valid_frac, disp_med_px=float(np.median(dv)) if len(dv) else np.nan,
                       near_upper_percent=upper_frac, near_zero_percent=lower_frac,
                       valid_corner_hits=len(hits), corner_disp_abs_err_med_px=float(np.median(err)) if err else np.nan,
                       sparse_corner_med_disp_px=float(np.median(sparse_disp[sparse_good])) if sparse_good.any() else np.nan,
                       sparse_corner_med_depth_m=float(np.median(sparse_z)) if len(sparse_z) else np.nan,
                       epi_med_px=float(np.median(dy)))
            rows.append(rec)
            print(f'[SGBM nd={nd:3d}] valid={valid_frac:5.1f}% disp={summary(dv):42s} '
                  f'near_upper(>=nd-8)={upper_frac:5.1f}% '
                  f'corner_matches={len(hits):2d}/{int(sparse_good.sum())} '
                  f'corner_abs_err_med={rec["corner_disp_abs_err_med_px"]:.2f}px')
    with (out/'diagnostics.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'\n[OUTPUT] {out}/diagnostics.csv')
    print('[SAFETY] No changes to calibration YAML or stereo_core.py; evaluate measured distance with ruler before deployment.')

if __name__ == '__main__':
    main()
