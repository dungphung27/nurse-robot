#!/usr/bin/env python3
"""Recalibrate Leap Motion V1 stereo with corner-order checks.

Uses intrinsic estimates from an existing calibration file; re-detects paired
chessboard corners, fixes per-pair 180-degree disparity of corner order, rejects
inconsistent per-pair baseline estimates, and refuses to write unsafe results.

This is an experimental checkerboard calibration tool, not a hardware-validated
metric depth driver. Keep the old YAML until physical distance is verified.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml


def orient_right(left, right, cols, rows):
    """Align relative row and column directions; reverse right ordering if both flip.

    A 7x5 corner grid has a 180-degree ambiguity. A pair taken at the same time
    should have similar projected horizontal and vertical basis directions.
    """
    a = np.asarray(left).reshape(-1, 2)
    b = np.asarray(right).reshape(-1, 2)
    if a.shape != (cols * rows, 2) or b.shape != a.shape:
        raise ValueError("Incompatible corner arrays")
    def unit(v):
        n = np.linalg.norm(v)
        return v / max(n, 1e-12)
    # Sum angle agreement of physical row and column axes.
    score = (float(np.dot(unit(a[cols - 1] - a[0]), unit(b[cols - 1] - b[0])))
             + float(np.dot(unit(a[(rows - 1) * cols] - a[0]),
                            unit(b[(rows - 1) * cols] - b[0]))))
    flipped = score < 0.0
    if flipped:
        b = b[::-1].copy()
    return b.reshape(-1, 1, 2).astype(np.float32), flipped, score


def pair_relative_pose(obj, l, r, K1, D1, K2, D2):
    """Derive right-from-left R,T from two independent checkerboard PnP poses."""
    ok1, v1, t1 = cv2.solvePnP(obj, l, K1, D1, flags=cv2.SOLVEPNP_ITERATIVE)
    ok2, v2, t2 = cv2.solvePnP(obj, r, K2, D2, flags=cv2.SOLVEPNP_ITERATIVE)
    if not (ok1 and ok2):
        return None
    R1, _ = cv2.Rodrigues(v1)
    R2, _ = cv2.Rodrigues(v2)
    R = R2 @ R1.T
    T = t2 - R @ t1
    return R, T.reshape(3)


def fit_stereo(records, idxs, K1, D1, K2, D2, wh):
    obj = [records[i]['obj'] for i in idxs]
    left = [records[i]['left'] for i in idxs]
    right = [records[i]['right'] for i in idxs]
    rms, _, _, _, _, R, T, _, _ = cv2.stereoCalibrate(
        obj, left, right, K1.copy(), D1.copy(), K2.copy(), D2.copy(), wh,
        criteria=(cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 150, 1e-8),
        flags=cv2.CALIB_FIX_INTRINSIC)
    return float(rms), R, T


def epi_errors(records, idxs, K1, D1, K2, D2, wh, R, T):
    R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
        K1, D1, K2, D2, wh, R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    medians = []
    for i in idxs:
        a = cv2.undistortPoints(records[i]['left'], K1, D1, R=R1, P=P1)
        b = cv2.undistortPoints(records[i]['right'], K2, D2, R=R2, P=P2)
        medians.append(float(np.median(np.abs(a[:, 0, 1] - b[:, 0, 1]))))
    return np.asarray(medians, dtype=np.float64)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', required=True, help='Folder containing left_*.png and right_*.png')
    p.add_argument('--intrinsics', required=True, help='Existing YAML with K1/D1/K2/D2; unchanged')
    p.add_argument('--output', required=True, help='NEW YAML path; must not equal --intrinsics')
    p.add_argument('--cols', type=int, default=7)
    p.add_argument('--rows', type=int, default=5)
    p.add_argument('--square-m', type=float, required=True)
    p.add_argument('--min-pairs', type=int, default=12)
    p.add_argument('--diagnostics', default='', help='Optional directory for visual corner-index checks')
    p.add_argument('--max-rms', type=float, default=2.0,
                   help='Fail closed if stereo RMS larger than threshold (px); not a depth guarantee')
    args = p.parse_args()
    inp = Path(args.intrinsics).resolve()
    out = Path(args.output).resolve()
    if inp == out:
        p.error('--output must differ from --intrinsics; preserve original for diagnosis')
    if not (0.003 <= args.square_m <= 0.100):
        p.error('--square-m must be measured board square in meters')
    if args.cols < 3 or args.rows < 3:
        p.error('Board size too small')
    src = Path(args.input)
    with inp.open(encoding='utf-8') as f:
        old = yaml.safe_load(f)
    K1 = np.asarray(old['K1'], dtype=np.float64)
    K2 = np.asarray(old['K2'], dtype=np.float64)
    D1 = np.asarray(old['D1'], dtype=np.float64).reshape(-1, 1)
    D2 = np.asarray(old['D2'], dtype=np.float64).reshape(-1, 1)
    wh = (int(old['image_width']), int(old['image_height']))
    if K1.shape != (3, 3) or K2.shape != (3, 3):
        raise SystemExit('Bad K matrix in input YAML')
    obj = np.zeros((args.cols * args.rows, 3), dtype=np.float32)
    obj[:, :2] = np.mgrid[:args.cols, :args.rows].T.reshape(-1, 2)
    obj *= args.square_m
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    records = []
    flips = 0
    diagnostics = Path(args.diagnostics) if args.diagnostics else None
    if diagnostics:
        diagnostics.mkdir(parents=True, exist_ok=True)
    for left_file in sorted(src.glob('left_*.png')):
        right_file = src / left_file.name.replace('left_', 'right_', 1)
        if not right_file.exists():
            continue
        left = cv2.imread(str(left_file), cv2.IMREAD_GRAYSCALE)
        right = cv2.imread(str(right_file), cv2.IMREAD_GRAYSCALE)
        if left is None or right is None or left.shape != right.shape:
            continue
        if (left.shape[1], left.shape[0]) != wh:
            print('[SKIP] mismatched image size', left_file.name)
            continue
        ok_l, cl = cv2.findChessboardCornersSB(left, (args.cols, args.rows), flags)
        ok_r, cr = cv2.findChessboardCornersSB(right, (args.cols, args.rows), flags)
        if not (ok_l and ok_r):
            print('[SKIP] checker not found both sides', left_file.name)
            continue
        corrected, flip, agreement = orient_right(cl, cr, args.cols, args.rows)
        flips += int(flip)
        if diagnostics:
            panels = []
            for im, pts, name in ((left, cl, 'LEFT'), (right, corrected, 'RIGHT corrected')):
                view = cv2.cvtColor(cv2.equalizeHist(im), cv2.COLOR_GRAY2BGR)
                xy = pts.reshape(-1, 2)
                p0, pN = tuple(np.round(xy[0]).astype(int)), tuple(np.round(xy[-1]).astype(int))
                cv2.circle(view, p0, 5, (0, 255, 0), 2)
                cv2.circle(view, pN, 5, (0, 0, 255), 2)
                cv2.putText(view, name + ' green=0 red=last', (6, 20),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 0), 1)
                panels.append(view)
            cv2.imwrite(str(diagnostics / (left_file.stem.replace('left_', 'pair_') + '.png')),
                        cv2.hconcat(panels))
        pose = pair_relative_pose(obj, cl, corrected, K1, D1, K2, D2)
        if pose is None:
            print('[SKIP] PnP failed', left_file.name)
            continue
        Ri, Ti = pose
        records.append(dict(name=left_file.name, obj=obj.copy(),
                            left=cl.astype(np.float32), right=corrected,
                            T_pair=Ti, R_pair=Ri))
        print(f'[PAIR] {left_file.name}  flip_right={int(flip)} '
              f'PnP_baseline={np.linalg.norm(Ti)*1000:.1f}mm '
              f'right-left={agreement:.2f}')
    n = len(records)
    ratio1 = K1[0, 0] / K1[1, 1]
    ratio2 = K2[0, 0] / K2[1, 1]
    print(f'[INFO] f_x/f_y left={ratio1:.3f} right={ratio2:.3f}; verify raw image aspect/pixel scaling from LeapC')
    print(f'\n[INFO] detected pairs={n}, right-order reversals={flips}')
    if n < args.min_pairs:
        raise SystemExit(f'Need at least {args.min_pairs} matched pairs')
    # Median per-pair estimate is a *diagnostic* robust anchor; bad views should
    # not dominate the stereo model. Never silently force a known baseline.
    ts = np.array([v['T_pair'] for v in records])
    mid = np.median(ts, axis=0)
    distance = np.linalg.norm(ts - mid, axis=1)
    err_med = float(np.median(distance))
    err_mad = float(np.median(np.abs(distance - err_med)))
    cutoff = max(0.025, err_med + 3 * 1.4826 * err_mad)
    good = [i for i in range(n) if distance[i] <= cutoff]
    rejected = [i for i in range(n) if i not in good]
    print('[INFO] median per-pair T [m]:', mid.round(5),
          f'| baseline={np.linalg.norm(mid)*1000:.1f}mm')
    print(f'[INFO] median PnP dispersion={err_med*1000:.1f}mm, threshold={cutoff*1000:.1f}mm')
    if rejected:
        print('[INFO] rejected PnP outliers:', ', '.join(records[i]['name'] for i in rejected))
    if len(good) < args.min_pairs:
        raise SystemExit('Too few consistent PnP pairs; need more diverse sharp IR images')
    # Iterate with geometric epipolar outlier trimming (at most two rounds).
    for run in range(3):
        rms, R, T = fit_stereo(records, good, K1, D1, K2, D2, wh)
        e = epi_errors(records, good, K1, D1, K2, D2, wh, R, T)
        base = float(np.linalg.norm(T))
        print(f'[FIT {run}] pairs={len(good)} rms={rms:.3f}px '
              f'baseline={base*1000:.1f}mm  epipolar_median={np.median(e):.3f}px '
              f'epipolar_p90={np.quantile(e,.90):.3f}px')
        if run == 2:
            break
        threshold = max(2.5, 3.0 * float(np.median(e)))
        keep = [good[j] for j in range(len(good)) if e[j] <= threshold]
        if len(keep) < args.min_pairs or len(keep) == len(good):
            break
        print('[INFO] rejected epipolar outliers:',
              ', '.join(records[good[j]]['name'] for j in range(len(good)) if e[j] > threshold))
        good = keep

    # Fail-closed: do not replace or create a metric calibration if physically implausible.
    reasons = []
    if rms > args.max_rms:
        reasons.append(f'stereo RMS {rms:.3f}px > {args.max_rms:.3f}px')
    if not (0.02 <= base <= 0.065):
        reasons.append(f'baseline {base*1000:.1f}mm outside broad 20..65mm sanity range for Leap V1')
    if T[0, 0] >= -0.005:
        reasons.append(f'T_x={T[0,0]*1000:.1f}mm inconsistent with current downstream depth convention (expects negative X baseline)')
    if not np.all(np.isfinite(R)) or not np.all(np.isfinite(T)):
        reasons.append('nonfinite extrinsics')
    if reasons:
        print('[REJECT] Calibration is NOT suitable for metric depth:')
        for line in reasons:
            print(' -', line)
        print('[INFO] Original YAML left unchanged. No new YAML was written.')
        raise SystemExit(2)
    updated = dict(old)
    updated.update(R=R.tolist(), T_m=T.reshape(-1).tolist(),
                   calibration_rms=float(rms), calibration_pairs=len(good),
                   checker_inner_corners=[args.cols, args.rows], square_m=args.square_m,
                   calibration_method='corner_order_checked_stereo_fix_intrinsics',
                   calibration_reversed_right_pairs=flips,
                   calibration_median_rectified_vertical_error_px=float(np.median(e)),
                   calibration_note='Preliminary: validate rectified views and measured depth distances before use.')
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open('w', encoding='utf-8') as f:
        yaml.safe_dump(updated, f, sort_keys=False)
    print(f'[WROTE] {out} | pairs={len(good)} rms={rms:.3f}px baseline={base*1000:.1f}mm')
    print('[NEXT] Inspect rectified epipolar consistency and compare depth to a ruler.')


if __name__ == '__main__':
    main()
