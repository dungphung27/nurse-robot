#!/usr/bin/env python3
"""Offline Leap Motion stereo diagnostic (no ROS, no USB required).

Uses the exact same stereo_core.py pipeline as leap_ros_receiver.py.
Outputs rectified side-by-side pair with epipolar lines, disparity preview,
depth preview, raw float32 depth/disparity and a sampled 3D PLY.

CAUTION: A low calibration RMS alone does not establish metric depth accuracy.
Validate on a NEW stereo pair at a ruler-measured distance.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from stereo_core import CalibratedStereo


def oriented_corners(a, b, cols, rows):
    a = np.asarray(a).reshape(-1, 2)
    b = np.asarray(b).reshape(-1, 2)
    def norm(v):
        return v / max(float(np.linalg.norm(v)), 1e-12)
    score = np.dot(norm(a[cols-1] - a[0]), norm(b[cols-1] - b[0]))
    score += np.dot(norm(a[(rows-1)*cols] - a[0]),
                    norm(b[(rows-1)*cols] - b[0]))
    return b[::-1].copy() if score < 0 else b


def checker_epipolar_error(left, right, cal, cols=7, rows=5):
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok_l, cl = cv2.findChessboardCornersSB(left, (cols, rows), flags)
    ok_r, cr = cv2.findChessboardCornersSB(right, (cols, rows), flags)
    if not (ok_l and ok_r):
        return None
    cl = cl.reshape(-1, 2)
    cr = oriented_corners(cl, cr, cols, rows)
    rect_l = cv2.undistortPoints(cl.reshape(-1,1,2), cal.K1, cal.D1,
                                R=cal.R1, P=cal.P1).reshape(-1,2)
    rect_r = cv2.undistortPoints(cr.reshape(-1,1,2), cal.K2, cal.D2,
                                R=cal.R2, P=cal.P2).reshape(-1,2)
    vertical = np.abs(rect_l[:,1] - rect_r[:,1])
    return float(np.median(vertical)), float(np.quantile(vertical, .90)), float(vertical.max())


def visualize_depth(a, name):
    finite = np.isfinite(a) & (a > 0)
    result = np.zeros((*a.shape, 3), np.uint8)
    if finite.any():
        lo, hi = np.percentile(a[finite], (3, 97))
        if hi - lo < 1e-5:
            lo, hi = max(0, float(lo)-0.1), float(hi)+0.1
        img = np.clip((a - lo) / max(hi - lo, 1e-6) * 255, 0, 255)
        img = np.nan_to_num(img, nan=0, posinf=255, neginf=0).astype(np.uint8)
        colormap = cv2.applyColorMap(img, cv2.COLORMAP_TURBO)
        result[finite] = colormap[finite]
    cv2.putText(result, name, (5, 19), cv2.FONT_HERSHEY_SIMPLEX,
                .47, (255,255,255), 1, cv2.LINE_AA)
    return result


def write_ply(path, points):
    points = np.asarray(points, dtype=np.float32)
    points = points[np.all(np.isfinite(points), axis=1)]
    with Path(path).open('w', encoding='ascii') as f:
        f.write('ply\nformat ascii 1.0\n')
        f.write(f'element vertex {len(points)}\n')
        f.write('property float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(f, points, fmt='%.6f %.6f %.6f')
    return len(points)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calibration', required=True)
    p.add_argument('--input', required=True, help='Directory containing left_000001.png and right_000001.png')
    p.add_argument('--pair', default='000011', help='6-digit image number, e.g. 000011')
    p.add_argument('--output', default='datasets/leap_stereo/inspection')
    p.add_argument('--cols', type=int, default=7)
    p.add_argument('--rows', type=int, default=5)
    p.add_argument('--num-disparities', type=int, default=96)
    p.add_argument('--block-size', type=int, default=5)
    p.add_argument('--min-depth', type=float, default=0.12)
    p.add_argument('--max-depth', type=float, default=1.5)
    p.add_argument('--stride', type=int, default=4)
    args = p.parse_args()
    if not args.pair.isdecimal():
        p.error('--pair must be a numeric file suffix')
    if not (args.max_depth > args.min_depth > 0):
        p.error('Need 0 < --min-depth < --max-depth')
    inp = Path(args.input)
    lp = inp / f'left_{args.pair}.png'
    rp = inp / f'right_{args.pair}.png'
    if not (lp.is_file() and rp.is_file()):
        p.error(f'Stereo pair not found: {lp} and {rp}')
    left, right = cv2.imread(str(lp), 0), cv2.imread(str(rp), 0)
    if left is None or right is None:
        p.error('Cannot decode one or both images')
    cal = CalibratedStereo.load(args.calibration)
    lrect, rrect, disparity, depth = cal.process(
        left, right, num_disparities=args.num_disparities,
        block_size=args.block_size, min_depth=args.min_depth,
        max_depth=args.max_depth)
    outdir = Path(args.output)
    outdir.mkdir(parents=True, exist_ok=True)
    prefix = outdir / f'pair_{args.pair}'
    panels = [cv2.cvtColor(cv2.equalizeHist(im), cv2.COLOR_GRAY2BGR)
              for im in (lrect, rrect)]
    for y in range(20, cal.height, 20):
        for panel in panels:
            cv2.line(panel, (0,y), (cal.width-1,y), (0,200,0), 1)
    cv2.imwrite(str(prefix) + '_rectified.png', cv2.hconcat(panels))
    cv2.imwrite(str(prefix) + '_disparity.png', visualize_depth(disparity, 'Disparity: px'))
    cv2.imwrite(str(prefix) + '_depth.png', visualize_depth(depth, 'Depth: m'))
    np.save(str(prefix) + '_depth_m.npy', depth)
    np.save(str(prefix) + '_disparity_px.npy', disparity)
    points = cal.xyz(depth, stride=args.stride)
    count = write_ply(str(prefix) + '_cloud.ply', points)
    valid = np.isfinite(depth)
    ep = checker_epipolar_error(left, right, cal, cols=args.cols, rows=args.rows)
    print(f'[INPUT]  {lp.name}, {rp.name}  size={cal.width}x{cal.height}')
    print(f'[CALIB]  baseline={np.linalg.norm(cal.T)*1000:.2f} mm; rectified_fx={cal.P1[0,0]:.2f}px')
    if ep:
        print(f'[EPIPOLAR] median={ep[0]:.3f}px p90={ep[1]:.3f}px max={ep[2]:.3f}px')
    else:
        print('[EPIPOLAR] Checkerboard not detected in BOTH raw images; visual review only')
    print(f'[DEPTH]  valid={valid.sum()}/{valid.size} ({valid.mean()*100:.2f}%)')
    if valid.any():
        print(f'[DEPTH]  median={np.median(depth[valid]):.3f}m '
              f'p10={np.quantile(depth[valid],.1):.3f}m '
              f'p90={np.quantile(depth[valid],.9):.3f}m')
    else:
        print('[DEPTH]  NO VALID POINTS: depth calibration or matching/settings need investigation')
    h, w = depth.shape
    crop = depth[h//3:2*h//3, w//3:2*w//3]
    center = crop[np.isfinite(crop)]
    print(f'[CENTER ROI] {center.size}/{crop.size} valid; '
          + (f'median={np.median(center):.3f}m' if center.size else 'no valid depths'))
    print(f'[POINTS] {count} PLY vertices (sampled at stride {args.stride})')
    print(f'[OUTPUT] {prefix}_rectified.png, *_disparity.png, *_depth.png, *_cloud.ply, *.npy')
    print('[CAUTION] Check vertical alignment and compare depth with measured distance. '
          'Do not use this output for collision avoidance until validated.')


if __name__ == '__main__':
    main()
