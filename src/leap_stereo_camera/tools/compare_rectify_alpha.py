#!/usr/bin/env python3
"""Diagnose Leap V1 stereo rectification zoom vs SGBM disparity range.

Read-only: never edits the calibrated YAML or the source pair. Exports previews
for several alpha choices and prints quantitative diagnostics. No ROS required.
"""
import argparse
from pathlib import Path
import cv2
import numpy as np
import yaml


def corners_error(left, right, K1, D1, K2, D2, R1, R2, P1, P2, cols=7, rows=5):
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok1, a = cv2.findChessboardCornersSB(left, (cols, rows), flags)
    ok2, b = cv2.findChessboardCornersSB(right, (cols, rows), flags)
    if not (ok1 and ok2):
        return float('nan'), float('nan')
    a, b = a.reshape(-1, 2), b.reshape(-1, 2)
    def unit(v):
        return v / max(np.linalg.norm(v), 1e-9)
    s = (unit(a[cols-1]-a[0]) @ unit(b[cols-1]-b[0])
         + unit(a[(rows-1)*cols]-a[0]) @ unit(b[(rows-1)*cols]-b[0]))
    if s < 0:
        b = b[::-1].copy()
    pa = cv2.undistortPoints(a[:, None, :], K1, D1, R=R1, P=P1).reshape(-1, 2)
    pb = cv2.undistortPoints(b[:, None, :], K2, D2, R=R2, P=P2).reshape(-1, 2)
    e = np.abs(pa[:,1] - pb[:,1])
    return float(np.median(e)), float(np.quantile(e, .90))


def rgb_preview(left, right):
    panels = []
    for im in (left, right):
        p = cv2.cvtColor(cv2.equalizeHist(im), cv2.COLOR_GRAY2BGR)
        for y in range(20, im.shape[0], 20):
            cv2.line(p, (0,y), (im.shape[1]-1,y), (0, 190, 0), 1)
        panels.append(p)
    return cv2.hconcat(panels)


def heatmap(data, low, high, title):
    finite = np.isfinite(data)
    a = np.zeros(data.shape, dtype=np.uint8)
    a[finite] = np.clip((data[finite]-low) / (high-low) * 255, 0, 255).astype(np.uint8)
    color = cv2.applyColorMap(a, cv2.COLORMAP_TURBO)
    color[~finite] = 0
    cv2.putText(color, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.50,
                (255,255,255), 1, cv2.LINE_AA)
    return color


def evaluate(args):
    with open(args.calibration, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    w, h = int(cfg['image_width']), int(cfg['image_height'])
    K1 = np.asarray(cfg['K1'], np.float64).reshape(3, 3)
    K2 = np.asarray(cfg['K2'], np.float64).reshape(3, 3)
    D1 = np.asarray(cfg['D1'], np.float64).ravel()
    D2 = np.asarray(cfg['D2'], np.float64).ravel()
    R = np.asarray(cfg['R'], np.float64).reshape(3, 3)
    T = np.asarray(cfg['T_m'], np.float64).reshape(3, 1)
    B = float(np.linalg.norm(T))
    inp = Path(args.input)
    name = f'{int(args.pair):06d}'
    lpath, rpath = inp / f'left_{name}.png', inp / f'right_{name}.png'
    l0 = cv2.imread(str(lpath), cv2.IMREAD_GRAYSCALE)
    r0 = cv2.imread(str(rpath), cv2.IMREAD_GRAYSCALE)
    if l0 is None or r0 is None or l0.shape != (h, w) or r0.shape != (h,w):
        raise SystemExit(f'Expected two {w}x{h} images at {lpath}, {rpath}')
    if args.num_disparities <= 0 or args.num_disparities % 16:
        raise SystemExit('--num-disparities must be a positive multiple of 16')
    if args.block_size < 3 or args.block_size % 2 == 0:
        raise SystemExit('--block-size must be odd and >=3')
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    print(f'[INPUT] pair={name} {w}x{h} baseline={B*1000:.2f}mm '
          f'numDisparities={args.num_disparities} contrast={args.contrast}')
    print('[NOTE] Rectified epipolar pixel error changes with focal length; compare both pixel and error/fx.')
    print('[NOTE] Median depth includes ALL visible surfaces, not necessarily the checkerboard.')
    for alpha in args.alphas:
        tag = f'{alpha:.2f}'.replace('.', 'p')
        try:
            R1, R2, P1, P2, Q, valid_l, valid_r = cv2.stereoRectify(
                K1, D1, K2, D2, (w,h), R, T,
                flags=cv2.CALIB_ZERO_DISPARITY, alpha=alpha)
            fx = float(P1[0,0]); tx = float(P2[0,3])
            baseline = abs(float(P2[0,3]/P2[0,0]))
            if not np.isfinite(fx) or fx<=0 or not np.isfinite(baseline) or baseline<=0:
                raise ValueError('Invalid rectification projection')
            lm = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (w,h), cv2.CV_32FC1)
            rm = cv2.initUndistortRectifyMap(K2, D2, R2, P2, (w,h), cv2.CV_32FC1)
            lrect, rrect = [cv2.remap(im,*mp,cv2.INTER_LINEAR)
                            for im,mp in ((l0,lm),(r0,rm))]
            cv2.imwrite(str(out / f'pair_{name}_alpha_{tag}_rectified.png'),
                        rgb_preview(lrect, rrect))
            valid_map_l = (lm[0]>=0) & (lm[0]<w) & (lm[1]>=0) & (lm[1]<h)
            valid_map_r = (rm[0]>=0) & (rm[0]<w) & (rm[1]>=0) & (rm[1]<h)
            valid_maps = valid_map_l & valid_map_r
            ep_med, ep_p90 = corners_error(l0, r0, K1, D1, K2, D2,
                                           R1, R2, P1, P2)
            a, b = lrect, rrect
            if args.contrast == 'clahe':
                enhance = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
                a, b = enhance.apply(a), enhance.apply(b)
            bs = args.block_size
            matcher = cv2.StereoSGBM_create(
                minDisparity=0, numDisparities=args.num_disparities, blockSize=bs,
                P1=8*bs*bs, P2=32*bs*bs,
                disp12MaxDiff=1, uniquenessRatio=8, speckleWindowSize=50,
                speckleRange=2, preFilterCap=31,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
            disp = matcher.compute(a,b).astype(np.float32)/16.0
            dvalid = (disp>0) & (disp<args.num_disparities) & valid_maps
            with np.errstate(divide='ignore',invalid='ignore'):
                depth = fx*baseline/disp
            valid = dvalid & np.isfinite(depth) & (depth>=args.min_depth) & (depth<=args.max_depth)
            dsave, zsave = disp.copy(), depth.copy()
            dsave[~valid] = np.nan; zsave[~valid] = np.nan
            cv2.imwrite(str(out / f'pair_{name}_alpha_{tag}_disparity.png'),
                        heatmap(dsave, 0, args.num_disparities,
                                f'alpha={alpha:.2f} disp (px)'))
            cv2.imwrite(str(out / f'pair_{name}_alpha_{tag}_depth.png'),
                        heatmap(zsave, args.min_depth, args.max_depth,
                                f'alpha={alpha:.2f} depth (m)'))
            np.save(str(out / f'pair_{name}_alpha_{tag}_depth_m.npy'), zsave)
            c = zsave[h//3:2*h//3, w//3:2*w//3]
            med_center = float(np.nanmedian(c)) if np.isfinite(c).any() else float('nan')
            med = float(np.nanmedian(zsave)) if np.isfinite(zsave).any() else float('nan')
            zmin = fx*baseline / max(args.num_disparities-1,1)
            print(f'[ALPHA {alpha:.2f}] fx={fx:.1f}px map_valid={valid_maps.mean()*100:.1f}% '
                  f'epipolar(median/p90)={ep_med:.2f}/{ep_p90:.2f}px '
                  f'epi_over_fx={ep_med/fx:.5f} '
                  f'z_at_max_disp={zmin:.3f}m '
                  f'depth_valid={valid.mean()*100:.1f}% '
                  f'z_median={med:.3f}m center={med_center:.3f}m')
            if not (np.isfinite(med_center)):
                print(f'[ALPHA {alpha:.2f}] Center has no valid depth; check disparity range and texture.')
        except (ValueError, cv2.error, ZeroDivisionError) as e:
            print(f'[ALPHA {alpha:.2f}] ERROR: {e}')
    print(f'[OUTPUT] {out} (rectified, disparity, depth and depth_m.npy for every alpha)')
    print('[SAFETY] YAML untouched. Depth remains unverified; do not use for collision avoidance.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calibration', required=True)
    p.add_argument('--input', required=True)
    p.add_argument('--pair', default='000011')
    p.add_argument('--output', default='datasets/leap_stereo/alpha_diagnostics')
    p.add_argument('--alphas', type=float, nargs='+', default=[0.0, 0.5, 1.0])
    p.add_argument('--num-disparities', type=int, default=192)
    p.add_argument('--block-size', type=int, default=5)
    p.add_argument('--min-depth', type=float, default=0.12)
    p.add_argument('--max-depth', type=float, default=1.5)
    p.add_argument('--contrast', choices=['raw', 'clahe'], default='raw')
    args = p.parse_args()
    if not (0 < args.min_depth < args.max_depth):
        p.error('Expected 0 < --min-depth < --max-depth')
    if any(x<0 or x>1 for x in args.alphas):
        p.error('--alphas values must be in [0,1]')
    evaluate(args)


if __name__ == '__main__':
    main()
