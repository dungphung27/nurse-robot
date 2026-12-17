#!/usr/bin/env python3
"""Live Leap Motion V1 stereo depth test (LeapC + OpenCV, NO ROS needed).

Uses the already-installed leap_capture.py image_to_numpy() for RAW, paired
ImageEvents. The LeapC callback only copies both images; geometry, StereoSGBM,
rendering and disk I/O run on the main thread. Latest-only queue intentionally
skips older frames when the CPU cannot keep up.

Stereo geometry is loaded from leap_v1_corrected_candidate.yaml; this program
never changes calibration. Depth is an EXPERIMENTAL estimate, not safety data.
"""
import argparse
from collections import deque
import warnings
from datetime import datetime
from pathlib import Path
import threading
import time

import cv2
import numpy as np
from leap_plane_completion import PlaneCompletion
import yaml

import rclpy
from leap_pointcloud import LeapPointCloud


class LiveStereoDepth:
    def __init__(self, calibration, alpha=0.7, num_disparities=96, block_size=5,
                 min_depth=0.12, max_depth=1.20, contrast='raw',
                 temporal_window=5, temporal_gate_px=1.5,
                 spatial_window=3, spatial_gate_px=2.0,
                 lr_check=False, lr_threshold_px=1.5,
                 texture_check=False, texture_window=7,
                 texture_min_std=1.0, texture_min_grad_x=0.2,
                 uniqueness_ratio=10, speckle_window_size=75,
                 speckle_range=1):
        with open(calibration, encoding='utf-8') as handle:
            config = yaml.safe_load(handle)
        self.width = int(config['image_width'])
        self.height = int(config['image_height'])
        self.K1 = np.asarray(config['K1'], np.float64).reshape(3, 3)
        self.K2 = np.asarray(config['K2'], np.float64).reshape(3, 3)
        self.D1 = np.asarray(config['D1'], np.float64).reshape(-1)
        self.D2 = np.asarray(config['D2'], np.float64).reshape(-1)
        self.R = np.asarray(config['R'], np.float64).reshape(3, 3)
        self.T = np.asarray(config['T_m'], np.float64).reshape(3, 1)
        self.baseline = float(np.linalg.norm(self.T))
        if not (0.02 <= self.baseline <= 0.065):
            raise ValueError(f'Unexpected calibrated baseline {self.baseline*1000:.1f}mm; '
                             'expected approx. 40mm for this Leap V1 experiment')
        self.min_depth = float(min_depth)
        self.max_depth = float(max_depth)
        self.contrast = contrast
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.block_size = int(block_size)
        self.num_disparities = int(num_disparities)
        self.alpha = float(alpha)
        self.temporal_window = int(temporal_window)
        self.temporal_gate_px = float(temporal_gate_px)
        self.spatial_window = int(spatial_window)
        self.spatial_gate_px = float(spatial_gate_px)
        self.lr_check = bool(lr_check)
        self.lr_threshold_px = float(lr_threshold_px)
        self.texture_check = bool(texture_check)
        self.texture_window = int(texture_window)
        self.texture_min_std = float(texture_min_std)
        self.texture_min_grad_x = float(texture_min_grad_x)
        self.uniqueness_ratio = int(uniqueness_ratio)
        self.speckle_window_size = int(speckle_window_size)
        self.speckle_range = int(speckle_range)
        if self.temporal_window < 1 or self.temporal_window > 15:
            raise ValueError('temporal window must be between 1 and 15')
        if self.spatial_window not in (0, 3, 5):
            raise ValueError('spatial window must be 0, 3 or 5')
        if min(self.temporal_gate_px, self.spatial_gate_px, self.lr_threshold_px) <= 0:
            raise ValueError('Filter thresholds must be positive')
        if self.texture_window not in (3, 5, 7, 9, 11):
            raise ValueError('texture_window must be 3,5,7,9,11')
        if self.texture_min_std < 0 or self.texture_min_grad_x < 0:
            raise ValueError('texture thresholds must be non-negative')
        self.last_quality = np.zeros((self.height, self.width), dtype=np.uint8)
        self.history = deque(maxlen=self.temporal_window)
        self.last_stats = {}
        self.wls_enabled = False
        self.plane_completion = PlaneCompletion()
        self.wls_lambda = 8000.0
        self.wls_sigma = 1.5
        self.wls_confidence = 128.0
        self.wls_show_confidence = False

        self.set_alpha(self.alpha)
        self.set_disparities(self.num_disparities)

    def set_alpha(self, alpha):
        if not (0 <= alpha <= 1):
            raise ValueError('alpha must be within [0,1]')
        w, h = self.width, self.height
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            self.K1, self.D1, self.K2, self.D2, (w, h), self.R, self.T,
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=float(alpha))
        fx = float(P1[0, 0])
        tx = float(P2[0, 3])
        if not (np.isfinite(fx) and fx > 0 and np.isfinite(tx) and tx < 0):
            raise ValueError('Invalid stereo rectification or camera order (expected P2[0,3]<0)')
        lm = cv2.initUndistortRectifyMap(self.K1, self.D1, R1, P1, (w, h), cv2.CV_32FC1)
        rm = cv2.initUndistortRectifyMap(self.K2, self.D2, R2, P2, (w, h), cv2.CV_32FC1)
        valid_l = (lm[0] >= 0) & (lm[0] < w) & (lm[1] >= 0) & (lm[1] < h)
        valid_r = (rm[0] >= 0) & (rm[0] < w) & (rm[1] >= 0) & (rm[1] < h)
        self.map_valid = valid_l & valid_r
        self.valid_r = valid_r
        self.reset_filters()
        self.maps_left = lm
        self.maps_right = rm
        self.fx = fx
        self.Q = Q
        self.P1 = P1
        self.P2 = P2
        self.rect_baseline = abs(tx / float(P2[0, 0]))
        self.alpha = float(alpha)
        self.map_valid_percent = 100 * float(self.map_valid.mean())

    def reset_filters(self):
        """Drop temporal state whenever image geometry/matching parameters change."""
        if hasattr(self, 'history'):
            self.history.clear()

    def set_lr_check(self, enabled):
        enabled = bool(enabled)
        if self.lr_check != enabled:
            self.lr_check = enabled
            self.reset_filters()

    def set_contrast(self, contrast):
        if contrast not in ('raw', 'clahe'):
            raise ValueError('contrast must be raw or clahe')
        if self.contrast != contrast:
            self.contrast = contrast
            self.reset_filters()

    def set_disparities(self, nd):
        nd = int(nd)
        if nd < 16 or nd >= self.width or nd % 16:
            raise ValueError('numDisparities must be a multiple of 16, >=16, and < image width')
        bs = self.block_size
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=nd,
            blockSize=bs,
            P1=8 * bs * bs,
            P2=32 * bs * bs,
            disp12MaxDiff=1,
            uniquenessRatio=self.uniqueness_ratio,
            speckleWindowSize=self.speckle_window_size,
            speckleRange=self.speckle_range,
            preFilterCap=31,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        # Right-to-left disparity uses NEGATIVE disparities by convention.
        # OpenCV invalid output is (minDisparity - 1) * 16.
        self.matcher_right = cv2.StereoSGBM_create(
            minDisparity=-(nd - 1),
            numDisparities=nd,
            blockSize=bs,
            P1=8 * bs * bs,
            P2=32 * bs * bs,
            disp12MaxDiff=1,
            uniquenessRatio=self.uniqueness_ratio,
            speckleWindowSize=self.speckle_window_size,
            speckleRange=self.speckle_range,
            preFilterCap=31,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        self.wls_matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=nd,
            blockSize=bs,
            P1=8 * bs * bs,
            P2=32 * bs * bs,
            uniquenessRatio=self.uniqueness_ratio,
            speckleWindowSize=self.speckle_window_size,
            speckleRange=self.speckle_range,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
        )

        self.wls_right = cv2.ximgproc.createRightMatcher(
            self.wls_matcher
        )

        self.wls_filter = cv2.ximgproc.createDisparityWLSFilter(
            self.wls_matcher
        )

        self.wls_filter.setLambda(self.wls_lambda)

        self.wls_filter.setSigmaColor(self.wls_sigma)

        self.num_disparities = nd
        self.reset_filters()

    def left_right_mask(self, left_disp, right_disp):
        """Validate d_L(x,y) + d_R(x-d_L,y) approximately equals zero."""
        h, w = left_disp.shape
        yy, xx = np.indices((h, w), dtype=np.int32)
        finite = np.isfinite(left_disp)
        safe_d = np.where(finite, left_disp, 0.0)
        # Nearest right correspondence: avoids mixing OpenCV invalid sentinel
        # into fractional pixels at the right edge.
        xr = np.rint(xx - safe_d).astype(np.int32)
        in_bounds = (xr >= 0) & (xr < w)
        xr_clip = np.clip(xr, 0, w - 1)
        dr = right_disp[yy, xr_clip]
        valid_dr = (np.isfinite(dr) & (dr >= -(self.num_disparities - 1))
                    & (dr <= 0))
        return (finite & in_bounds & valid_dr & self.valid_r[yy, xr_clip]
                & (np.abs(safe_d + dr) <= self.lr_threshold_px))

    @staticmethod
    def texture_strength(gray, window):
        """Local graylevel std and mean horizontal gradient (the epipolar direction).

        Both metrics describe image evidence, not a calibrated probability.
        Uses box filters on 8-bit image; inexpensive compared to SGBM.
        """
        src = gray.astype(np.float32)
        mean = cv2.boxFilter(src, cv2.CV_32F, (window, window),
                             normalize=True, borderType=cv2.BORDER_REFLECT_101)
        sq = cv2.sqrBoxFilter(src, cv2.CV_32F, (window, window),
                              normalize=True, borderType=cv2.BORDER_REFLECT_101)
        std = cv2.sqrt(np.maximum(sq - mean * mean, 0.0))
        # Scale normal Sobel derivative by 1/8 to approximate intensity change / pixel.
        sobel_x = cv2.Sobel(src, cv2.CV_32F, 1, 0, ksize=3, scale=1/8)
        grad_x = cv2.boxFilter(np.abs(sobel_x), cv2.CV_32F,
                               (window, window), normalize=True,
                               borderType=cv2.BORDER_REFLECT_101)
        return std, grad_x

    def texture_consistency_mask(self, left, right, disp):
        """Reject pixels without horizontal/local texture in *either* matching view.

        Evaluate the right image at the actual stereo correspondence xR=xL-d.
        A left-only texture mask can retain spurious matches in the right image.
        Does not imply the remaining pixels have true/accurate depth.
        """
        ls, lg = self.texture_strength(left, self.texture_window)
        rs, rg = self.texture_strength(right, self.texture_window)
        h, w = left.shape
        yy, xx = np.indices((h, w), dtype=np.int32)
        d = np.where(np.isfinite(disp), disp, 0.0)
        xr = np.rint(xx - d).astype(np.int32)
        in_bounds = (xr >= 0) & (xr < w)
        xr_safe = np.clip(xr, 0, w - 1)
        passed = (np.isfinite(disp) & (disp > 0) & in_bounds &
                  self.valid_r[yy, xr_safe] &
                  (ls >= self.texture_min_std) &
                  (rs[yy, xr_safe] >= self.texture_min_std) &
                  (lg >= self.texture_min_grad_x) &
                  (rg[yy, xr_safe] >= self.texture_min_grad_x))
        return passed

    def set_texture_check(self, enabled):
        enabled = bool(enabled)
        if self.texture_check != enabled:
            self.texture_check = enabled
            self.reset_filters()

    def set_texture_min_std(self, threshold):
        threshold = float(threshold)
        if not (0 <= threshold <= 100):
            raise ValueError('texture_min_std must be within 0..100')
        if self.texture_min_std != threshold:
            self.texture_min_std = threshold
            self.reset_filters()

    def set_texture_min_grad_x(self, threshold):
        threshold = float(threshold)
        if not (0 <= threshold <= 20):
            raise ValueError('texture_min_grad_x must be within 0..20')
        if self.texture_min_grad_x != threshold:
            self.texture_min_grad_x = threshold
            self.reset_filters()

    @staticmethod
    def masked_spatial_median(disp, window, gate_px):
        """3x3/5x5 edge-aware median, current invalid pixels remain invalid."""
        if window == 0:
            return disp
        radius = window // 2
        src = np.pad(disp, radius, mode='constant', constant_values=np.nan)
        neighbors = np.stack([
            src[dy:dy + disp.shape[0], dx:dx + disp.shape[1]]
            for dy in range(window) for dx in range(window)], axis=0)
        current_valid = np.isfinite(disp)
        keep = (np.isfinite(neighbors) & current_valid[None]
                & (np.abs(neighbors - np.where(current_valid, disp, 0)[None]) <= gate_px))
        neighbor_count = keep.sum(axis=0)
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', category=RuntimeWarning, message='All-NaN slice')
            med = np.nanmedian(np.where(keep, neighbors, np.nan), axis=0)
        return np.where(current_valid & (neighbor_count >= 3), med, disp).astype(np.float32)

    def temporal_median(self, disparity):
        """No stale-depth fill: require CURRENT valid pixel and gate by current disparity.

        On motion/disocclusion, keep the current measurement instead of blending
        old surfaces. Frame-history is safe for a static camera, not motion compensation.
        """
        if self.temporal_window <= 1:
            return disparity
        self.history.append(disparity.copy())
        if len(self.history) < 3:
            return disparity
        stack = np.stack(tuple(self.history), axis=0)
        cnt = np.isfinite(stack).sum(axis=0)
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', category=RuntimeWarning, message='All-NaN slice')
            med = np.nanmedian(stack, axis=0)
        agree = (np.isfinite(disparity) & (cnt >= 3) & np.isfinite(med)
                 & (np.abs(disparity - med) <= self.temporal_gate_px))
        return np.where(agree, med, disparity).astype(np.float32)


    @staticmethod
    def brightness_mask(left, right, disp, threshold=15):

        h, w = left.shape

        yy, xx = np.indices(
            (h, w), dtype=np.int32
        )

        finite = np.isfinite(disp)

        safe_disp = np.where(finite, disp, 0)

        xr = np.rint(xx - safe_disp).astype(np.int32)

        in_bounds = (xr >= 0) & (xr < w)

        xr = np.clip(xr, 0, w - 1)

        # Local brightness before CLAHE
        left_mean = cv2.boxFilter(
            left.astype(np.float32),
            -1, (5, 5)
        )

        right_mean = cv2.boxFilter(
            right.astype(np.float32),
            -1, (5, 5)
        )

        valid = (
            finite
            & (safe_disp > 0)
            & in_bounds
            & (left_mean >= threshold)
            & (right_mean[yy, xr] >= threshold)
        )

        return valid


    @staticmethod
    def remove_disparity_speckles(
        disp,
        min_area=200,
        max_diff=1.5
    ):

        valid = np.isfinite(disp) & (disp > 0)

        fixed = np.full(
            disp.shape,
            -16,
            dtype=np.int16
        )

        fixed[valid] = np.rint(
            disp[valid] * 16
        ).astype(np.int16)

        cv2.filterSpeckles(
            fixed,
            -16,
            int(min_area),
            int(max_diff * 16)
        )

        result = fixed.astype(np.float32) / 16.0

        result[fixed <= 0] = np.nan

        return result



    def compute_wls(self, a, b, l, r, baseline_disp):

        # Compute fixed-point disparity
        dl = self.wls_matcher.compute(a, b)

        dr = self.wls_right.compute(b, a)

        # Edge-aware disparity filtering
        filtered = self.wls_filter.filter(
            dl,
            l,
            None,
            dr
        )

        confidence = self.wls_filter.getConfidenceMap()

        wls_disp = filtered.astype(np.float32) / 16.0

        # Basic validity
        valid = (
            np.isfinite(wls_disp)
            & (wls_disp > 0)
            & (wls_disp < self.num_disparities)
            & self.map_valid
            & (confidence >= self.wls_confidence)
        )

        # Reject dark IR regions
        valid &= self.brightness_mask(
            l, r, wls_disp,
            threshold=15
        )

        # Only permit WLS estimates near baseline measurements
        measured = np.isfinite(baseline_disp)

        support = cv2.dilate(
            measured.astype(np.uint8),
            np.ones((7, 7), dtype=np.uint8)
        ).astype(bool)

        valid &= support

        # Reject unsupported WLS estimates
        result = np.where(
            valid,
            wls_disp,
            np.nan
        ).astype(np.float32)

        # Remove small disparity components
        result = self.remove_disparity_speckles(
            result,
            min_area=200,
            max_diff=1.5
        )

        # Preserve original valid measurements
        result[measured] = baseline_disp[measured]

        # Convert disparity to depth
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = self.fx * self.rect_baseline / result

        valid = (
            np.isfinite(depth)
            & (depth >= self.min_depth)
            & (depth <= self.max_depth)
        )

        result[~valid] = np.nan

        depth[~valid] = np.nan

        self.last_confidence = confidence

        self.last_wls_added = valid & ~measured

        return result, depth.astype(np.float32)


    def compute(self, left, right):
        expected = (self.height, self.width)
        if (left.shape != expected or right.shape != expected or
                left.dtype != np.uint8 or right.dtype != np.uint8):
            raise ValueError(f'Leap pair must be mono8 {self.width}x{self.height}; '
                             f'got {left.shape}/{right.shape}')
        l = cv2.remap(left, *self.maps_left, interpolation=cv2.INTER_LINEAR)
        r = cv2.remap(right, *self.maps_right, interpolation=cv2.INTER_LINEAR)
        a, b = l, r
        if self.contrast == 'clahe':
            a, b = self.clahe.apply(l), self.clahe.apply(r)
        raw_disp = self.matcher.compute(a, b).astype(np.float32) / 16.0
        # Raw SGBM disparity is fixed-point 1/16 px. Keep diagnostic masks
        # separate so filtering stages can be compared without guessing.
        raw_mask = ((raw_disp > 0) & (raw_disp < self.num_disparities)
                    & self.map_valid & np.isfinite(raw_disp))
        lr_mask = raw_mask.copy()
        if self.lr_check:
            right_disp = self.matcher_right.compute(b, a).astype(np.float32) / 16.0
            lr_mask &= self.left_right_mask(raw_disp, right_disp)
        texture_mask = lr_mask.copy()
        if self.texture_check:
            texture_mask &= self.texture_consistency_mask(a, b, raw_disp)
        # Reject low-signal IR regions before depth reconstruction
        texture_mask &= self.brightness_mask(
            l, r, raw_disp,
            threshold=15
        )

        disp = np.where(
            texture_mask,
            raw_disp,
            np.nan
        ).astype(np.float32)

        # Remove small disparity-consistent components
        disp = self.remove_disparity_speckles(
            disp,
            min_area=200,
            max_diff=1.5
        )
        disp = self.masked_spatial_median(disp, self.spatial_window, self.spatial_gate_px)
        disp = self.temporal_median(disp)
        with np.errstate(divide='ignore', invalid='ignore'):
            z = np.float32(self.fx * self.rect_baseline) / disp
        valid = (np.isfinite(disp) & (disp > 0) & np.isfinite(z)
                 & (z >= self.min_depth) & (z <= self.max_depth))
        disp[~valid] = np.nan
        z[~valid] = np.nan
        # Diagnostic classes: 0=none, 1=LR rejected, 2=texture rejected,
        # 3=valid depth, 4=excluded by depth range / filtering.
        quality = np.zeros_like(raw_disp, dtype=np.uint8)
        quality[raw_mask & ~lr_mask] = 1
        quality[lr_mask & ~texture_mask] = 2
        quality[texture_mask & ~valid] = 4
        quality[valid] = 3
        self.last_quality = quality
        candidates = int(lr_mask.sum())
        rejected_texture = int((lr_mask & ~texture_mask).sum())
        self.last_stats = dict(
            raw_valid=100.0 * float(raw_mask.mean()),
            lr_valid=100.0 * float(lr_mask.mean()),
            texture_valid=100.0 * float(texture_mask.mean()),
            texture_rejected=100.0 * rejected_texture / max(candidates, 1),
            depth_valid=100.0 * float(valid.mean()))
        self.last_completed_depth, self.last_completed_mask = (
            self.plane_completion.update(
                l,
                z,
                self.P1,
                self.map_valid,
                min_depth=max(0.12, self.min_depth),
                max_depth=self.max_depth
            )
        )

        if self.wls_enabled:

            disp, z = self.compute_wls(
                a, b, l, r, disp
            )

            self.last_stats['depth_valid'] = (
                100.0 * float(np.isfinite(z).mean())
            )

        return l, r, disp, z


def show_heatmap(values, lo, hi, *, reverse=False):
    """BGR image: all invalid/NaN pixels BLACK; fixed global legend."""
    if not (hi > lo):
        raise ValueError('hi must be larger than lo')
    valid = np.isfinite(values)
    normalized = np.zeros(values.shape, np.uint8)
    if valid.any():
        v = (values[valid] - lo) * (255.0 / (hi - lo))
        if reverse:
            v = 255 - v
        normalized[valid] = np.clip(v, 0, 255).astype(np.uint8)
    colored = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    colored[~valid] = (0, 0, 0)
    return colored


def region_median(depth, x0, y0, x1, y1):
    t = depth[y0:y1, x0:x1]
    t = t[np.isfinite(t)]
    return float(np.median(t)) if t.size else float('nan')


def fmt_depth(z):
    return f'{z:.3f}m' if np.isfinite(z) else '--'


class Dashboard:
    TOP = 34
    FOOT = 94
    def __init__(self, w, h, min_depth, max_depth):
        self.w, self.h = w, h
        self.min_depth, self.max_depth = min_depth, max_depth
        self.depth_xy = None
        self.show_help = False
        self.show_quality = False

    def mouse(self, event, x, y, flags, userdata):
        # Only depth panel (bottom right) is clickable, coordinates in pixels.
        if event == cv2.EVENT_LBUTTONDOWN:
            u, v = x - self.w, y - (self.TOP + self.h)
            if 0 <= u < self.w and 0 <= v < self.h:
                self.depth_xy = (u, v)

    def compose(self, left, right, disp, depth, *, fps, frame_num, pipeline, warning=''):
        w, h = self.w, self.h
        canvas = np.full((self.TOP + 2 * h + self.FOOT, 2 * w, 3), 23, np.uint8)
        y0 = self.TOP
        left_bgr = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        right_bgr = cv2.cvtColor(right, cv2.COLOR_GRAY2BGR)
        dmap = show_heatmap(disp, 0, pipeline.num_disparities)
        if self.show_quality:
            # BGR classes: purple=LR rejected, orange=low texture,
            # green=depth accepted, blue=out of selected depth range.
            colors = np.array([[0, 0, 0], [185, 75, 180], [0, 165, 255],
                               [65, 200, 70], [155, 110, 50]], dtype=np.uint8)
            dmap = colors[pipeline.last_quality]
        zmap = show_heatmap(depth, self.min_depth, self.max_depth, reverse=True)
        for tile, x, y in ((left_bgr, 0, y0), (right_bgr, w, y0),
                           (dmap, 0, y0 + h), (zmap, w, y0 + h)):
            canvas[y:y+h, x:x+w] = tile
        for x, y, title in ((0, y0, 'LEFT rectified IR'),
                            (w, y0, 'RIGHT rectified IR'),
                            (0, y0+h, 'QUALITY MASK | green=valid' if self.show_quality else 'Disparity (pixels)'),
                            (w, y0+h, 'DEPTH (meters) | click to probe')):
            cv2.rectangle(canvas, (x, y), (x + min(w - 1, 380), y + 28), (15, 15, 15), -1)
            cv2.putText(canvas, title, (x+10, y+19), cv2.FONT_HERSHEY_SIMPLEX,
                        0.58, (240, 240, 240), 1, cv2.LINE_AA)
        # Same center ROI across frames: do not report median of arbitrary background.
        x0, x1 = round(w*0.40), round(w*0.60)
        z0, z1 = round(h*0.35), round(h*0.65)
        roi = depth[z0:z1, x0:x1]
        roi_valid = np.isfinite(roi)
        roi_coverage = 100 * float(roi_valid.mean()) if roi.size else 0.0
        center = float(np.median(roi[roi_valid])) if roi_valid.any() else np.nan
        cv2.rectangle(canvas, (w+x0, y0+h+z0), (w+x1, y0+h+z1),
                      (55, 255, 55), 1, cv2.LINE_AA)
        probed = np.nan
        if self.depth_xy is not None:
            u, v = self.depth_xy
            probed = region_median(depth, max(0,u-3), max(0,v-3),
                                   min(w,u+4), min(h,v+4))
            cv2.drawMarker(canvas, (w+u, y0+h+v), (255,255,255),
                           cv2.MARKER_CROSS, 13, 1, cv2.LINE_AA)
        valid_percent = 100*float(np.isfinite(depth).mean())
        s0 = (f'LEAP V1 LIVE DEPTH  |  FPS {fps:4.1f}  |  Frame {frame_num}  |  '
              f'B {pipeline.rect_baseline*1000:.1f}mm  |  fx {pipeline.fx:.1f}px')
        cv2.putText(canvas, s0, (12, 24), cv2.FONT_HERSHEY_SIMPLEX,
                    0.59, (120, 235, 140), 1, cv2.LINE_AA)
        base = y0 + 2*h
        line1 = (f'alpha={pipeline.alpha:.1f} ND={pipeline.num_disparities} '
                 f'LR={"ON" if pipeline.lr_check else "off"} '
                 f'X={"ON" if pipeline.texture_check else "off"} '                 f'T={pipeline.temporal_window if pipeline.temporal_window > 1 else 0} '
                 f'S={pipeline.spatial_window} '
                 f'contrast={pipeline.contrast} | valid={valid_percent:.1f}% '
                 f'|  center(ROI)={fmt_depth(center)} ({roi_coverage:.0f}% valid)  '
                 f'|  click={fmt_depth(probed)}')
        cv2.putText(canvas, line1, (12, base+23), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (238, 238, 238), 1, cv2.LINE_AA)
        cv2.putText(canvas,
                    'Keys: 1..4 ND | [ ] alpha | l LR | x TEX | -/= STD  | ,/. GradX | v quality | t | f | c | s | q',
                    (12, base+47), cv2.FONT_HERSHEY_SIMPLEX,
                    0.50, (180, 202, 238), 1, cv2.LINE_AA)
        legend_width = 300
        legend = np.linspace(255, 0, legend_width, dtype=np.uint8).reshape(1, -1)
        legend = cv2.applyColorMap(legend, cv2.COLORMAP_TURBO)
        canvas[base+60:base+72, 10:10+legend_width] = np.repeat(legend, 12, axis=0)
        cv2.putText(canvas, f'TEX std={pipeline.texture_min_std:.2f} gradX={pipeline.texture_min_grad_x:.2f} | keep {pipeline.last_stats.get("texture_valid",0):.1f}%',
                    (320, base+71), cv2.FONT_HERSHEY_SIMPLEX, .42, (240, 240, 240), 1)
        cv2.putText(canvas, f'NEAR {self.min_depth:.2f}m',
                    (570, base+71), cv2.FONT_HERSHEY_SIMPLEX, .42, (240, 240, 240), 1)
        cv2.putText(canvas, f'FAR {self.max_depth:.2f}m | black=invalid | not for collision avoidance',
                    (730, base+71), cv2.FONT_HERSHEY_SIMPLEX, .42, (240, 240, 240), 1)
        if warning:
            cv2.putText(canvas, warning[:90], (12, base+88),
                        cv2.FONT_HERSHEY_SIMPLEX, .42, (80,170,255), 1, cv2.LINE_AA)
        elif pipeline.texture_check:
            msg = (f'TEXTURE rejected {pipeline.last_stats.get("texture_rejected",0):.1f}% '
                   f'of LR candidates | Quality colors: purple=LR reject, '
                   f'orange=texture reject, green=depth, blue=range reject')
            cv2.putText(canvas, msg, (12, base+88),
                        cv2.FONT_HERSHEY_SIMPLEX, .41, (170,200,205), 1, cv2.LINE_AA)
        return canvas, center, valid_percent


def save_snapshot(directory, frame, disp, depth, view, quality=None):
    out = Path(directory)
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S') + f'_{time.time_ns()%1000000000:09d}'
    path = out / stamp
    # Preserve original sensor buffers, without CLAHE or rectification.
    for name, im in [('left_raw.png', frame[3]), ('right_raw.png', frame[4]),
                     ('dashboard.png', view)]:
        dest = Path(f'{path}_{name}')
        if not cv2.imwrite(str(dest), im):
            raise OSError(f'Could not write {dest}')
    np.save(f'{path}_disparity_px.npy', disp)
    np.save(f'{path}_depth_m.npy', depth)
    if quality is not None:
        np.save(f'{path}_quality_class.npy', quality)
    print(f'[SAVED] {path}_* | raw pair + dashboard + disparity/depth arrays', flush=True)


def parse_cli():
    p = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument('--calibration', default='src/leap_stereo_camera/config/leap_v1_corrected_candidate.yaml')
    p.add_argument('--alpha', type=float, default=0.7)
    p.add_argument('--num-disparities', type=int, default=96)
    p.add_argument('--block-size', type=int, default=5)
    p.add_argument('--min-depth', type=float, default=0.12)
    p.add_argument('--max-depth', type=float, default=1.20)
    p.add_argument('--max-fps', type=float, default=12.0, help='FPS cap for processing (drop old frames)')
    p.add_argument('--contrast', choices=['raw','clahe'], default='raw')
    p.add_argument('--temporal-window', type=int, default=5,
                   help='Median history (1 disables); never fills missing current pixels')
    p.add_argument('--temporal-gate-px', type=float, default=1.5,
                   help='Current-vs-history disparity gate; preserve moving surfaces')
    p.add_argument('--spatial-window', type=int, choices=[0, 3, 5], default=3,
                   help='Edge-aware spatial median (0 disables)')
    p.add_argument('--spatial-gate-px', type=float, default=2.0)
    p.add_argument('--lr-check', action='store_true',
                   help='Enable costly left/right consistency check; reduces coverage and FPS')
    p.add_argument('--lr-threshold-px', type=float, default=1.5)
    p.add_argument('--texture-check', action='store_true',
                   help='Require local contrast and horizontal texture in BOTH matched IR images')
    p.add_argument('--texture-window', type=int, choices=[3,5,7,9,11], default=7)
    p.add_argument('--texture-min-std', type=float, default=1.0,
                   help='Min local graylevel standard deviation in 0..255 units')
    p.add_argument('--texture-min-grad-x', type=float, default=0.2,
                   help='Min mean abs horizontal gradient (intensity/px); 0 disables this gate')
    p.add_argument('--uniqueness-ratio', type=int, default=10)
    p.add_argument('--speckle-window-size', type=int, default=75)
    p.add_argument('--speckle-range', type=int, default=1)
    p.add_argument('--save-dir', default='datasets/leap_stereo/live_depth')
    p.add_argument('--replay-dir', default='', help='Debug only: replay left_*.png/right_*.png instead of LeapC')
    args = p.parse_args()
    if not 0 <= args.alpha <= 1:
        p.error('--alpha must be 0..1')
    if args.num_disparities < 16 or args.num_disparities % 16:
        p.error('--num-disparities must be >=16 and a multiple of 16')
    if args.block_size < 3 or not args.block_size % 2:
        p.error('--block-size must be odd and >=3')
    if args.min_depth <= 0 or args.max_depth <= args.min_depth:
        p.error('Expected 0 < --min-depth < --max-depth')
    if not 1 <= args.temporal_window <= 15:
        p.error('--temporal-window must be 1..15')
    if min(args.temporal_gate_px, args.spatial_gate_px, args.lr_threshold_px) <= 0:
        p.error('filter thresholds must be positive')
    if args.texture_min_std < 0 or args.texture_min_grad_x < 0:
        p.error('texture thresholds must be non-negative')
    if args.uniqueness_ratio < 0 or args.speckle_window_size < 0 or args.speckle_range < 0:
        p.error('SGBM quality settings must be non-negative')
    if args.max_fps <= 0 or args.max_fps > 60:
        p.error('--max-fps must be in (0,60]')
    return args


def run_gui(args, pipe, pull):

    rclpy.init(args=[])

    cloud_node = LeapPointCloud()

    dashboard = Dashboard(pipe.width, pipe.height, pipe.min_depth, pipe.max_depth)
    window = 'Leap Motion V1 - LIVE Stereo Depth (experimental)'
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, dashboard.mouse)
    blank = np.zeros((pipe.height, pipe.width), np.uint8)
    nodata = np.full((pipe.height, pipe.width), np.nan, np.float32)
    splash, _, _ = dashboard.compose(blank, blank, nodata, nodata,
                                        fps=0, frame_num=0, pipeline=pipe,
                                        warning='Waiting for two IR frames from LeapC...')
    cv2.imshow(window, splash)
    print('[CONTROL] q/ESC=quit, s=snapshot, c=raw/clahe, 1..4=ND 64/96/128/192, '
          '[ ]=alpha -/+0.1, l=LR, x=texture, -/= STD, ,/. gradient, v=quality map, t=temporal, f=spatial', flush=True)
    latest = None
    last_processed = 0.0
    first = time.monotonic()
    last_report = first
    processed_since = 0
    fps = 0.0
    count_processed = 0
    last_warning = ''
    center, valid = float('nan'), 0.0
    last_successful_result = None
    last_valid_packet_time = 0.0
    try:
        while True:
            packet, error = pull()
            if error:
                last_warning = str(error)
            now = time.monotonic()
            if packet is not None and now - last_processed >= 1.0 / args.max_fps:
                if last_valid_packet_time and now - last_valid_packet_time > 0.75:
                    pipe.reset_filters()  # never merge stale frames across camera stalls
                last_valid_packet_time = now
                last_processed = now
                latest = packet
                _, _, seq, left, right = packet
                try:
                    lrect, rrect, disp, depth = pipe.compute(left, right)

                    cloud_heatmap = show_heatmap(
                        depth,
                        pipe.min_depth,
                        pipe.max_depth,
                        reverse=True
                    )

                    cloud_node.publish_cloud(
                        disparity=disp,
                        Q=pipe.Q,
                        heatmap=cloud_heatmap,
                        stamp_ns=packet[0]
                    )
                    view, center, valid = dashboard.compose(lrect, rrect, disp, depth,
                                   fps=fps, frame_num=seq, pipeline=pipe, warning=last_warning)
                    cv2.imshow(window, view)

                    if pipe.wls_enabled and pipe.wls_show_confidence:

                        confidence_view = np.clip(
                            pipe.last_confidence, 0, 255
                        ).astype(np.uint8)

                        confidence_view = cv2.applyColorMap(
                            confidence_view,
                            cv2.COLORMAP_TURBO
                        )

                        cv2.imshow(
                            'WLS Confidence',
                            confidence_view
                        )

                        added = (
                            pipe.last_wls_added.astype(np.uint8) * 255
                        )

                        cv2.imshow(
                            'WLS Estimated Pixels',
                            added
                        )
                    last_successful_result = (packet, disp, depth, view)
                    last_warning = ''
                    count_processed += 1
                    processed_since += 1
                except (cv2.error, ValueError) as exc:
                    last_warning = f'Processing error: {exc}'
                    print('[ERROR]', last_warning, flush=True)
            if now - last_report >= 2:
                fps = processed_since / max(now - last_report, 0.001)
                processed_since = 0
                last_report = now
                if latest is not None:
                    print(f'[LIVE] fps={fps:.1f} nd={pipe.num_disparities} alpha={pipe.alpha:.1f} '
                          f'valid={valid:.1f}% raw={pipe.last_stats.get("raw_valid", 0):.1f}% '
                          f'LRkept={pipe.last_stats.get("lr_valid", 0):.1f}% '
                          f'TEXkept={pipe.last_stats.get("texture_valid",0):.1f}% '
                          f'TEXrejected={pipe.last_stats.get("texture_rejected",0):.1f}% '
                          f'center={fmt_depth(center)} frames_processed={count_processed}', flush=True)
                elif now - first > 4:
                    print('[WAIT] No stereo pair yet; check Ultraleap service and USB device', flush=True)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('w'):

                pipe.wls_enabled = not pipe.wls_enabled

                pipe.reset_filters()

                print(
                    f'[WLS] enabled={pipe.wls_enabled}',
                    flush=True
                )

                if not pipe.wls_enabled:
                    cv2.destroyAllWindows()
                    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
                    cv2.setMouseCallback(window, dashboard.mouse)

            elif key == ord('k'):

                pipe.wls_show_confidence = not pipe.wls_show_confidence

                print(
                    f'[WLS] confidence display={pipe.wls_show_confidence}',
                    flush=True
                )

            elif key == ord('c'):
                pipe.set_contrast('clahe' if pipe.contrast == 'raw' else 'raw')
                print('[CONFIG] contrast=' + pipe.contrast, flush=True)
            elif key == ord('l'):
                pipe.set_lr_check(not pipe.lr_check)
                print(f'[CONFIG] left-right consistency={pipe.lr_check}; extra SGBM compute when ON', flush=True)
            elif key == ord('x'):
                pipe.set_texture_check(not pipe.texture_check)
                print(f'[CONFIG] texture_check={pipe.texture_check} '
                      f'min_std={pipe.texture_min_std:.1f} '
                      f'min_grad_x={pipe.texture_min_grad_x:.1f}', flush=True)
            elif key in (ord('-'), ord('='), ord('+')):
                delta = -0.25 if key == ord('-') else 0.25
                pipe.set_texture_min_std(round(float(np.clip(pipe.texture_min_std + delta, 0, 100)), 2))
                print(f'[CONFIG] texture_min_std={pipe.texture_min_std:.2f} '
                      f'grad_x={pipe.texture_min_grad_x:.2f}', flush=True)
            elif key in (ord(','), ord('.')):
                delta = -0.10 if key == ord(',') else 0.10
                pipe.set_texture_min_grad_x(round(float(np.clip(pipe.texture_min_grad_x + delta, 0, 20)), 2))
                print(f'[CONFIG] texture_min_grad_x={pipe.texture_min_grad_x:.2f} '
                      f'std={pipe.texture_min_std:.2f}', flush=True)
            elif key == ord('v'):
                dashboard.show_quality = not dashboard.show_quality
                print(f'[CONFIG] diagnostic quality map={dashboard.show_quality}', flush=True)
            elif key == ord('t'):
                pipe.temporal_window = 1 if pipe.temporal_window > 1 else max(args.temporal_window, 5)
                pipe.history = deque(maxlen=pipe.temporal_window)
                print(f'[CONFIG] temporal_window={pipe.temporal_window}', flush=True)
            elif key == ord('f'):
                pipe.spatial_window = 0 if pipe.spatial_window > 0 else (args.spatial_window or 3)
                pipe.reset_filters()
                print(f'[CONFIG] spatial_window={pipe.spatial_window}', flush=True)
            elif key in (ord('1'), ord('2'), ord('3'), ord('4')):
                nd = {ord('1'):64, ord('2'):96, ord('3'):128, ord('4'):192}[key]
                pipe.set_disparities(nd)
                print(f'[CONFIG] numDisparities={nd}', flush=True)
            elif key in (ord('['), ord(']')):
                nxt = round(np.clip(pipe.alpha + (-0.1 if key==ord('[') else 0.1), 0., 1.), 1)
                if nxt != pipe.alpha:
                    pipe.set_alpha(nxt)
                    print(f'[CONFIG] alpha={nxt:.1f} fx={pipe.fx:.1f}px '
                          f'valid-map={pipe.map_valid_percent:.1f}%', flush=True)
            elif key == ord('s'):
                if last_successful_result is None:
                    print('[WAIT] Cannot save until a stereo frame is processed successfully')
                else:
                    snap_packet, snap_disp, snap_depth, snap_view = last_successful_result
                    save_snapshot(args.save_dir, snap_packet, snap_disp, snap_depth, snap_view, pipe.last_quality)
            elif key == ord('h'):
                print('Click bottom-right pane to probe median 7x7 depth. Black = invalid. '
                      'l toggles LR check; x texture; -/= STD by .25; ,/. gradX by .10; v quality map. '
                      'Moving objects are NOT motion-compensated. Calibration unchanged.')
            time.sleep(0.003)
    finally:
        cv2.destroyAllWindows()

        cloud_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
        print(f'[EXIT] Processed {count_processed} pairs; original calibration unchanged.', flush=True)


def run_replay(args, pipe):
    source = Path(args.replay_dir)
    pairs = []
    for l in sorted(source.glob('left_*.png')):
        r = source / l.name.replace('left_', 'right_', 1)
        if r.is_file():
            pairs.append((l, r))
    if not pairs:
        raise SystemExit(f'No paired left_XXXXXX.png/right_XXXXXX.png in {source}')
    print(f'[REPLAY] {len(pairs)} real image pairs from {source}; looping; no LeapC hardware needed')
    pos = 0
    last_emit = 0.0
    def pull():
        nonlocal pos, last_emit
        if time.monotonic() - last_emit < 1.0/args.max_fps:
            return None, ''
        lpath, rpath = pairs[pos]
        l = cv2.imread(str(lpath), cv2.IMREAD_GRAYSCALE)
        r = cv2.imread(str(rpath), cv2.IMREAD_GRAYSCALE)
        if l is None or r is None:
            raise RuntimeError(f'Unable to read {lpath} / {rpath}')
        packet = (time.time_ns(), None, pos, l, r)
        pos = (pos + 1) % len(pairs)
        last_emit = time.monotonic()
        return packet, ''
    run_gui(args, pipe, pull)


def run_leap(args, pipe):
    try:
        import leap
        from leap.enums import PolicyFlag
        from leapc_cffi import ffi
        from leap_capture import image_to_numpy  # exact working LeapC copy implementation
    except ImportError as exc:
        raise SystemExit('Activate .venv_leap and check leap_capture.py in the same tools/ folder. '
                         f'Import error: {exc}')

    class Listener(leap.Listener):
        def __init__(self):
            self.lock = threading.Lock()
            self.latest = None
            self.error = ''
            self.count = 0

        def on_image_event(self, event):
            try:
                if len(event.image) < 2:
                    raise ValueError('ImageEvent has fewer than 2 cameras')
                # Both buffers are copied while LeapC ImageEvent pointers are valid.
                left = image_to_numpy(event.image[0], ffi)
                right = image_to_numpy(event.image[1], ffi)
                with self.lock:
                    self.count += 1
                    self.latest = (time.time_ns(), getattr(event, 'timestamp', None),
                                   self.count, left, right)
            except Exception as exc:
                with self.lock:
                    self.error = f'{type(exc).__name__}: {exc}'

        def pull(self):
            with self.lock:
                packet, self.latest = self.latest, None
                error, self.error = self.error, ''
            return packet, error

    listener = Listener()
    connection = leap.Connection()
    connection.add_listener(listener)
    with connection.open():
        connection.set_tracking_mode(leap.TrackingMode.Desktop)
        connection.set_policy_flags(flags_to_set=[PolicyFlag.Images])
        print('[LEAP] Live ImageEvents enabled; callback copies raw stereo pair only', flush=True)
        run_gui(args, pipe, listener.pull)


def main():
    args = parse_cli()
    pipe = LiveStereoDepth(args.calibration, alpha=args.alpha,
        num_disparities=args.num_disparities, block_size=args.block_size,
        min_depth=args.min_depth, max_depth=args.max_depth, contrast=args.contrast,
        temporal_window=args.temporal_window, temporal_gate_px=args.temporal_gate_px,
        spatial_window=args.spatial_window, spatial_gate_px=args.spatial_gate_px,
        lr_check=args.lr_check, lr_threshold_px=args.lr_threshold_px,
        texture_check=args.texture_check, texture_window=args.texture_window,
        texture_min_std=args.texture_min_std,
        texture_min_grad_x=args.texture_min_grad_x,
        uniqueness_ratio=args.uniqueness_ratio,
        speckle_window_size=args.speckle_window_size, speckle_range=args.speckle_range)
    print(f'[CALIB] {args.calibration} | resolution={pipe.width}x{pipe.height} '
          f'B={pipe.rect_baseline*1000:.2f}mm fx_rect={pipe.fx:.1f}px '
          f'alpha={pipe.alpha:.1f} map_valid={pipe.map_valid_percent:.1f}% '
          f'ND={pipe.num_disparities} temporal={pipe.temporal_window} spatial={pipe.spatial_window} '
          f'LR={pipe.lr_check} TEXTURE={pipe.texture_check} '
          f'texture_win={pipe.texture_window} std>={pipe.texture_min_std:.2f} '
          f'gradX>={pipe.texture_min_grad_x:.2f} '
          f'depth_range={pipe.min_depth:.2f}..{pipe.max_depth:.2f}m',
          flush=True)
    print('[NOTE] Experimental depth. Invalid pixels stay invalid; temporal median will NOT '
          'fill missing depth. Only stable-camera scenes should use temporal smoothing.', flush=True)
    if args.num_disparities >= 192:
        print('[CAUTION] ND>=192 removes a wide search border; LR check may remove MORE pixels. '
              'Try ND=64/96 for farther scenes if measured disparity permits.', flush=True)
    print('[NOTE] LIVE depth is EXPERIMENTAL; camera alone is not safe for robot navigation.', flush=True)
    if args.replay_dir:
        run_replay(args, pipe)
    else:
        run_leap(args, pipe)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n[EXIT] Interrupted', flush=True)
