"""Pure OpenCV stereo geometry; no ROS or Leap SDK dependency.

Stereo depth is *disabled* without measured stereo calibration.
Camera optical coordinates: +X right, +Y down, +Z forward.
"""
from dataclasses import dataclass
from pathlib import Path
import cv2
import numpy as np
import yaml


@dataclass
class CalibratedStereo:
    width: int
    height: int
    K1: np.ndarray
    D1: np.ndarray
    K2: np.ndarray
    D2: np.ndarray
    R: np.ndarray
    T: np.ndarray
    R1: np.ndarray
    R2: np.ndarray
    P1: np.ndarray
    P2: np.ndarray
    Q: np.ndarray
    left_maps: tuple
    right_maps: tuple

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            d = yaml.safe_load(f)
        w = int(d['image_width']); h = int(d['image_height'])
        def mat(k, shape):
            a = np.asarray(d[k], dtype=np.float64)
            return a.reshape(shape)
        K1, K2 = mat('K1', (3, 3)), mat('K2', (3, 3))
        D1, D2 = np.asarray(d['D1'], np.float64), np.asarray(d['D2'], np.float64)
        R, T = mat('R', (3, 3)), mat('T_m', (3, 1))
        baseline = float(np.linalg.norm(T))
        if not np.isfinite(baseline) or not 0.005 < baseline < 0.30:
            raise ValueError(f'Implausible stereo baseline {baseline}m; check units/calibration')
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            K1, D1, K2, D2, (w, h), R, T, flags=cv2.CALIB_ZERO_DISPARITY,
            alpha=0)
        if P2[0, 3] >= 0:
            raise ValueError('Camera order/baseline inconsistent: expected right-camera P2[0,3]<0. '
                             'Swap left/right images and recalibrate.')
        left_maps = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (w, h), cv2.CV_32FC1)
        right_maps = cv2.initUndistortRectifyMap(K2, D2, R2, P2, (w, h), cv2.CV_32FC1)
        return cls(w, h, K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q, left_maps, right_maps)

    def rectify(self, left, right):
        if left.shape != (self.height, self.width) or right.shape != left.shape:
            raise ValueError(f'Expected {self.width}x{self.height} mono8 images; '
                             f'got {left.shape} and {right.shape}')
        l = cv2.remap(left, *self.left_maps, cv2.INTER_LINEAR)
        r = cv2.remap(right, *self.right_maps, cv2.INTER_LINEAR)
        return l, r

    def process(self, left, right, num_disparities=96, block_size=5,
                min_depth=0.12, max_depth=1.50):
        if num_disparities % 16 or num_disparities < 16:
            raise ValueError('num_disparities must be positive multiple of 16')
        if block_size < 3 or block_size % 2 == 0:
            raise ValueError('block_size must be odd and >=3')
        l, r = self.rectify(left, right)
        matcher = cv2.StereoSGBM_create(
            minDisparity=0, numDisparities=num_disparities,
            blockSize=block_size, P1=8*block_size**2, P2=32*block_size**2,
            disp12MaxDiff=1, uniquenessRatio=8, speckleWindowSize=50,
            speckleRange=2, preFilterCap=31, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        disp = matcher.compute(l, r).astype(np.float32) / 16.0
        disp[disp <= 0] = np.nan
        # For stereoRectify horizontal baseline: z = fx * B / disparity.
        fx = float(self.P1[0, 0])
        baseline = abs(float(self.P2[0, 3]) / float(self.P2[0, 0]))
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = (fx * baseline) / disp
        depth[(depth < min_depth) | (depth > max_depth) | ~np.isfinite(depth)] = np.nan
        disp[~np.isfinite(depth)] = np.nan
        return l, r, disp, depth

    def xyz(self, depth, stride=4):
        # Values computed from rectified left projection matrix.
        z = depth[::stride, ::stride]
        v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        valid = np.isfinite(z)
        z = z[valid]
        x = (u[valid] - float(self.P1[0, 2])) * z / float(self.P1[0, 0])
        y = (v[valid] - float(self.P1[1, 2])) * z / float(self.P1[1, 1])
        return np.column_stack([x, y, z]).astype('<f4', copy=False)
