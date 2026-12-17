#!/usr/bin/env python3
"""Offline test: no Leap hardware or ROS required."""
import importlib.util
from pathlib import Path
import sys
import tempfile

import cv2
import numpy as np
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'leap_depth_live.py'
spec = importlib.util.spec_from_file_location('leap_depth_live', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def main():
    w, h = 640, 240
    f, B, d = 400.0, 0.04, 64
    K = [[f, 0, w/2], [0, f, h/2], [0, 0, 1]]
    calibration = dict(image_width=w, image_height=h, K1=K, K2=K,
                       D1=[0, 0, 0, 0, 0], D2=[0, 0, 0, 0, 0],
                       R=np.eye(3).tolist(), T_m=[[-B], [0], [0]])
    with tempfile.TemporaryDirectory() as scratch:
        filename = Path(scratch) / 'synthetic.yaml'
        filename.write_text(yaml.safe_dump(calibration))
        pipe = mod.LiveStereoDepth(filename, alpha=0.7, num_disparities=96,
                                   min_depth=0.10, max_depth=1.20)
        assert abs(pipe.fx - f) < 1.0, pipe.fx
        # Right image observes the same physical scene 64 pixels to the LEFT.
        rng = np.random.default_rng(2026)
        left = rng.integers(0, 256, size=(h, w), dtype=np.uint8)
        right = np.zeros_like(left)
        right[:, :-d] = left[:, d:]
        lrect, rrect, disparity, depth = pipe.compute(left, right)
        area = depth[50:190, 200:550]
        vals = area[np.isfinite(area)]
        assert len(vals) > 10000, f'Too few valid pixels: {len(vals)}'
        expected = f * B / d  # 0.25 m
        median_depth = float(np.median(vals))
        assert abs(median_depth - expected) < 0.02, (median_depth, expected)
        assert abs(np.nanmedian(disparity[50:190, 200:550]) - d) < 1.0
        img = mod.show_heatmap(depth, 0.1, 1.2, reverse=True)
        assert img.shape == (h, w, 3)
        assert (img[~np.isfinite(depth)] == 0).all()
        ui = mod.Dashboard(w, h, 0.1, 1.2)
        canvas, center, valid = ui.compose(lrect, rrect, disparity, depth,
                                           fps=12.0, frame_num=15, pipeline=pipe)
        assert canvas.shape == (ui.TOP + 2*h + ui.FOOT, 2*w, 3)
        assert abs(center-expected) < 0.02
        assert valid > 20
        frame = (123, None, 15, left, right)
        mod.save_snapshot(Path(scratch) / 'snapshots', frame, disparity, depth, canvas)
        assert len(list((Path(scratch)/'snapshots').glob('*_left_raw.png'))) == 1
        assert len(list((Path(scratch)/'snapshots').glob('*_depth_m.npy'))) == 1
        pipe.set_disparities(128)
        pipe.set_alpha(0.6)
        assert pipe.num_disparities == 128
        print(f'PASS: synthetic stereo disparity={d}px, expected Z={expected:.3f}m; '
              f'measured median Z={median_depth:.3f}m; depth_valid={valid:.1f}%; '
              'snapshot and runtime parameter changes tested')


if __name__ == '__main__':
    main()
