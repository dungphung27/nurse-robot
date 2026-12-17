#!/usr/bin/env python3
"""Offline tests. Does not require a Leap Motion device or LeapC bindings."""
import csv
import sys
import tempfile
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from leap_capture import save_pair, next_index, render_preview


def main():
    rng = np.random.default_rng(2026)
    original0 = rng.integers(0, 90, (240, 640), dtype=np.uint8)
    original1 = np.roll(original0, 7, axis=1)
    left_copy = original0.copy()
    right_copy = original1.copy()
    preview = render_preview(original0, original1, 'clahe', 73, 0)
    assert preview.shape == (315, 1288, 3)
    # Contrast adjustment must not affect IR samples stored in calibration images.
    assert np.array_equal(original0, left_copy) and np.array_equal(original1, right_copy)
    with tempfile.TemporaryDirectory() as tmp:
        a, b = save_pair(tmp, original0, original1, timestamp_ns=1795000000000000000,
                         source_timestamp=123, sequence=73)
        assert a.name == 'left_000000.png' and b.name == 'right_000000.png'
        assert np.array_equal(cv2.imread(str(a), cv2.IMREAD_UNCHANGED), left_copy)
        assert np.array_equal(cv2.imread(str(b), cv2.IMREAD_UNCHANGED), right_copy)
        assert next_index(Path(tmp)) == 1
        a2, b2 = save_pair(tmp, original0, original1, timestamp_ns=1795000000000000001)
        assert a2.name == 'left_000001.png' and b2.name == 'right_000001.png'
        rows = list(csv.DictReader(open(Path(tmp) / 'pairs.csv', newline='', encoding='utf-8')))
        assert len(rows) == 2 and rows[0]['event_number'] == '73'
        assert rows[0]['leap_timestamp_raw'] == '123'
        assert rows[0]['left_file'] == a.name and rows[0]['right_file'] == b.name
        assert len(list(Path(tmp).glob('*.part'))) == 0
    print('PASS: preview unchanged raw data, synchronized PNG pair save, CSV manifest, no overwrite')


if __name__ == '__main__':
    main()
