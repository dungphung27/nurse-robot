#!/usr/bin/env python3
"""Leap Motion V1 stereo IR acquisition via the LeapC ImageEvent API.

Both camera buffers originate from ONE ImageEvent; they are copied before the
callback returns (the underlying C buffers are temporary). Preview enhancement
never alters the raw uint8 images saved as PNG or forwarded to the ROS bridge.

Dependencies: leapc-python-bindings, numpy, OpenCV. Uses only standard LeapC;
no UVC firmware modification is required.
"""
import argparse
import csv
from collections import deque
from datetime import datetime, timezone
import os
from pathlib import Path
import socket
import struct
import threading
import time

import cv2
import numpy as np

# Unchanged protocol, compatible with leap_ros_receiver.py in the previous patch.
HEADER = struct.Struct('!4sQHHII')


def image_to_numpy(img, ffi):
    """Immediately copy a LeapC mono8 image from volatile C memory."""
    props = img.c_data.properties
    w, h, bpp = int(props.width), int(props.height), int(props.bpp)
    if not (0 < w <= 4096 and 0 < h <= 4096):
        raise ValueError(f'Invalid Leap image dimensions: {w} x {h}')
    if bpp != 1:
        raise ValueError(f'Only mono8 IR supported; bpp={bpp}')
    ptr = ffi.cast('uint8_t*', img.c_data.data) + int(img.c_data.offset)
    return np.frombuffer(ffi.buffer(ptr, w * h), np.uint8).reshape(h, w).copy()


def send_pair(sock, timestamp_ns, left, right):
    """Send synchronized pair using existing length-delimited lossless PNG TCP protocol."""
    if (left.ndim != 2 or right.ndim != 2 or left.shape != right.shape or
            left.dtype != np.uint8 or right.dtype != np.uint8):
        raise ValueError('Both IR frames must be equal-size mono8 images')
    success_l, encoded_l = cv2.imencode('.png', left)
    success_r, encoded_r = cv2.imencode('.png', right)
    if not success_l or not success_r:
        raise RuntimeError('Could not encode images as lossless PNG')
    h, w = left.shape
    if h >= 65536 or w >= 65536:
        raise ValueError('Image size exceeds TCP protocol limits')
    a, b = encoded_l.tobytes(), encoded_r.tobytes()
    sock.sendall(HEADER.pack(b'LPR1', int(timestamp_ns), h, w, len(a), len(b)))
    sock.sendall(a)
    sock.sendall(b)


def next_index(directory):
    """Never overwrite a previous acquisition when the script is restarted."""
    used = []
    for pattern in ('left_*.png', 'right_*.png'):
        for p in directory.glob(pattern):
            try:
                used.append(int(p.stem.split('_')[-1]))
            except (ValueError, IndexError):
                continue
    return 1 + max(used, default=-1)


def save_pair(directory, left, right, *, timestamp_ns=None, source_timestamp=None, sequence=None):
    """Save both ORIGINAL mono8 buffers as lossless paired PNGs with CSV metadata."""
    path = Path(directory)
    path.mkdir(parents=True, exist_ok=True)
    if left.dtype != np.uint8 or left.shape != right.shape or right.dtype != np.uint8:
        raise ValueError('Cannot save mismatched or non-mono8 stereo pair')
    idx = next_index(path)
    lp = path / f'left_{idx:06d}.png'
    rp = path / f'right_{idx:06d}.png'
    # Write temp files first so a failed encode never silently creates half a pair.
    ok_l, buf_l = cv2.imencode('.png', left)
    ok_r, buf_r = cv2.imencode('.png', right)
    if not ok_l or not ok_r:
        raise OSError('Cannot encode original IR pair as PNG')
    tmp_l, tmp_r = Path(str(lp) + '.part'), Path(str(rp) + '.part')
    try:
        tmp_l.write_bytes(buf_l.tobytes())
        tmp_r.write_bytes(buf_r.tobytes())
        os.replace(tmp_l, lp)
        os.replace(tmp_r, rp)
    except Exception:
        tmp_l.unlink(missing_ok=True)
        tmp_r.unlink(missing_ok=True)
        lp.unlink(missing_ok=True)
        rp.unlink(missing_ok=True)
        raise

    host_ns = int(timestamp_ns if timestamp_ns is not None else time.time_ns())
    manifest = path / 'pairs.csv'
    is_new = not manifest.exists() or manifest.stat().st_size == 0
    with manifest.open('a', newline='', encoding='utf-8') as out:
        writer = csv.writer(out)
        if is_new:
            writer.writerow(['pair_id', 'left_file', 'right_file', 'host_timestamp_ns',
                             'host_utc', 'leap_timestamp_raw', 'event_number', 'width', 'height'])
        writer.writerow([idx, lp.name, rp.name, host_ns,
                         datetime.fromtimestamp(host_ns / 1e9, timezone.utc).isoformat(),
                         '' if source_timestamp is None else source_timestamp,
                         '' if sequence is None else sequence, left.shape[1], left.shape[0]])
    print(f'[SAVED] pair {idx:06d}: {lp.name} + {rp.name} ({left.shape[1]}x{left.shape[0]})', flush=True)
    return lp, rp


VIS_MODES = ('clahe', 'raw', 'auto')


def render_preview(left, right, mode, frame_number, saved, warning=''):
    """Render source0/source1 side-by-side; enhancement ONLY for display."""
    if mode == 'clahe':
        cl = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        l, r = cl.apply(left), cl.apply(right)
    elif mode == 'auto':
        def stretch(a):
            lo, hi = np.percentile(a, (2, 98))
            if hi <= lo:
                return a.copy()
            return np.clip((a.astype(np.float32) - lo) * 255.0 / (hi - lo),
                           0, 255).astype(np.uint8)
        l, r = stretch(left), stretch(right)
    else:
        l, r = left, right
    height, width = left.shape
    margin = 8
    canvas = np.full((height + 75, 2 * width + margin, 3), 28, np.uint8)
    canvas[37:37 + height, :width, :] = cv2.cvtColor(l, cv2.COLOR_GRAY2BGR)
    canvas[37:37 + height, width + margin:, :] = cv2.cvtColor(r, cv2.COLOR_GRAY2BGR)
    cv2.putText(canvas, 'LEFT / image[0]', (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                .62, (120, 230, 110), 1, cv2.LINE_AA)
    cv2.putText(canvas, 'RIGHT / image[1]', (width + margin + 10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, .62, (120, 230, 110), 1, cv2.LINE_AA)
    foot = f'Event: {frame_number} | Saved: {saved} | view: {mode} (display only) | s=save  c=contrast  q=quit'
    cv2.putText(canvas, foot, (8, height + 61), cv2.FONT_HERSHEY_SIMPLEX,
                .48, (235, 235, 235), 1, cv2.LINE_AA)
    if warning:
        cv2.putText(canvas, warning[:100], (8, height + 33),
                    cv2.FONT_HERSHEY_SIMPLEX, .42, (0, 170, 255), 1, cv2.LINE_AA)
    return canvas


def main():
    ap = argparse.ArgumentParser(description='Capture synchronized Leap Motion V1 raw stereo IR')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=18933)
    ap.add_argument('--preview', action='store_true', help='Side-by-side IR window')
    ap.add_argument('--max-fps', type=float, default=20., help='Processing FPS cap, <=0 for uncapped')
    ap.add_argument('--save-dir', default='', help='Directory within workspace for raw PNG stereo pairs')
    ap.add_argument('--no-stream', action='store_true', help='No TCP; local preview/capture only')
    ap.add_argument('--view', choices=VIS_MODES, default='clahe',
                    help='Contrast enhancement for preview only; saves always RAW')
    args = ap.parse_args()
    if args.port < 1 or args.port > 65535:
        ap.error('Port must be 1..65535')
    if not args.preview and args.no_stream:
        ap.error('With --no-stream, use --preview to interact with the capture')

    try:
        import leap
        from leap.enums import PolicyFlag
        from leapc_cffi import ffi
    except ImportError as exc:
        raise SystemExit('LeapC Python bindings missing. Activate .venv_leap. Error: ' + str(exc))

    class IRListener(leap.Listener):
        def __init__(self):
            self.lock = threading.Lock()
            self.latest = None
            self.count = 0
            self.error = ''
            self.last_seen = 0.

        def on_image_event(self, event):
            try:
                if len(event.image) < 2:
                    raise ValueError(f'ImageEvent exposes {len(event.image)} images, require 2')
                # Both must be copied during SAME callback, before LeapC reuses C buffers.
                l = image_to_numpy(event.image[0], ffi)
                r = image_to_numpy(event.image[1], ffi)
                if l.shape != r.shape:
                    raise ValueError(f'Left/right shape mismatch: {l.shape} vs {r.shape}')
                ts_ns = time.time_ns()  # HOST receive time, not sensor exposure time.
                src_ts = getattr(event, 'timestamp', None)
                if src_ts is not None:
                    try:
                        src_ts = int(src_ts)
                    except (TypeError, ValueError):
                        src_ts = None
                with self.lock:
                    self.count += 1
                    self.latest = (ts_ns, src_ts, self.count, l, r)
                    self.last_seen = time.monotonic()
            except Exception as exc:
                with self.lock:
                    self.error = f'{type(exc).__name__}: {exc}'

        def take_latest(self):
            with self.lock:
                result, self.latest = self.latest, None
                error = self.error
            return result, error

    listener = IRListener()
    connection = leap.Connection()
    connection.add_listener(listener)
    tcp = None
    mode = args.view
    saved = 0
    last_processed = 0.
    last_wait_message = time.monotonic()
    try:
        with connection.open():
            connection.set_tracking_mode(leap.TrackingMode.Desktop)
            connection.set_policy_flags(flags_to_set=[PolicyFlag.Images])
            print('[LEAP] Image policy enabled. Waiting for 2 IR frames / ImageEvent...', flush=True)
            print('[CONTROL] s = save ORIGINAL stereo pair, c = contrast mode, q = quit', flush=True)
            while True:
                pair, error = listener.take_latest()
                if pair is None:
                    time.sleep(0.01)
                    if time.monotonic() - last_wait_message > 5:
                        print('[WAIT] No stereo ImageEvent yet. ' + error, flush=True)
                        last_wait_message = time.monotonic()
                    continue
                timestamp_ns, sensor_ts, frame_num, left, right = pair
                now = time.monotonic()
                if args.max_fps > 0 and now - last_processed < 1.0 / args.max_fps:
                    continue
                last_processed = now
                last_wait_message = now

                # Preserve the sender wire format if ROS receiver is running.
                if not args.no_stream:
                    if tcp is None:
                        try:
                            tcp = socket.create_connection((args.host, args.port), timeout=1.0)
                            tcp.settimeout(5.0)
                            print(f'[TCP] Connected {args.host}:{args.port}', flush=True)
                        except OSError as exc:
                            print(f'[WAIT] ROS receiver unavailable: {exc}', flush=True)
                    if tcp is not None:
                        try:
                            send_pair(tcp, timestamp_ns, left, right)
                        except OSError as exc:
                            print(f'[WARN] ROS TCP disconnected: {exc}', flush=True)
                            tcp.close()
                            tcp = None

                if args.preview:
                    # A visually identical pair may also result from a uniform dark scene.
                    # This is only a diagnostic hint, NOT evidence of a broken camera.
                    avgdiff = float(np.mean(cv2.absdiff(left, right)))
                    warning = 'Very low left-right difference; try textured object at 20-30 cm' if avgdiff < 0.3 else ''
                    canvas = render_preview(left, right, mode, frame_num, saved, warning)
                    cv2.imshow('Leap Motion Stereo IR: two cameras', canvas)
                    key = cv2.waitKey(1) & 0xff
                    if key == ord('q') or key == 27:
                        break
                    if key == ord('c'):
                        mode = VIS_MODES[(VIS_MODES.index(mode) + 1) % len(VIS_MODES)]
                        print('[VIEW] ' + mode + ' (display only; saved images unchanged)', flush=True)
                    if key == ord('s'):
                        if not args.save_dir:
                            print('[INFO] Pass --save-dir datasets/leap_stereo/ir_pairs to save images', flush=True)
                        else:
                            try:
                                save_pair(args.save_dir, left, right,
                                          timestamp_ns=timestamp_ns,
                                          source_timestamp=sensor_ts,
                                          sequence=frame_num)
                                saved += 1
                            except OSError as exc:
                                print(f'[ERROR] Saving images failed: {exc}', flush=True)
                if frame_num % 300 == 0:
                    print(f'[STATS] callback events={frame_num}; shape={left.shape}; saved={saved}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if tcp is not None:
            tcp.close()
        if args.preview:
            cv2.destroyAllWindows()
        print(f'[EXIT] Saved {saved} synchronized pairs', flush=True)


if __name__ == '__main__':
    main()
