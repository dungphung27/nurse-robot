#!/usr/bin/env python3
"""Verify lossless PNG stereo frame TCP framing WITHOUT Leap / ROS dependencies."""
import sys
import socket
import threading
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parents[1] / 'tools'))
from leap_capture import send_pair, HEADER


def recv_exact(sock, n):
    data = bytearray()
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        assert chunk
        data.extend(chunk)
    return bytes(data)


def run():
    import cv2
    a, b = socket.socketpair()
    src = np.random.default_rng(1).integers(0, 256, (240, 640), dtype=np.uint8)
    dst = np.roll(src, 3, axis=1)
    thread = threading.Thread(target=send_pair, args=(a, 1234567890123, src, dst))
    thread.start()
    magic, stamp, h, w, n1, n2 = HEADER.unpack(recv_exact(b, HEADER.size))
    l = cv2.imdecode(np.frombuffer(recv_exact(b, n1), np.uint8), cv2.IMREAD_GRAYSCALE)
    r = cv2.imdecode(np.frombuffer(recv_exact(b, n2), np.uint8), cv2.IMREAD_GRAYSCALE)
    thread.join(5)
    a.close(); b.close()
    assert magic == b'LPR1' and stamp == 1234567890123
    assert (h, w) == src.shape
    assert np.array_equal(l, src) and np.array_equal(r, dst)
    print('PASS: synchronized stereo packet + lossless TCP PNG transport (synthetic)')


if __name__ == '__main__':
    run()
