#!/usr/bin/env python3
"""Run ONLY with stationary robot in an empty Gazebo world."""
import argparse
import math
import os
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--topic', default='/scan')
    p.add_argument('--max-distance', type=float, default=0.60)
    p.add_argument('--margin-deg', type=float, default=1.0)
    p.add_argument('--samples', type=int, default=30)
    p.add_argument('--write', action='store_true')
    a = p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '34' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        p.error('Simulation only: ROS_DOMAIN_ID=34 ROS_LOCALHOST_ONLY=1')
    if a.samples < 5 or a.max_distance <= 0 or not 0 <= a.margin_deg <= 5:
        p.error('Invalid calibration settings')
    rclpy.init(args=[])
    node = rclpy.create_node('nurse_scan_calibration')
    frames = []
    def cb(m):
        if len(frames) < a.samples:
            frames.append(m)
    sub = node.create_subscription(LaserScan, a.topic, cb, qos_profile_sensor_data)
    deadline = time.monotonic() + 45
    try:
        while rclpy.ok() and len(frames) < a.samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(frames) != a.samples:
        raise SystemExit(f'Only {len(frames)} scans received; no config written')
    m = frames[0]
    n = len(m.ranges)
    step = m.angle_increment
    if not n or not math.isfinite(step) or step == 0:
        raise SystemExit('Invalid scan geometry')
    for f in frames:
        if (len(f.ranges) != n or f.header.frame_id != m.header.frame_id or
            abs(f.angle_min-m.angle_min) > 1e-6 or abs(f.angle_increment-step) > 1e-8):
            raise SystemExit('Scan geometry changed; no config written')
    votes = [sum(math.isfinite(f.ranges[i]) and f.range_min <= f.ranges[i]
                 <= min(a.max_distance, f.range_max) for f in frames) for i in range(n)]
    hits = [i for i, v in enumerate(votes) if v >= math.ceil(0.9*a.samples)]
    if not hits:
        raise SystemExit('No persistent nearby hits; inspect raw scan and distance limit')
    pad = math.ceil(math.radians(a.margin_deg)/abs(step))
    mask = set()
    # Wrap only for a full 360-degree scanner.
    circular = abs(n*abs(step)-2*math.pi) <= 2.1*abs(step)
    for i in hits:
        for j in range(i-pad, i+pad+1):
            if circular:
                mask.add(j % n)
            elif 0 <= j < n:
                mask.add(j)
    if len(mask)/n > 0.35:
        raise SystemExit(f'Mask would remove {len(mask)/n:.1%} of scan; inspect robot and settings first')
    groups = []
    for i in sorted(mask):
        if not groups or i != groups[-1][-1]+1:
            groups.append([i])
        else:
            groups[-1].append(i)
    lines = ['scan_to_scan_filter_chain:', '  ros__parameters:']
    print(f'Frame: {m.header.frame_id}; {n} beams; {len(mask)} masked ({len(mask)/n:.1%})')
    for k, g in enumerate(groups, 1):
        x = m.angle_min+g[0]*step
        y = m.angle_min+g[-1]*step
        lo, hi = min(x,y)-abs(step)*0.5, max(x,y)+abs(step)*0.5
        print(f'  {k}: {math.degrees(lo):.2f} .. {math.degrees(hi):.2f} deg')
        lines.extend([f'    filter{k}:', f'      name: self_mask_{k}',
                      '      type: laser_filters/LaserScanAngularBoundsFilterInPlace',
                      '      params:', f'        lower_angle: {lo:.10f}',
                      f'        upper_angle: {hi:.10f}', '        replace_with_nan: true'])
    out = Path(__file__).resolve().parents[1]/'config/scan_self_filter.yaml'
    if a.write:
        if out.exists():
            out.with_suffix('.yaml.bak').write_bytes(out.read_bytes())
        out.write_text('\n'.join(lines)+'\n')
        print('Saved:', out)
    else:
        print('Preview only. Inspect raw scan; rerun with --write to save.')

if __name__ == '__main__':
    main()
