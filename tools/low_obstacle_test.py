#!/usr/bin/env python3
"""Unmarked low objects (simulation): a box lower than the 2D LiDAR (0.27 m)
is dropped on the robot's planned route - nobody drew it, it is not in the
map - and the robot is sent to the goal.

Measures per run: whether the job completes, the smallest gap between the
robot body and the box (ground truth; 0 = touched it), whether the robot
climbed onto it, and what the safety supervisor did.

  python3 tools/low_obstacle_test.py                     # 3 routes x 2 heights
  python3 tools/low_obstacle_test.py --heights 0.12 --routes 1

Results: docs/low_obstacles/low_obstacles.{csv,md}
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

WS = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(WS, 'src', 'masonassist_description', 'scripts'))
from eval_metrics import footprint, polygon_distance  # noqa: E402

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

API = 'http://localhost:8080'
OUT = os.path.join(WS, 'docs', 'low_obstacles')
# (goal, box centre ~2.2 m along the planned route from the dock, open ground around it)
ROUTES = [((4.5, 0.0), (2.2, 0.0)), ((-4.0, 1.0), (-2.18, 0.27)), ((3.5, 1.0), (2.15, 0.37))]
BOX_M = 0.5            # footprint, square
TIMEOUT_S = 180


def call(path, body=None):
    req = urllib.request.Request(API + path, json.dumps(body).encode() if body is not None else None,
                                 {'Content-Type': 'application/json'})
    try:
        return json.loads(urllib.request.urlopen(req, timeout=5).read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def restart():
    r = subprocess.run([os.path.join(WS, 'start_demo.sh'), '--restart', '--headless', '--fresh-queue'],
                       capture_output=True, text=True, timeout=300)
    return r.returncode == 0


def spawn_box(x, y, h):
    sdf = (f"<sdf version='1.9'><model name='low_box'><static>true</static><pose>{x} {y} {h / 2} 0 0 0</pose>"
           f"<link name='link'><collision name='c'><geometry><box><size>{BOX_M} {BOX_M} {h}</size></box></geometry>"
           f"</collision><visual name='v'><geometry><box><size>{BOX_M} {BOX_M} {h}</size></box></geometry>"
           f"</visual></link></model></sdf>")
    req = 'sdf: "' + sdf.replace('"', '\\"') + '"'
    r = subprocess.run(['gz', 'service', '-s', '/world/masonassist_world/create', '--reqtype', 'gz.msgs.EntityFactory',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                       capture_output=True, text=True, timeout=20)
    return 'true' in r.stdout


class Truth:
    def __init__(self, node):
        self.pose = None
        node.create_subscription(Odometry, '/ground_truth/odom', self._cb, 10)

    def _cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def run(truth, goal, box, h):
    row = {'goal': f'{goal[0]:g},{goal[1]:g}', 'box_at': f'{box[0]:g},{box[1]:g}', 'height_m': h}
    if not restart():
        return {**row, 'result': 'start_failed'}
    time.sleep(3)
    if not spawn_box(*box, h):
        return {**row, 'result': 'spawn_failed'}
    time.sleep(2)
    z0 = truth.pose[2] if truth.pose else 0.0
    hb = BOX_M / 2
    poly = [(box[0] + hb, box[1] + hb), (box[0] - hb, box[1] + hb), (box[0] - hb, box[1] - hb), (box[0] + hb, box[1] - hb)]
    r = call('/api/goal', {'x': goal[0], 'y': goal[1]})
    if 'error' in r:
        return {**row, 'result': 'goal_rejected', 'reason': r['error']}
    gap, climb, reasons, phase, t0 = math.inf, 0.0, set(), None, time.monotonic()
    while time.monotonic() - t0 < TIMEOUT_S:
        s = call('/api/state')
        if truth.pose:
            x, y, z, yaw = truth.pose
            gap = min(gap, polygon_distance(footprint(x, y, yaw), poly))
            climb = max(climb, z - z0)
        reason = (s.get('supervisor') or {}).get('reason')
        if reason not in (None, 'ok', 'stale_cmd', 'cancelled'):
            reasons.add(reason)
        m = s.get('mission') or {}
        phase = m.get('phase')
        if phase in ('complete', 'failed', 'aborted'):
            break
        time.sleep(0.2)
    else:
        phase = 'timeout'
    row.update(result=phase, reason=(s.get('mission') or {}).get('abort_reason'), time_s=round(time.monotonic() - t0),
               min_gap_m=round(gap, 2), climbed_m=round(climb, 3), supervisor=','.join(sorted(reasons)) or 'none',
               live_map_cells=(s.get('live_map') or {}).get('count'))
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--heights', default='0.12,0.2')
    ap.add_argument('--routes', type=int, default=len(ROUTES))
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--tag', default='', help='suffix for the output file names')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('low_obstacle_test')
    truth = Truth(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    rows = []
    for h in [float(v) for v in args.heights.split(',')]:
        for goal, box in ROUTES[:args.routes]:
            rows.append(run(truth, goal, box, h))
            print(rows[-1], flush=True)
    cols = ['height_m', 'goal', 'box_at', 'result', 'reason', 'time_s', 'min_gap_m', 'climbed_m', 'supervisor',
            'live_map_cells']
    base = os.path.join(args.out, 'low_obstacles' + args.tag)
    with open(base + '.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    with open(base + '.md', 'w') as f:
        f.write('| Box height | Goal | Box at | Result | Time | Closest gap | Climbed | Supervisor |\n|---|---|---|---|---|---|---|---|\n')
        for r in rows:
            f.write(f"| {r['height_m']} m | {r['goal']} | {r['box_at']} | {r.get('result')} {r.get('reason') or ''} | "
                    f"{r.get('time_s', '')} s | {r.get('min_gap_m', '')} m | {r.get('climbed_m', '')} m | {r.get('supervisor', '')} |\n")
    os._exit(0)


if __name__ == '__main__':
    main()
