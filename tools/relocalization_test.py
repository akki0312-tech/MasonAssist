#!/usr/bin/env python3
"""Lost-robot tests for the localisation monitor (simulation).

  kidnap   during a bricks_to_building job, teleport the robot elsewhere (its
           odometry does not see it, like a robot that was lifted and moved).
           Measures: time to detect 'lost', how far the robot drove while lost
           (ground truth), time to re-localise, pose error after, and whether
           the job still completes.
  start    start the robot away from the dock (start_demo --start) without
           telling localisation; measures time to localise and the error,
           then drives to the dock.

  python3 tools/relocalization_test.py                 # 3 kidnaps + 5 starts
  python3 tools/relocalization_test.py --kidnaps 1 --starts 0

Results: docs/localization/relocalization.csv (summary in the README)
"""
import argparse
import csv
import json
import math
import os
import re
import subprocess
import threading
import time
import urllib.error
import urllib.request

import rclpy
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String

WS = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
API = 'http://localhost:8080'
KIDNAPS = [(-5.5, -1.0, 1.5), (4.5, -1.5, 3.0), (-3.7, 4.5, -1.0)]          # teleport targets
STARTS = [(-5.5, -1.0, 0.8), (4.5, -1.5, 2.5), (-3.7, 4.5, -1.2), (2.0, 0.4, 3.1), (-6.5, 0.5, -0.5)]
OUT = os.path.join(WS, 'docs', 'localization')
SIM_LOG = '/tmp/masonassist_demo/sim.log'                                   # start_demo.sh's launch log


def call(path, body=None):
    req = urllib.request.Request(API + path, json.dumps(body).encode() if body is not None else None,
                                 {'Content-Type': 'application/json'})
    try:
        return json.loads(urllib.request.urlopen(req, timeout=5).read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read())


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Probe:
    def __init__(self, node):
        self.est = self.truth = None
        self.loc = {}
        node.create_subscription(Odometry, '/robot_pose', lambda m: setattr(
            self, 'est', (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 10)
        node.create_subscription(Odometry, '/ground_truth/odom', lambda m: setattr(
            self, 'truth', (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 10)
        node.create_subscription(String, '/localization_status', lambda m: setattr(self, 'loc', json.loads(m.data)), 10)
        self.set_pose = node.create_client(SetEntityPose, '/world/masonassist_world/set_pose')

    def err(self):
        return math.hypot(self.est[0] - self.truth[0], self.est[1] - self.truth[1]) if self.est and self.truth else None

    def teleport(self, x, y, yaw):
        req = SetEntityPose.Request()
        req.entity.name = 'masonassist'
        req.entity.type = Entity.MODEL
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, 0.05
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.set_pose.wait_for_service(timeout_sec=10)
        f = self.set_pose.call_async(req)
        while not f.done():
            time.sleep(0.05)


def restart(start=None):
    args = [os.path.join(WS, 'start_demo.sh'), '--restart', '--headless', '--fresh-queue']
    if start:
        args.append('--start=' + ','.join(f'{v:g}' for v in start))
    r = subprocess.run(args, capture_output=True, text=True, timeout=300)
    return r.returncode == 0


def watch(p, until, timeout):
    """Sample until until() or timeout. Returns samples (t, state, err, truth)."""
    out, t0 = [], time.monotonic()
    while time.monotonic() - t0 < timeout:
        out.append((time.monotonic() - t0, p.loc.get('state'), p.err(), p.truth))
        if until():
            break
        time.sleep(0.2)
    return out


def extend(samples, more):
    """Append a later watch() segment on the same time axis."""
    t0 = samples[-1][0] if samples else 0.0
    return samples + [(t + t0, st, e, tr) for t, st, e, tr in more]


def first(samples, pred):
    return next((s for s in samples if pred(s)), None)


def kidnap_test(p, i, target):
    row = {'test': 'kidnap', 'case': i, 'where': f'{target[0]:g},{target[1]:g}'}
    p.loc = {}                                             # not the previous stack's status
    if not restart():
        return {**row, 'result': 'start_failed'}
    time.sleep(4)
    call('/api/queue', {'action': 'add', 'mission': 'bricks_to_building'})
    time.sleep(30)                                         # mid-mission
    before = p.truth
    p.teleport(*target)
    s = watch(p, lambda: p.loc.get('state') in ('lost', 'relocalizing'), 20)
    lost = first(s, lambda x: x[1] in ('lost', 'relocalizing'))
    if lost is not None:
        s = extend(s, watch(p, lambda: p.loc.get('state') in ('ok', 'degraded'), 120))
    back = first(s, lambda x: lost and x[0] > lost[0] and x[1] in ('ok', 'degraded'))
    lost_path = [x[3] for x in s if lost and x[0] >= lost[0] and (back is None or x[0] <= back[0]) and x[3]]
    moved = max((math.hypot(a[0] - lost_path[0][0], a[1] - lost_path[0][1]) for a in lost_path), default=None)
    row.update(detect_s=round(lost[0], 1) if lost else None, relocalize_s=round(back[0] - lost[0], 1) if back and lost else None,
               err_after_m=round(back[2], 3) if back and back[2] is not None else None,
               moved_while_lost_m=None if moved is None else round(moved, 3),
               kidnap_jump_m=round(math.hypot(target[0] - before[0], target[1] - before[1]), 2) if before else None)
    # does the job still finish?
    t0 = time.monotonic()
    while time.monotonic() - t0 < 400:
        h = call('/api/state')['queue']['history']
        if h:
            row.update(result=h[0]['status'], reason=h[0]['reason'])
            break
        time.sleep(1)
    else:
        row.update(result='timeout')
    row['final_err_m'] = round(p.err(), 3) if p.err() is not None else None
    return row


def start_test(p, i, start):
    row = {'test': 'start_away', 'case': i, 'where': f'{start[0]:g},{start[1]:g}'}
    p.loc = {}                                             # not the previous stack's status
    if not restart(start):
        return {**row, 'result': 'start_failed'}
    # The monitor usually notices and fixes the start pose while start_demo is
    # still running, before we could watch it happen - so judge by outcome (a
    # relocalisation was done and the pose is good now) and take its duration
    # from the monitor's own log.
    def localised():
        return p.loc.get('relocalizations', 0) >= 1 and p.loc.get('state') in ('ok', 'degraded')
    watch(p, lambda: localised() or p.loc.get('gave_up'), 120)
    took = re.search(r'relocalised in ([0-9.]+) s', open(SIM_LOG).read())
    row.update(relocalize_s=float(took.group(1)) if took else None,
               err_after_m=round(p.err(), 3) if p.err() is not None else None)
    if not localised():
        return {**row, 'result': 'not_localised'}
    r = call('/api/goal', {'x': 0.0, 'y': 0.0})
    if 'error' in r:
        return {**row, 'result': 'goal_rejected', 'reason': r['error']}
    t0 = time.monotonic()
    while time.monotonic() - t0 < 240:
        m = call('/api/state')['mission'] or {}
        if m.get('phase') in ('complete', 'failed', 'aborted'):
            break
        time.sleep(1)
    row.update(result=m.get('phase', 'timeout'), reason=m.get('abort_reason'),
               final_err_m=round(p.err(), 3) if p.err() is not None else None,
               dock_dist_m=round(math.hypot(*p.truth[:2]), 3) if p.truth else None)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--kidnaps', type=int, default=len(KIDNAPS))
    ap.add_argument('--starts', type=int, default=len(STARTS))
    ap.add_argument('--out', default=OUT)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('relocalization_test')
    p = Probe(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    rows = []
    for i, target in enumerate(KIDNAPS[:args.kidnaps], 1):
        rows.append(kidnap_test(p, i, target))
        print(rows[-1], flush=True)
    for i, start in enumerate(STARTS[:args.starts], 1):
        rows.append(start_test(p, i, start))
        print(rows[-1], flush=True)
    cols = ['test', 'case', 'where', 'result', 'reason', 'kidnap_jump_m', 'detect_s', 'relocalize_s', 'err_after_m',
            'moved_while_lost_m', 'final_err_m', 'dock_dist_m']
    with open(os.path.join(args.out, 'relocalization.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    os._exit(0)


if __name__ == '__main__':
    main()
