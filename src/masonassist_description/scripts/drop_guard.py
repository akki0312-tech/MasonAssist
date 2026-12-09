#!/usr/bin/env python3
"""ROS-free drop-off guard for MasonAssist: is the ground ahead falling away
more steeply than the robot may drive?

The drop sensor (model.sdf 'drop_sensor') is a small downward-looking range
array at the front: rows from 50 to 15 deg below horizontal, a few columns
across the track width. Its points (sensor frame, x forward, z up) are
turned level with the IMU orientation, so the check also works with the
robot already on a slope, and per column give a ground profile ahead:
forward distance s vs height z.

- A return above the plane the robot stands on (+ GROUND_TOL, robot frame)
  is an obstacle, not ground - the LiDAR and the collision guard deal with
  those. (Robot frame, not level: climbing a ramp, the ramp ahead rises
  above level but is the robot's own ground - measured: false stops
  part-way up 20 and 30 deg ramps.)
- A beam with no return means the ground along it is lower than the beam
  went: its end point is an upper bound on the ground height there, so the
  slope from a real ground point to it is a lower bound on the descent. A
  hole or a cliff edge shows up this way.
- descent = steepest fall between a ground point and a later point of the
  same column (only falls of more than MIN_DROP_M count: gravel and small
  kerbs are not drops). Only measured ground counts as a starting point: an
  assumed one (the ground under the sensor, or under the tracks' front) was
  wrong whenever the robot's nose overhung a crest, and gave false stops on
  allowed 20 and 30 deg descents.
- A column where no beam finds ground but some find nothing at all is a
  drop whatever the payload: a cliff, or a fall steeper than the steepest
  beam (50 deg).

Why: with 50 kg the robot tipped over the crest of a 30-35 deg descent
(docs/terrain/supervisor_guard.md). The IMU reads 0 deg on the plateau
until it is already falling, so the slope must be seen before it is reached.
"""

import math

from robot_config import ROBOT

CFG = ROBOT['drop_sensor']
HEIGHT_M = CFG['height_m']          # sensor above the ground under it (robot level)
RANGE_MAX_M = CFG['range_max_m']
GROUND_TOL_M = CFG['ground_tol_m']
MIN_DROP_M = CFG['min_drop_m']
BLOCK_SCANS = CFG['block_scans']
CLEAR_SCANS = CFG['clear_scans']


def _linspace(lo, hi, n):
    return [lo + (hi - lo) * i / (n - 1) for i in range(n)] if n > 1 else [lo]


ROWS_RAD = [math.radians(a) for a in _linspace(*CFG['rows_deg'], CFG['rows'])]     # elevation, negative = down
COLS_RAD = [math.radians(a) for a in _linspace(*CFG['cols_deg'], CFG['cols'])]     # azimuth


def _rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # v' = v + 2w(q x v) + 2 q x (q x v)
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return vx + 2 * (w * cx + ccx), vy + 2 * (w * cy + ccy), vz + 2 * (w * cz + ccz)


def ground_profile(points, q=(0.0, 0.0, 0.0, 1.0)):
    """points: rows*cols (x, y, z) in the sensor frame, row-major (rows from
    steepest), None or non-finite for no return. q: robot orientation.
    Returns per column a list of (s, z, is_bound) sorted by s; z relative to
    the robot's own ground (estimated: only used to tell obstacles from
    ground)."""
    fx, fy, _ = _rotate(q, (1.0, 0.0, 0.0))
    norm = math.hypot(fx, fy) or 1.0
    fx, fy = fx / norm, fy / norm
    gx, gy, gz = _rotate(q, (0.0, 0.0, -HEIGHT_M))
    s0, z0 = gx * fx + gy * fy, gz

    def level(v):
        x, y, z = _rotate(q, v)
        return x * fx + y * fy - s0, z - z0

    cols = []
    for c, az in enumerate(COLS_RAD):
        prof = []
        for r, el in enumerate(ROWS_RAD):
            p = points[r * len(COLS_RAD) + c]
            if p is not None and all(map(math.isfinite, p)) and math.sqrt(sum(v * v for v in p)) < RANGE_MAX_M - 0.01:
                if p[2] <= -HEIGHT_M + GROUND_TOL_M:          # higher: an obstacle, not ground
                    prof.append((*level(p), False))
            else:
                d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
                s, z = level(tuple(RANGE_MAX_M * v for v in d))
                if z < -MIN_DROP_M:                           # a beam tipped up to the sky says nothing
                    prof.append((s, z, True))
        cols.append(sorted(prof))
    return cols


def descent_deg(profile):
    """Steepest fall (deg) from a real ground point to any later point;
    90 if beams found nothing but no ground at all."""
    if not any(not b for _, _, b in profile):
        return 90.0 if profile else 0.0         # only obstacles in view: not a drop
    worst = 0.0
    for i, (s1, z1, b1) in enumerate(profile):
        if b1:
            continue
        for s2, z2, _ in profile[i + 1:]:
            if z1 - z2 > MIN_DROP_M and s2 > s1:
                worst = max(worst, math.degrees(math.atan2(z1 - z2, s2 - s1)))
    return worst


class DropGuard:
    """Blocks after BLOCK_SCANS steep scans. Releases only after CLEAR_SCANS
    clear ones AND once the robot has turned or backed away (moved()): close
    to an edge every beam passes over it and lands on the lower ground, which
    looks flat - a clear view there must not let the robot drive on."""

    def __init__(self, limit_deg):
        self.limit = limit_deg       # same payload rule as the tilt guard
        self.blocked = False
        self.descent = 0.0           # worst column, last scan
        self._bad = self._good = 0
        self._backed_off = False

    def moved(self, linear, angular):
        """The command actually sent to the robot."""
        if self.blocked and (linear < 0.0 or abs(angular) > 0.05):
            self._backed_off = True

    def update(self, points, q=(0.0, 0.0, 0.0, 1.0)):
        self.descent = max(descent_deg(col) for col in ground_profile(points, q))
        if self.descent > self.limit:
            self._bad, self._good = self._bad + 1, 0
        else:
            self._bad, self._good = 0, self._good + 1
        if self._bad >= BLOCK_SCANS:
            self.blocked, self._backed_off = True, False
        elif self._good >= CLEAR_SCANS and self._backed_off:
            self.blocked = False
        return self.blocked
