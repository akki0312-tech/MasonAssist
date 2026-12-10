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
  kerbs are not drops). A small fall between two close points is judged
  after taking off RANGE_ERR_M: the sensor reports ranges in 1 cm steps,
  and over the 0.13 m between the nearest beams that read a 20 deg slope
  as up to 22.3 deg - over the 50 kg limit (22) - and stopped the robot
  part-way down an allowed 20 deg descent in 5 of 12 live runs. Falls of
  BIG_DROP_M or more are judged as measured: on a 20 deg slope they span
  at least 0.33 m, where the error is worth < 2 deg, and taking it off
  them too would miss a 0.15 m edge and see steep crests 0.12 m later. Only measured ground counts as a starting point: an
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
RANGE_ERR_M = CFG['range_err_m']    # worst height / distance error between two points (range resolution)
BIG_DROP_M = CFG['big_drop_m']      # falls this big are far enough apart that RANGE_ERR_M can't matter
BLOCK_SCANS = CFG['block_scans']
CLEAR_SCANS = CFG['clear_scans']
X_OFFSET_M = CFG['x_offset_m']      # sensor ahead of base_link
STEP_M = CFG['step_m']              # lower than this: the tracks drive over it
CLIMB_MAX_DEG = CFG['climb_max_deg']  # rising ground steeper than this is an object's face, not a ramp
LOOK_M = CFG['look_m']              # low objects closer than this ahead of the body front block
LIDAR_MATCH_M = CFG['lidar_match_m']  # a LiDAR return this close: the LiDAR sees it, not a low object
BODY_FRONT_M = ROBOT['body']['front_m']
BODY_HALF_WIDTH_M = ROBOT['body']['half_width_m']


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
            dz = z1 - z2
            if dz > MIN_DROP_M and s2 > s1:
                err = 0.0 if dz >= BIG_DROP_M else RANGE_ERR_M
                worst = max(worst, math.degrees(math.atan2(dz - err, s2 - s1 + err)))
    return worst


def _valid(p):
    return p is not None and all(map(math.isfinite, p)) and math.sqrt(sum(v * v for v in p)) < RANGE_MAX_M - 0.01


def low_obstacles(points):
    """(x, y) in base_link of returns on something the tracks can't drive
    over: more than STEP_M above the plane the robot stands on, and rising
    from the last ground point before it (in its column) more steeply than
    CLIMB_MAX_DEG - a ramp (35 deg at most) is ground, the face of a box is
    not. Robot frame, like the obstacle filter of ground_profile: climbing,
    the ramp is the robot's own ground. Tall things are included too;
    unseen_by_lidar() keeps only what the 2D LiDAR (0.27 m) misses."""
    out = []
    for c in range(len(COLS_RAD)):
        gs, gh = 0.0, 0.0                     # last ground point: the ground under the sensor to start
        for r in range(len(ROWS_RAD)):        # nearest first
            p = points[r * len(COLS_RAD) + c]
            if not _valid(p):
                continue
            s, h = p[0], p[2] + HEIGHT_M
            if h <= STEP_M:
                gs, gh = s, h
            elif math.degrees(math.atan2(h - gh, s - gs)) > CLIMB_MAX_DEG:
                out.append((X_OFFSET_M + p[0], p[1]))
    return out


def ground_points(points):
    """base_link (x, y) of returns on drivable ground (no higher than
    STEP_M above the robot's plane, robot frame)."""
    return [(X_OFFSET_M + p[0], p[1]) for p in points if _valid(p) and p[2] + HEIGHT_M <= STEP_M]


def unseen_by_lidar(obstacles, lidar_xy):
    """obstacles: base_link (x, y); lidar_xy: the LiDAR's returns, base_link
    (x, y) pairs. Keeps the obstacles with no LiDAR return within
    LIDAR_MATCH_M - walls, pallets and people are the LiDAR's and the
    collision guard's; what is left is lower than the LiDAR."""
    m2 = LIDAR_MATCH_M * LIDAR_MATCH_M
    return [(x, y) for x, y in obstacles
            if not any((x - lx) ** 2 + (y - ly) ** 2 < m2 for lx, ly in lidar_xy)]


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
        return self._step(self.descent > self.limit)

    def _step(self, bad):
        if bad:
            self._bad, self._good = self._bad + 1, 0
        else:
            self._bad, self._good = 0, self._good + 1
        if self._bad >= BLOCK_SCANS:
            self.blocked, self._backed_off = True, False
        elif self._good >= CLEAR_SCANS and self._backed_off:
            self.blocked = False
        return self.blocked


class LowObstacleGuard(DropGuard):
    """Blocks forward motion before a low object in the body's lane, closer
    than LOOK_M ahead of the front - same latch as DropGuard: close up, the
    object passes under the steepest beam and the view looks clear."""

    def __init__(self):
        super().__init__(None)
        self.nearest = None          # m ahead of the body front, last scan

    def update(self, obstacles):
        """obstacles: base_link (x, y) of low objects (unseen_by_lidar)."""
        ahead = [x - BODY_FRONT_M for x, y in obstacles if abs(y) <= BODY_HALF_WIDTH_M]
        self.nearest = min(ahead) if ahead else None
        return self._step(self.nearest is not None and self.nearest < LOOK_M)
