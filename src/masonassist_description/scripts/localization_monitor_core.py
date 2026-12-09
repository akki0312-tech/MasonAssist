#!/usr/bin/env python3
"""ROS-free localisation health for MasonAssist.

match_score(): of the LiDAR returns projected from the robot's believed pose,
the fraction that land on something the site map knows about. With a good
pose, walls land on mapped walls and the score is high (people and debris
lower it a little); with a wrong pose, walls land on mapped floor and the
score collapses - which AMCL's own covariance does not always show.
"""

import math

import numpy as np

from robot_config import ROBOT

MATCH_TOL_M = 0.15            # a return 'matches' if a mapped obstacle is this close
MIN_RETURNS = 30              # fewer valid returns: no verdict (score None)
LIDAR_X_OFFSET = ROBOT['lidar']['x_offset_m']
SELF_RANGE_M = ROBOT['lidar']['self_range_m']
SELF_BANDS_DEG = tuple(tuple(b) for b in ROBOT['lidar']['self_occlusion_bands_deg'])


def match_score(ranges, angle_min, angle_increment, pose, site, max_range=8.0, tol=MATCH_TOL_M, bounds=None):
    """Fraction of valid returns within `tol` of a mapped obstacle, or None.
    bounds (lo, hi): returns projected outside this square count as misses -
    the site's planning clearance treats off-map as obstacle, but for scoring
    a return beyond the site's walls is evidence of a wrong pose."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * angle_increment
    deg = np.degrees(np.arctan2(np.sin(a), np.cos(a)))
    ok = np.isfinite(r) & (r >= SELF_RANGE_M) & (r <= max_range)
    for lo, hi in SELF_BANDS_DEG:
        ok &= ~((deg >= lo) & (deg <= hi))
    if ok.sum() < MIN_RETURNS:
        return None
    x, y, yaw = pose
    lx, ly = x + LIDAR_X_OFFSET * math.cos(yaw), y + LIDAR_X_OFFSET * math.sin(yaw)
    wx = lx + r[ok] * np.cos(a[ok] + yaw)
    wy = ly + r[ok] * np.sin(a[ok] + yaw)
    matched = site.clearance(wx, wy) <= tol
    if bounds is not None:
        lo, hi = bounds
        matched &= (wx >= lo) & (wx <= hi) & (wy >= lo) & (wy <= hi)
    return float(np.mean(matched))


# Thresholds from measurement (README, "Lost robot"): in normal
# missions with workers walking past the score never fell below 0.78 (median
# 0.99); with the robot kidnapped and AMCL confidently wrong (its own position
# std still 0.08 m) it was 0.12-0.20.
LOST_SCORE = 0.6              # below this for LOST_HOLD_S: lost
DEGRADED_SCORE = 0.85         # below this: degraded (shown, no action)
RECOVER_SCORE = 0.85          # at or above this for RECOVER_HOLD_S (and std ok): recovered
MAX_STD_XY = 1.0              # AMCL position std above this: lost
RECOVER_STD_XY = 0.3
LOST_HOLD_S = 2.0
RECOVER_HOLD_S = 2.0


class LocalizationHealth:
    """ok / degraded / lost, with hold times both ways so one bad scan
    (a worker filling the view) or one good one does not flip the state."""

    def __init__(self):
        self.state = 'ok'
        self.score = None
        self.std_xy = None
        self._bad_since = None
        self._good_since = None

    def update(self, score, std_xy, now):
        if score is not None:
            self.score = score
        if std_xy is not None:
            self.std_xy = std_xy
        if self.score is None:
            return self.state
        bad = self.score < LOST_SCORE or (self.std_xy is not None and self.std_xy > MAX_STD_XY)
        good = self.score >= RECOVER_SCORE and (self.std_xy is None or self.std_xy <= RECOVER_STD_XY)
        if self.state == 'lost':
            if not good:
                self._good_since = None
            elif self._good_since is None:
                self._good_since = now
            if good and now - self._good_since >= RECOVER_HOLD_S:
                self.state, self._bad_since = 'ok', None
            return self.state
        if not bad:
            self._bad_since = None
        elif self._bad_since is None:
            self._bad_since = now
        if bad and now - self._bad_since >= LOST_HOLD_S:
            self.state, self._good_since = 'lost', None
        else:
            self.state = 'degraded' if self.score < DEGRADED_SCORE else 'ok'
        return self.state


# ---------------------------------------------------------------------------
# Global pose search: where on the map does this scan fit best?
# Deterministic replacement for scattering AMCL's particles over the whole
# site, which kept settling on look-alike spots in the west yard.
# ---------------------------------------------------------------------------

SEARCH_STEP_M = 0.25           # coarse grid
SEARCH_STEP_DEG = 10.0
SEARCH_BEAMS = 120             # scan subsampled for the search
REFINE_STEP_M = 0.05
REFINE_STEP_DEG = 2.0
CONFIDENT_SCORE = 0.85         # best pose must fit this well ...
DISTINCT_M = 1.0               # ... and beat any pose this far away
DISTINCT_DEG = 30.0            # ... or facing this differently (same spot, rotated)
DISTINCT_MARGIN = 0.05         # ... by at least this much


def _scan_points(ranges, angle_min, angle_increment, max_range=8.0, beams=SEARCH_BEAMS):
    """Robot-frame (x, y) of usable returns, subsampled."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * angle_increment
    deg = np.degrees(np.arctan2(np.sin(a), np.cos(a)))
    ok = np.isfinite(r) & (r >= SELF_RANGE_M) & (r <= max_range)
    for lo, hi in SELF_BANDS_DEG:
        ok &= ~((deg >= lo) & (deg <= hi))
    idx = np.nonzero(ok)[0]
    if idx.size > beams:
        idx = idx[np.linspace(0, idx.size - 1, beams).astype(int)]
    return LIDAR_X_OFFSET + r[idx] * np.cos(a[idx]), r[idx] * np.sin(a[idx])


def _score_poses(px, py, xs, ys, yaws, site, bounds, tol):
    """Scores of every (x, y) for every yaw: shape (len(yaws), len(xs))."""
    out = np.empty((len(yaws), len(xs)))
    lo, hi = bounds
    for k, yaw in enumerate(yaws):
        c, s = math.cos(yaw), math.sin(yaw)
        wx = xs[:, None] + c * px[None, :] - s * py[None, :]
        wy = ys[:, None] + s * px[None, :] + c * py[None, :]
        hit = (site.clearance(wx, wy) <= tol) & (wx >= lo) & (wx <= hi) & (wy >= lo) & (wy <= hi)
        out[k] = hit.mean(axis=1)
    return out


def global_pose_search(ranges, angle_min, angle_increment, site, bounds, free_clearance=0.45, tol=MATCH_TOL_M):
    """Best (score, x, y, yaw) for the scan anywhere on the site, plus the best
    score of any clearly different pose - more than DISTINCT_M away or
    DISTINCT_DEG turned (how ambiguous the fit is).
    Returns (best, rival_score) or (None, None) without enough returns."""
    px, py = _scan_points(ranges, angle_min, angle_increment)
    if px.size < MIN_RETURNS // 2:
        return None, None
    lo, hi = bounds
    g = np.arange(lo + SEARCH_STEP_M / 2, hi, SEARCH_STEP_M)
    gx, gy = np.meshgrid(g, g)
    free = site.clearance(gx, gy) >= free_clearance          # where the robot could stand
    xs, ys = gx[free], gy[free]
    yaws = np.radians(np.arange(-180.0, 180.0, SEARCH_STEP_DEG))
    coarse = _score_poses(px, py, xs, ys, yaws, site, bounds, tol)
    # refine the best few coarse cells
    flat = np.argsort(coarse, axis=None)[::-1][:8]
    cands = []
    for f in flat:
        k, i = np.unravel_index(f, coarse.shape)
        fx = xs[i] + np.arange(-SEARCH_STEP_M, SEARCH_STEP_M + 1e-9, REFINE_STEP_M)
        rx, ry = np.meshgrid(fx, ys[i] + np.arange(-SEARCH_STEP_M, SEARCH_STEP_M + 1e-9, REFINE_STEP_M))
        ryaw = yaws[k] + np.radians(np.arange(-SEARCH_STEP_DEG, SEARCH_STEP_DEG + 1e-9, REFINE_STEP_DEG))
        fine = _score_poses(px, py, rx.ravel(), ry.ravel(), ryaw, site, bounds, tol)
        kk, ii = np.unravel_index(np.argmax(fine), fine.shape)
        cands.append((float(fine[kk, ii]), float(rx.ravel()[ii]), float(ry.ravel()[ii]),
                      float(math.atan2(math.sin(ryaw[kk]), math.cos(ryaw[kk])))))
    best = max(cands)
    far_xy = np.hypot(xs - best[1], ys - best[2]) > DISTINCT_M                 # per position
    turned = np.abs(np.angle(np.exp(1j * (yaws - best[3])))) > np.radians(DISTINCT_DEG)  # per yaw
    different = far_xy[None, :] | turned[:, None]
    rival = float(coarse[different].max()) if different.any() else 0.0
    # refined candidates too: on the coarse grid every pose, the true one
    # included, scores low until refined, so compare like with like
    for c in cands:
        if math.hypot(c[1] - best[1], c[2] - best[2]) > DISTINCT_M or \
                abs(math.atan2(math.sin(c[3] - best[3]), math.cos(c[3] - best[3]))) > math.radians(DISTINCT_DEG):
            rival = max(rival, c[0])
    return best, rival


def confident(best, rival):
    return best is not None and best[0] >= CONFIDENT_SCORE and best[0] - rival >= DISTINCT_MARGIN
