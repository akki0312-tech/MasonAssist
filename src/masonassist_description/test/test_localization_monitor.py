import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from localization_monitor_core import (  # noqa: E402
    LOST_HOLD_S, RECOVER_HOLD_S, LocalizationHealth, match_score,
)
from site_model import MapSite  # noqa: E402


@pytest.fixture(scope='module')
def box_room():
    # 6 x 6 m room of free floor with 0.1 m walls, at 0.05 m resolution
    img = np.full((120, 120), 254, dtype=np.uint8)
    img[:2, :] = img[-2:, :] = img[:, :2] = img[:, -2:] = 0
    return MapSite(img, 0.05, -3.0, -3.0)


def _scan_in_room(x, y, yaw, n=360):
    """Ideal ranges from the LiDAR (0.30 m ahead of the robot) to the room walls."""
    lx, ly = x + 0.30 * math.cos(yaw), y + 0.30 * math.sin(yaw)
    ranges = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n + yaw
        c, s = math.cos(a), math.sin(a)
        ts = [t for t in ((2.9 - lx) / c if c > 1e-9 else None, (-2.9 - lx) / c if c < -1e-9 else None,
                          (2.9 - ly) / s if s > 1e-9 else None, (-2.9 - ly) / s if s < -1e-9 else None) if t]
        ranges.append(min(ts))
    return ranges, -math.pi, 2 * math.pi / n


def test_score_high_at_the_true_pose_low_at_a_wrong_one(box_room):
    ranges, amin, inc = _scan_in_room(0.5, -0.5, 0.3)
    assert match_score(ranges, amin, inc, (0.5, -0.5, 0.3), box_room, bounds=(-3, 3)) > 0.95
    assert match_score(ranges, amin, inc, (-1.2, 0.8, 1.9), box_room, bounds=(-3, 3)) < 0.4


def test_too_few_returns_gives_no_verdict(box_room):
    assert match_score([math.inf] * 360, -math.pi, 2 * math.pi / 360, (0, 0, 0), box_room) is None


def test_lost_needs_a_sustained_drop_and_recovery_needs_sustained_good():
    h = LocalizationHealth()
    assert h.update(0.99, 0.08, 0.0) == 'ok'
    assert h.update(0.80, 0.08, 1.0) == 'degraded'
    assert h.update(0.30, 0.08, 2.0) == 'degraded'                 # bad, but not for long
    assert h.update(0.95, 0.08, 2.5) == 'ok'                       # a blip is forgiven
    h.update(0.20, 0.08, 3.0)
    assert h.update(0.20, 0.08, 3.0 + LOST_HOLD_S) == 'lost'
    assert h.update(0.95, 0.08, 6.0) == 'lost'                     # one good reading is not enough
    assert h.update(0.95, 0.08, 6.0 + RECOVER_HOLD_S) == 'ok'


def test_large_amcl_uncertainty_also_counts_as_lost():
    h = LocalizationHealth()
    h.update(0.99, 5.0, 0.0)
    assert h.update(0.99, 5.0, LOST_HOLD_S) == 'lost'
    h.update(0.99, 0.5, 3.0)                                        # score fine, std not yet
    assert h.update(0.99, 0.5, 3.0 + RECOVER_HOLD_S) == 'lost'
    h.update(0.99, 0.1, 6.0)
    assert h.update(0.99, 0.1, 6.0 + RECOVER_HOLD_S) == 'ok'



def _scan_in_map(site, x, y, yaw, n=360, max_range=8.0):
    """Ray-cast ranges from the LiDAR (0.30 m ahead) against the map's obstacles."""
    lx, ly = x + 0.30 * math.cos(yaw), y + 0.30 * math.sin(yaw)
    ranges = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n + yaw
        r = 0.05
        while r < max_range and site.clearance(lx + r * math.cos(a), ly + r * math.sin(a)) > 0.0:
            r += 0.02
        ranges.append(r if r < max_range else math.inf)
    return ranges, -math.pi, 2 * math.pi / n


def test_global_search_finds_the_pose_in_an_asymmetric_room():
    from localization_monitor_core import confident, global_pose_search
    img = np.full((120, 120), 254, dtype=np.uint8)            # 6 x 6 m
    img[:2, :] = img[-2:, :] = img[:, :2] = img[:, -2:] = 0
    img[20:24, 20:70] = 0                                     # an L-shaped wall makes it unique
    img[20:60, 66:70] = 0
    site = MapSite(img, 0.05, -3.0, -3.0)
    ranges, amin, inc = _scan_in_map(site, 0.8, -1.2, 2.0)
    best, rival = global_pose_search(ranges, amin, inc, site, (-3.0, 3.0), free_clearance=0.3)
    assert confident(best, rival)
    assert math.hypot(best[1] - 0.8, best[2] + 1.2) < 0.15
    assert abs(math.atan2(math.sin(best[3] - 2.0), math.cos(best[3] - 2.0))) < math.radians(6)


def test_global_search_reports_ambiguity_in_a_symmetric_room(box_room):
    from localization_monitor_core import confident, global_pose_search
    ranges, amin, inc = _scan_in_room(0.0, 0.0, 0.0)          # dead centre of a square room
    best, rival = global_pose_search(ranges, amin, inc, box_room, (-3.0, 3.0), free_clearance=0.3)
    assert best is not None and not confident(best, rival)    # looks the same rotated 90 deg
