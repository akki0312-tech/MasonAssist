import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from drop_guard import (  # noqa: E402
    BODY_FRONT_M, COLS_RAD, HEIGHT_M, LOOK_M, RANGE_MAX_M, ROWS_RAD, X_OFFSET_M, DropGuard,
    LowObstacleGuard, descent_deg, ground_profile, low_obstacles, unseen_by_lidar,
)
from safety_supervisor_core import tilt_limit  # noqa: E402

LIMIT_50KG, LIMIT_EMPTY = tilt_limit(50.0), tilt_limit(0.0)


def _scan(ground, pitch_deg=0.0, obstacle=None):
    """Ray-cast the drop sensor over ground(x) (world z of the ground at
    distance x ahead; the sensor is at the origin), the robot pitched
    nose-down by pitch_deg. obstacle: (x0, x1, top_z) box. Returns sensor-
    frame points as the real sensor reports them, and the orientation."""
    th = math.radians(pitch_deg)
    pts = []
    for el in ROWS_RAD:
        for az in COLS_RAD:
            d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
            wx, wz = d[0] * math.cos(th) + d[2] * math.sin(th), -d[0] * math.sin(th) + d[2] * math.cos(th)
            hit = None
            for i in range(1, int(RANGE_MAX_M / 0.002)):
                t = i * 0.002
                x, z = wx * t, wz * t
                top = obstacle[2] if obstacle and obstacle[0] <= x <= obstacle[1] else ground(x)
                if z <= top:
                    hit = tuple(t * v for v in d)
                    break
            pts.append(hit)
    return pts, (0.0, math.sin(th / 2), 0.0, math.cos(th / 2))


def _flat(x):
    return -HEIGHT_M


def _crest(c, deg):
    return lambda x: -HEIGHT_M if x < c else -HEIGHT_M - (x - c) * math.tan(math.radians(deg))


def _descent(ground, **kw):
    pts, q = _scan(ground, **kw)
    return max(descent_deg(col) for col in ground_profile(pts, q))


def test_flat_ground_is_no_descent():
    assert _descent(_flat) == 0.0


def test_20deg_descent_is_allowed_with_50kg():
    for c in (0.0, 0.2, 0.4, 0.8):
        assert _descent(_crest(c, 20.0)) < LIMIT_50KG


def test_30deg_descent_blocks_50kg_before_the_crest_but_not_the_empty_robot():
    for c in (0.0, 0.3, 0.6):                                # caught with the crest 0.6 m ahead
        assert _descent(_crest(c, 30.0)) > LIMIT_50KG
    for c in (0.0, 0.2, 0.3, 0.6):
        assert _descent(_crest(c, 30.0)) < LIMIT_EMPTY


def test_drop_off_edge_blocks_even_the_empty_robot_with_room_to_stop():
    for drop in (0.2, 0.5):                                  # edge 0.4 m ahead of the sensor
        assert _descent(lambda x: -HEIGHT_M if x < 0.4 else -HEIGHT_M - drop) > LIMIT_EMPTY


def test_hole_with_no_ground_blocks():
    assert _descent(lambda x: -HEIGHT_M if x < 0.3 else -10.0) > LIMIT_EMPTY


def test_robot_already_on_a_uniform_20deg_slope_sees_no_extra_descent():
    th = math.radians(20.0)

    def slope(x):                          # the ground plane through the point under the sensor
        return -HEIGHT_M * math.cos(th) - (x + HEIGHT_M * math.sin(th)) * math.tan(th)
    assert abs(_descent(slope, pitch_deg=20.0) - 20.0) < 2.0


def test_obstacle_ahead_is_not_a_drop():
    assert _descent(_flat, obstacle=(0.4, 0.7, -HEIGHT_M + 0.3)) == 0.0


def test_one_steep_scan_does_not_block_and_release_needs_clear_scans():
    steep, q = _scan(_crest(0.5, 30.0))
    flat, _ = _scan(_flat)
    g = DropGuard(LIMIT_50KG)
    assert not g.update(steep, q) and not g.update(flat, q)
    assert not g.update(steep, q) and g.update(steep, q)
    assert g.update(flat, q) and g.update(flat, q) and g.update(flat, q)   # clear, but not backed off
    g.moved(0.0, 0.3)                                                    # turned away
    assert g.update(flat, q) is False


def _pivoting_over_crest(slope_deg, pitch_deg):
    """The robot's track front contact on the crest, nose tipped down by
    pitch_deg as it rolls over onto a slope_deg descent. Returns ground(x)
    around the sensor for _scan."""
    th = math.radians(pitch_deg)
    ahead = 0.14                                  # sensor ahead of the tracks' front contact
    sx, sz = ahead * math.cos(th) + HEIGHT_M * math.sin(th), -ahead * math.sin(th) + HEIGHT_M * math.cos(th)
    return lambda x: (0.0 if x + sx < 0 else -(x + sx) * math.tan(math.radians(slope_deg))) - sz


def test_rolling_over_an_allowed_crest_is_not_a_drop():
    for pitch in (0.0, 5.0, 10.0, 15.0, 20.0):
        assert _descent(_pivoting_over_crest(20.0, pitch), pitch_deg=pitch) < LIMIT_50KG
    for pitch in (0.0, 10.0, 20.0, 30.0):
        assert _descent(_pivoting_over_crest(30.0, pitch), pitch_deg=pitch) < LIMIT_EMPTY


def _level_overhang(slope_deg, overhang):
    """The robot level on the plateau, its nose overhanging the crest: the
    sensor is `overhang` m past the crest edge (measured false stop: 50 kg
    held level with its front 0.24 m past a 20 deg crest)."""
    return lambda x: -HEIGHT_M if x + overhang < 0 else -HEIGHT_M - (x + overhang) * math.tan(math.radians(slope_deg))


def test_level_robot_overhanging_an_allowed_crest_is_not_a_drop():
    for overhang in (0.0, 0.1, 0.2, 0.27, 0.35):
        assert _descent(_level_overhang(20.0, overhang)) < LIMIT_50KG


def test_stopped_at_an_edge_stays_blocked():
    # past the point where any beam still lands on the near side
    for c in (0.0, 0.1, 0.2, 0.3):
        assert _descent(lambda x, c=c: -HEIGHT_M if x < c else -10.0) == 90.0


def test_wall_ahead_is_not_a_drop():
    assert _descent(lambda x: -HEIGHT_M if x < 0.2 else 5.0) == 0.0


def test_climbing_a_ramp_is_not_a_drop():
    for deg in (20.0, 30.0):
        th = math.radians(deg)

        def ramp(x, th=th):                    # the ground plane through the point under the sensor, rising
            return -HEIGHT_M * math.cos(th) + (x - HEIGHT_M * math.sin(th)) * math.tan(th)
        assert _descent(ramp, pitch_deg=-deg) == 0.0


# -- low objects (below the 2D LiDAR) -----------------------------------------

def _nearest_low(ground, **kw):
    """m ahead of the body front of the nearest low-object return, or None."""
    obs = low_obstacles(_scan(ground, **kw)[0])
    return min(x for x, _ in obs) - BODY_FRONT_M if obs else None


def _box(d, h):                                # a box h high, its face d m ahead of the sensor
    return (d, d + 0.3, -HEIGHT_M + h)


def test_flat_ground_has_no_low_objects():
    assert _nearest_low(_flat) is None


def test_low_boxes_are_seen_with_room_to_stop():
    for h in (0.15, 0.3):
        for d in (0.3, 0.6, 0.9, 1.2):
            near = _nearest_low(_flat, obstacle=_box(d, h))
            assert near is not None and abs(near - (d + X_OFFSET_M - BODY_FRONT_M)) < 0.05
    for d in (0.3, 0.6):                       # a brick on edge: only near
        assert _nearest_low(_flat, obstacle=_box(d, 0.08)) is not None


def test_what_the_tracks_drive_over_is_not_an_object():
    for d in (0.3, 0.6, 0.9):
        assert _nearest_low(_flat, obstacle=_box(d, 0.04)) is None


def test_ramps_are_ground_not_objects():
    for deg in (20.0, 30.0, 35.0):
        t, th = math.tan(math.radians(deg)), math.radians(deg)
        for c in (0.0, 0.2, 0.5, 1.0):         # level, the ramp's foot c m ahead of the sensor
            assert _nearest_low(lambda x, c=c: -HEIGHT_M + max(0.0, x - c) * t) is None

        def plane(x):                          # nose-down on the ramp
            return -HEIGHT_M * math.cos(th) - (x + HEIGHT_M * math.sin(th)) * t
        for f in (0.0, 0.3, 0.6, 1.0):         # ... with the flat floor f m ahead
            assert _nearest_low(lambda x, f=f: plane(min(x, f)), pitch_deg=deg) is None

        def ramp(x):                           # climbing it
            return -HEIGHT_M * math.cos(th) + (x - HEIGHT_M * math.sin(th)) * t
        assert _nearest_low(ramp, pitch_deg=-deg) is None


def test_what_the_lidar_sees_is_left_to_it():
    obs = [(1.0, 0.0), (1.5, 0.2)]
    assert unseen_by_lidar(obs, [(1.1, 0.05), (3.0, 0.0)]) == [(1.5, 0.2)]
    assert unseen_by_lidar(obs, []) == obs


def test_low_object_guard_blocks_in_the_lane_and_latches_until_backed_off():
    g = LowObstacleGuard()
    ahead = [(BODY_FRONT_M + LOOK_M - 0.1, 0.0)]
    assert not g.update([(BODY_FRONT_M + LOOK_M + 0.3, 0.0)])     # further: not yet
    assert not g.update([(BODY_FRONT_M + 0.3, 0.8)])              # beside the lane
    assert not g.update(ahead) and g.update(ahead)
    assert g.nearest is not None and abs(g.nearest - (LOOK_M - 0.1)) < 1e-9
    assert g.update([]) and g.update([]) and g.update([])         # under the beams now: still blocked
    g.moved(-0.1, 0.0)                                            # backed away
    assert g.update([]) is False


# -- range resolution -----------------------------------------------------------

def _quantised(pts, step=0.01, offset=0.0):
    """The simulated sensor reports ranges in 1 cm steps."""
    out = []
    for p in pts:
        if p is None:
            out.append(None)
            continue
        r = math.sqrt(sum(v * v for v in p))
        out.append(tuple(v * (round(r / step + offset) * step) / r for v in p))
    return out


def test_range_steps_do_not_make_an_allowed_20deg_descent_too_steep():
    # recorded live, levelled: going over the crest of a 20 deg slope with
    # 50 kg; the nearest two beams read 22.3 deg (over the 22 deg limit)
    rec = [(0.4827, -0.2848, False), (0.6056, -0.335, False), (0.7555, -0.3868, False),
           (0.9636, -0.4623, False), (1.2715, -0.5748, False)]
    assert descent_deg(rec) < LIMIT_50KG
    for c in (0.0, 0.2, 0.4, 0.8):
        for off in (-0.3, 0.0, 0.3):
            pts, q = _scan(_crest(c, 20.0))
            assert max(descent_deg(col) for col in ground_profile(_quantised(pts, offset=off), q)) < LIMIT_50KG


def test_range_steps_do_not_hide_edges_or_steep_crests():
    for drop in (0.15, 0.2, 0.5):                               # edge 0.38 m ahead of the sensor
        pts, q = _scan(lambda x, d=drop: -HEIGHT_M if x < 0.38 else -HEIGHT_M - d)
        assert max(descent_deg(col) for col in ground_profile(_quantised(pts), q)) > LIMIT_EMPTY
    for c in (0.3, 0.6, 0.8):
        pts, q = _scan(_crest(c, 30.0))
        assert max(descent_deg(col) for col in ground_profile(_quantised(pts), q)) > LIMIT_50KG
