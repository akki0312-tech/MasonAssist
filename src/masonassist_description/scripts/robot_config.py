#!/usr/bin/env python3
"""Robot parameters, loaded once from config/robot.yaml (ROS-free).

Override with the environment variable MASONASSIST_ROBOT_CONFIG=/path.yaml.
Keys missing from the file fall back to DEFAULTS (the simulated robot), so
a partial file only needs what differs.
"""

import copy
import os

import yaml

DEFAULTS = {
    'body': {'front_m': 0.3625, 'rear_m': 0.3625, 'half_width_m': 0.43},
    'lidar': {'x_offset_m': 0.30, 'min_range_m': 0.1, 'self_range_m': 0.25,
              'self_occlusion_bands_deg': [[-105.8, -96.8], [96.8, 105.8]]},
    'navigation': {'robot_radius_m': 0.4475, 'safety_margin_m': 0.15,
                   'forward_speed_max': 0.2, 'max_angular_speed': 0.3},
    'safety': {'max_linear': 0.25, 'max_angular': 0.5, 'guard_margin_m': 0.15, 'no_go_lookahead_m': 0.25,
               'tilt_limits': [[25.0, 35.0], [50.0, 22.0]], 'tilt_slow_band_deg': 5.0,
               'tilt_slow_speed': 0.1, 'tilt_release_deg': 2.0},
    'battery': {'capacity_wh': 960.0, 'idle_w': 40.0, 'wh_per_m': 0.07, 'wh_per_m_per_kg': 0.0007,
                'charge_w': 480.0, 'est_speed_mps': 0.15, 'reserve_pct': 20.0, 'critical_pct': 10.0,
                'resume_pct': 80.0, 'dock_radius_m': 0.35},
    'drop_sensor': {'height_m': 0.43, 'rows': 8, 'rows_deg': [-50.0, -15.0], 'cols': 5,
                    'cols_deg': [-20.05, 20.05], 'range_max_m': 2.0, 'ground_tol_m': 0.05,
                    'min_drop_m': 0.05, 'range_err_m': 0.01, 'big_drop_m': 0.12, 'block_scans': 2, 'clear_scans': 3,
                    'x_offset_m': 0.39, 'step_m': 0.06, 'climb_max_deg': 45.0, 'look_m': 0.8,
                    'lidar_match_m': 0.2},
}


def _default_path():
    here = os.path.dirname(os.path.realpath(__file__))
    for candidate in (os.path.join(here, '..', 'config', 'robot.yaml'),            # source tree
                      os.path.join(here, '..', '..', 'share', 'masonassist_description',
                                   'config', 'robot.yaml')):                       # installed
        if os.path.exists(candidate):
            return os.path.normpath(candidate)
    return None


def _merge(base, extra):
    for k, v in (extra or {}).items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


def load_robot_config(path=None):
    path = path or os.environ.get('MASONASSIST_ROBOT_CONFIG') or _default_path()
    cfg = copy.deepcopy(DEFAULTS)
    if path:
        with open(path) as f:
            _merge(cfg, yaml.safe_load(f))
    return cfg


ROBOT = load_robot_config()
