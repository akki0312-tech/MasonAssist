#!/usr/bin/env python3
"""ROS-free battery model and charging policy for MasonAssist.

Battery: state of charge from an energy model - a constant idle draw
(computer, LiDAR, IMU) plus a drive cost per metre that grows with the
payload. Parameters come from config/robot.yaml 'battery' (modelled, not
measured). On a real robot a BMS driver publishes /battery_state instead
and only ChargePolicy and job_energy_wh are used.

ChargePolicy: the dispatcher starts a job only if the battery is predicted
to end it above the reserve; otherwise the robot charges at the dock first,
up to resume_pct. Below critical_pct mid-job it gives up the job and docks.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from robot_config import ROBOT  # noqa: E402

CFG = ROBOT['battery']


class Battery:

    def __init__(self, soc=1.0, cfg=CFG):
        self.cfg = cfg
        self.capacity_wh = cfg['capacity_wh']
        self.soc = min(max(soc, 0.0), 1.0)

    def update(self, dt, dist_m, payload_kg, charging, charge_speedup=1.0):
        """Advance by dt seconds in which the robot drove dist_m. Returns soc."""
        used = self.cfg['idle_w'] * dt / 3600.0 + drive_wh(dist_m, payload_kg, self.cfg)
        added = self.cfg['charge_w'] * charge_speedup * dt / 3600.0 if charging else 0.0
        self.soc = min(max(self.soc + (added - used) / self.capacity_wh, 0.0), 1.0)
        return self.soc


def drive_wh(dist_m, payload_kg, cfg=CFG):
    return dist_m * (cfg['wh_per_m'] + cfg['wh_per_m_per_kg'] * payload_kg)


def route_length(start, route):
    """Length of start -> route[0] -> ... -> route[-1]."""
    pts = [start] + list(route)
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def job_energy_wh(loaded_m, empty_m, dwell_s, payload_kg, cfg=CFG):
    """Predicted energy for a job: driving (loaded legs carry the payload)
    plus idle draw over the estimated duration."""
    duration_s = (loaded_m + empty_m) / cfg['est_speed_mps'] + dwell_s
    return (drive_wh(loaded_m, payload_kg, cfg) + drive_wh(empty_m, 0.0, cfg)
            + cfg['idle_w'] * duration_s / 3600.0)


class ChargePolicy:

    def __init__(self, cfg=CFG):
        self.capacity_wh = cfg['capacity_wh']
        self.reserve = cfg['reserve_pct'] / 100.0
        self.critical = cfg['critical_pct'] / 100.0
        self.resume = cfg['resume_pct'] / 100.0

    def soc_after(self, soc, need_wh):
        return soc - need_wh / self.capacity_wh

    def can_start(self, soc, need_wh):
        return self.soc_after(soc, need_wh) >= self.reserve

    def must_return(self, soc):
        return soc < self.critical

    def charged(self, soc):
        return soc >= self.resume
