#!/usr/bin/env python3
"""MasonAssist simulated battery -> /battery_state (sensor_msgs/BatteryState).

Simulation only: on a real robot the BMS driver publishes /battery_state and
this node is not started. Drains with battery_core's energy model from the
true motion (/ground_truth/odom), and charges while the robot stands within
dock_radius_m of the dock station (the charging contacts).

Parameters: initial_pct, payload_kg, charge_speedup (demo only: charging
this many times faster than charge_w, so a charge takes a minute instead of
an hour - shown on the dashboard).
"""

import math
import os
import sys

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from battery_core import CFG, Battery  # noqa: E402
from site_config import site_config_path  # noqa: E402

VOLTAGE_EMPTY, VOLTAGE_FULL = 24.0, 27.6     # nominal 24 V pack, display only
STILL_MPS = 0.02                             # slower than this counts as standing on the contacts
RATE_HZ = 1.0


class BatterySim(Node):

    def __init__(self):
        super().__init__('battery_sim')
        self.battery = Battery(self.declare_parameter('initial_pct', 100.0).value / 100.0)
        self.payload_kg = float(self.declare_parameter('payload_kg', 0.0).value)
        self.speedup = float(self.declare_parameter('charge_speedup', 1.0).value)
        with open(site_config_path()) as f:
            self.dock = tuple(yaml.safe_load(f)['stations']['dock'][:2])
        self.last_xy = None
        self.dist = 0.0              # driven since the last tick
        self.speed = 0.0
        self.pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._truth_cb, 20)
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(f'battery_sim: {CFG["capacity_wh"]:.0f} Wh, start {100 * self.battery.soc:.0f} %, '
                               f'charge speed-up x{self.speedup:g}')

    def _truth_cb(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is not None:
            self.dist += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def _charging(self):
        return (self.last_xy is not None and self.speed < STILL_MPS and
                math.hypot(self.last_xy[0] - self.dock[0], self.last_xy[1] - self.dock[1]) <= CFG['dock_radius_m'])

    def _tick(self):
        charging = self._charging()
        soc = self.battery.update(1.0 / RATE_HZ, self.dist, self.payload_kg, charging, self.speedup)
        self.dist = 0.0
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = soc
        msg.voltage = VOLTAGE_EMPTY + (VOLTAGE_FULL - VOLTAGE_EMPTY) * soc
        msg.design_capacity = CFG['capacity_wh'] / 24.0     # Ah
        msg.present = True
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_FULL if charging and soc >= 1.0 else
                                   BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging else
                                   BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BatterySim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
