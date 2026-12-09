#!/usr/bin/env python3
"""MasonAssist safety supervisor node.

/cmd_vel_nav (from navigation) -> [checks] -> /cmd_vel (to the robot), at a
fixed 20 Hz regardless of whether navigation is still publishing. Rules live
in safety_supervisor_core.py. Status on /supervisor_status (JSON).

This is a software layer: on a physical robot the emergency stop must also
cut motor power in hardware.
"""

import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.clock import Clock, ClockType
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from safety_supervisor_core import SafetySupervisorCore  # noqa: E402
from site_config import load_no_go_zones, zones_blocking  # noqa: E402

RATE_HZ = 20.0


class SafetySupervisor(Node):

    def __init__(self):
        super().__init__('safety_supervisor')
        self.declare_parameter('require_operator_link', True)
        self.declare_parameter('use_imu', True)          # tilt guard from /imu
        self.declare_parameter('payload_kg', 0.0)        # tilt limit and no-go zones
        self.declare_parameter('use_drop', True)         # drop-off guard from /drop_scan/points
        payload = float(self.get_parameter('payload_kg').value)
        # no-go zones (config/site.yaml) that apply at this payload
        zones = zones_blocking(load_no_go_zones(), payload)
        self.core = SafetySupervisorCore(self.get_parameter('require_operator_link').value,
                                         self.get_parameter('use_imu').value, payload, zones,
                                         self.get_parameter('use_drop').value)
        if zones:
            self.get_logger().info(f'no-go zones for {payload:g} kg: {", ".join(zones)}')
        self.last_reason = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/supervisor_status', 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._nav_cb, 10)
        self.create_subscription(String, '/mission_cmd', self._mission_cmd_cb, 10)
        self.create_subscription(Point, '/goal_pose', lambda _m: self.core.on_goal(), 10)
        self.create_subscription(Odometry, '/odom', lambda _m: self.core.on_odom(*self._now()), 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(Imu, '/imu', self._imu_cb, 20)
        self.create_subscription(PointCloud2, '/drop_scan/points', self._drop_cb, 10)
        self.create_subscription(Odometry, '/robot_pose', self._pose_cb, 20)
        self.create_subscription(String, '/localization_status',
                                 lambda m: self.core.on_localization(json.loads(m.data).get('state', 'ok')), 10)
        self.create_subscription(String, '/operator_heartbeat',
                                 lambda _m: self.core.on_heartbeat(time.monotonic()), 10)
        # steady clock: keep publishing even if sim time (/clock) stops
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('safety_supervisor started: /cmd_vel_nav -> /cmd_vel')

    def _now(self):
        """(wall, sim) seconds. Sim time comes from /clock (use_sim_time);
        the core judges staleness in sim time with a wall-time backstop."""
        return time.monotonic(), self.get_clock().now().nanoseconds * 1e-9

    def _nav_cb(self, msg):
        self.core.on_nav_cmd(msg.linear.x, msg.angular.z, *self._now())

    def _mission_cmd_cb(self, msg):
        self.core.on_mission_cmd(msg.data.strip().lower())

    def _pose_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.core.on_pose(p.x, p.y, yaw, *self._now())

    def _imu_cb(self, msg):
        q = msg.orientation
        self.core.on_imu(q.x, q.y, q.z, q.w, *self._now())

    def _drop_cb(self, msg):
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z')).tolist()   # row-major, steepest row first
        self.core.on_drop_scan([tuple(p) if all(map(math.isfinite, p)) else None for p in pts], *self._now())

    def _scan_cb(self, msg):
        self.core.on_scan(msg.ranges, msg.angle_min, msg.angle_increment, *self._now())

    def _tick(self):
        lin, ang, reason, clamped = self.core.output(*self._now())
        self.core.low.moved(lin, ang)
        self.core.drop.moved(lin, ang)       # a seen drop releases only after turning or backing away
        out = Twist()
        out.linear.x = lin
        out.angular.z = ang
        self.cmd_pub.publish(out)
        self.status_pub.publish(String(data=json.dumps({
            'reason': reason, 'clamped': clamped,
            'front_clear_m': None if self.core.front_clear == float('inf') else round(self.core.front_clear, 2),
            'tilt_deg': round(self.core.tilt, 1) if self.core.use_imu else None,
            'tilt_limit_deg': round(self.core.tilt_limit, 1) if self.core.use_imu else None,
            'zone': self.core.zone_hit,
            'drop_deg': round(self.core.drop.descent, 1) if self.core.use_drop else None,
            'low_obstacle_m': round(self.core.low.nearest, 2) if self.core.use_drop and self.core.low.nearest is not None else None,
        })))
        if reason != self.last_reason:
            if reason == 'ok':
                self.get_logger().info('supervisor: ok')
            else:
                self.get_logger().warn(f'supervisor: {reason}')
            self.last_reason = reason


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
