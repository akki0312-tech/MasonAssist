#!/usr/bin/env python3
"""MasonAssist localisation monitor: notices when the robot is lost, and
recovers by global relocalisation.

Every 0.2 s it scores how well the LiDAR scan, projected from the robot's
believed pose (/robot_pose), fits the site map (localization_monitor_core),
together with AMCL's own uncertainty (/amcl_pose). AMCL alone is not enough:
measured, a kidnapped robot left AMCL 3-8 m wrong while reporting 0.08 m
uncertainty. When the health state turns 'lost' it:

  1. pauses the mission (/mission_cmd 'pause')
  2. has vfh_plus_node turn in place ('relocalize') - the safety
     supervisor allows rotation only while lost
  3. searches the whole map for where the current scan fits best
     (global_pose_search, ~0.1 s); if the answer is unambiguous it sets
     AMCL's pose there (/initialpose) and AMCL refines it. Ambiguous (two
     places look alike): search again with the next view as the robot
     turns. AMCL's own global particle scatter is the fallback.
  4. once healthy again for 2 s: 'relocalize_stop' and 'resume'; the
     mission server re-plans the current leg from the new pose
  5. gives up after RELOCALIZE_TIMEOUT_S: stops turning and stays paused
     and 'lost' for the operator

Status on /localization_status (JSON). The same path handles a robot that
was started away from the dock: AMCL starts at the dock, the scan does not
fit, the monitor relocalises.
"""

import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from localization_monitor_core import (  # noqa: E402
    LocalizationHealth, confident, global_pose_search, match_score,
)
from site_model import BOUNDS, SITE  # noqa: E402

RELOCALIZE_TIMEOUT_S = 90.0
SEARCH_RETRY_S = 2.0            # ambiguous fit: search again with the next view
SETTLE_S = 5.0                  # after setting a pose: give AMCL this long before searching again
FALLBACK_AFTER = 10             # ambiguous searches before trying AMCL's own global scatter
RATE_HZ = 5.0


class LocalizationMonitor(Node):

    def __init__(self):
        super().__init__('localization_monitor')
        self.health = LocalizationHealth()
        self.scan = None
        self.pose = None
        self.std_xy = None
        self.std_yaw = None
        self.relocalizing_since = None
        self.gave_up = False
        self.relocalizations = 0
        self.next_search = 0.0
        self.searches = 0
        self.last_fix = None
        self.status_pub = self.create_publisher(String, '/localization_status', 10)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_pub = self.create_publisher(String, '/mission_cmd', 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), 10)
        self.create_subscription(Odometry, '/robot_pose', self._pose_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        self.global_loc = self.create_client(Empty, '/reinitialize_global_localization')
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(f'localization_monitor started (site: {SITE.source})')

    def _pose_cb(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _amcl_cb(self, m):
        c = m.pose.covariance
        self.std_xy = math.sqrt(max(c[0], c[7]))
        self.std_yaw = math.degrees(math.sqrt(max(c[35], 0.0)))

    def _search(self, now):
        s = self.scan
        best, rival = global_pose_search(s.ranges, s.angle_min, s.angle_increment, SITE, BOUNDS)
        self.searches += 1
        if confident(best, rival):
            score, x, y, yaw = best
            self.get_logger().info(f'scan fits the map best at ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg), '
                                   f'score {score:.2f} vs {rival:.2f} anywhere else - setting AMCL there')
            self._set_pose(x, y, yaw)
            self.last_fix = (round(x, 2), round(y, 2), round(math.degrees(yaw)))
            self.next_search = now + SETTLE_S
        else:
            self.next_search = now + SEARCH_RETRY_S
            if self.searches == FALLBACK_AFTER:
                self.get_logger().warn('the scan fits several places equally well - trying AMCL global scatter')
                self._scatter()

    def _set_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.1 ** 2                  # 10 cm
        cov[35] = math.radians(5.0) ** 2            # 5 deg
        msg.pose.covariance = cov
        self.initial_pose_pub.publish(msg)

    def _scatter(self):
        if self.global_loc.service_is_ready():
            self.global_loc.call_async(Empty.Request())
        else:
            self.get_logger().error('/reinitialize_global_localization not available')

    def _cmd(self, cmd):
        self.cmd_pub.publish(String(data=cmd))

    def _tick(self):
        now = time.monotonic()
        score = None
        if self.scan is not None and self.pose is not None:
            s = self.scan
            score = match_score(s.ranges, s.angle_min, s.angle_increment, self.pose, SITE, bounds=BOUNDS)
        state = self.health.update(score, self.std_xy, now)

        if self.relocalizing_since is None and state == 'lost' and not self.gave_up:
            self.relocalizing_since = now
            self.relocalizations += 1
            self.get_logger().warn(f'localisation lost (score {self.health.score:.2f}) - '
                                   'pausing and relocalising globally')
            self._cmd('pause')
            self._cmd('relocalize')
            self.next_search, self.searches = now, 0
        elif self.relocalizing_since is not None:
            if state == 'lost' and now >= self.next_search and self.scan is not None:
                self._search(now)
            if state != 'lost':
                took = now - self.relocalizing_since
                self.get_logger().info(f'relocalised in {took:.1f} s (score {self.health.score:.2f}) - resuming')
                self.relocalizing_since = None
                self._cmd('relocalize_stop')
                self._cmd('resume')
            elif now - self.relocalizing_since > RELOCALIZE_TIMEOUT_S:
                self.get_logger().error(f'could not relocalise in {RELOCALIZE_TIMEOUT_S:.0f} s - '
                                        'stopped, needs the operator')
                self.relocalizing_since = None
                self.gave_up = True
                self._cmd('relocalize_stop')
        if self.gave_up and state != 'lost':
            self.gave_up = False         # localised again (e.g. operator moved it back): stays paused

        shown = 'relocalizing' if self.relocalizing_since is not None else state
        self.status_pub.publish(String(data=json.dumps({
            'state': shown, 'score': None if self.health.score is None else round(self.health.score, 3),
            'std_xy': None if self.std_xy is None else round(self.std_xy, 3),
            'std_yaw_deg': None if self.std_yaw is None else round(self.std_yaw, 1),
            'relocalizing_s': None if self.relocalizing_since is None else round(now - self.relocalizing_since, 1),
            'relocalizations': self.relocalizations, 'searches': self.searches,
            'last_fix': self.last_fix, 'gave_up': self.gave_up})))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
