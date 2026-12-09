#!/usr/bin/env python3
"""Mission dashboard backend: a single process combining an rclpy node and
a tiny dependency-free HTTP server (Python stdlib http.server only - no
Flask/rosbridge, neither of which is installed in this environment).

Subscribes to real topics (/odom, /scan, /mission_status, /cmd_vel) and
exposes their current values over a small JSON API. Publishes user actions
(/goal_pose, /mission_cmd) that vfh_plus_node.py already consumes. This
node never computes navigation itself and never fabricates sensor data -
every field in the API response is either a real subscribed value or
explicitly null/absent if that topic has not published yet.
"""
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

# The dashboard's "known site" overlay comes from the same site model the
# planner and safety zones use (authored layout or SLAM map + keep-outs).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from site_model import SITE, load_no_go_zones  # noqa: E402
from transport_mission import (  # noqa: E402
    DWELL_S, MISSIONS, STATIONS, TransportMission, custom_job_spec, validate_goal,
)
from battery_core import ChargePolicy, job_energy_wh, route_length  # noqa: E402
from site_planner import SitePlanner  # noqa: E402
from job_queue import JobQueue  # noqa: E402
from live_map import LiveMap  # noqa: E402
from drop_guard import ground_points, low_obstacles, unseen_by_lidar  # noqa: E402
from robot_config import ROBOT  # noqa: E402

HTTP_PORT = 8080
BATTERY_STALE_S = 5.0     # /battery_state publishes at 1 Hz; silent = no battery info, no charging policy
DASHBOARD_HTML_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dashboard.html')


def _yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionServerNode(Node):
    def __init__(self):
        super().__init__('mission_server')
        self.lock = threading.Lock()
        self.state = {
            'odom': None,            # {x,y,yaw} or None if never received
            'odom_twist': None,      # {lin_x, ang_z} - odometry's OWN estimated
                                     # velocity (dead-reckoning), distinct from
                                     # the commanded /cmd_vel below
            'scan': None,            # {n,finite,min_finite,angle_min,angle_increment,
                                     #  ranges} - full scan so the dashboard can
                                     # plot real LiDAR points, or None
            'cmd_vel': None,         # {lin_x, ang_z} - COMMANDED velocity (after the
                                     # safety supervisor) or None
            'cmd_vel_nav': None,     # {lin_x, ang_z} - what navigation asked for
            'mission_status': 'unknown',
            'goal': None,            # {x,y} or None - last goal this server sent
            'safety': None,          # {zone,nearest_m,unmapped} from vfh_plus_node, or None
            'supervisor': None,      # {reason,clamped,front_clear_m} from safety_supervisor
            'localization_health': None,   # {state,score,std_xy,...} from localization_monitor
            'truth': None,           # {x,y,yaw} simulator ground truth (display/evaluation only)
            'localization': None,    # {odometry, localization} modes the stack was started with
            'battery': None,         # {pct,status,voltage,charge_speedup} from /battery_state
            'charging_hold': None,   # why the next job waits for a charge, or None
        }

        self.goal_pub = self.create_publisher(Point, '/goal_pose', 10)
        self.cmd_pub = self.create_publisher(String, '/mission_cmd', 10)
        # operator link: safety_supervisor stops the robot if this goes quiet
        self.heartbeat_pub = self.create_publisher(String, '/operator_heartbeat', 10)
        self.create_timer(0.5, lambda: self.startup_cancel is None and
                          self.heartbeat_pub.publish(String(data='mission_server')))
        # After a restart vfh_plus_node may still hold a goal from a trip this
        # process knows nothing about. Cancel it, and only then start the
        # heartbeat - until then the supervisor keeps the robot stopped
        # (operator link lost). Wait for vfh_plus_node and the supervisor to be
        # connected, or a message sent before discovery is lost.
        started = time.monotonic()

        def _startup_cancel():
            if self.cmd_pub.get_subscription_count() >= 2 or time.monotonic() - started > 5.0:
                self.cmd_pub.publish(String(data='cancel'))
                self.startup_cancel.cancel()
                self.startup_cancel = None
        self.startup_cancel = self.create_timer(0.2, _startup_cancel)

        # robot pose in the site/map frame (/robot_pose from map_pose_publisher)
        self.create_subscription(Odometry, self.declare_parameter('pose_topic', '/odom').value,
                                 self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(PointCloud2, '/drop_scan/points', self._drop_cb, 10)
        self.last_drop = None    # the drop sensor's points: low objects for the live map
        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._cmd_vel_nav_cb, 10)
        self.create_subscription(String, '/supervisor_status', self._supervisor_cb, 10)
        self.create_subscription(String, '/localization_status', self._localization_cb, 10)
        self.replan_pending = False
        # simulator only: the true pose, to show how far the estimate is off
        self.create_subscription(Odometry, '/ground_truth/odom', self._truth_cb, 10)
        self.state['localization'] = {
            'odometry': self.declare_parameter('odometry', 'perfect').value,
            'localization': self.declare_parameter('localization', 'none').value}
        self.create_subscription(String, '/mission_status', self._status_cb, 10)
        self.create_subscription(String, '/safety_status', self._safety_cb, 10)
        self.create_subscription(BatteryState, '/battery_state', self._battery_cb, 10)
        self.charge_speedup = float(self.declare_parameter('charge_speedup', 1.0).value)  # display only
        self.battery_t = -math.inf
        self.policy = ChargePolicy()
        self.charge_trip = None  # the TransportMission driving to the dock to charge, if any
        self.job_need_wh = {}    # job id -> predicted energy (planned once)

        self.supervisor_t = -math.inf
        self.mission = None  # TransportMission or None
        # queue + history survive a restart ('' = in memory only)
        queue_file = os.path.expanduser(self.declare_parameter('queue_file', '~/.ros/masonassist/queue.json').value)
        self.queue = JobQueue(path=queue_file or None, clock=self._now)
        if queue_file:
            self.get_logger().info(f'job queue {queue_file}: {self.queue.restore_note}')
        self.job_mission = None  # the TransportMission running queue.current, if any
        # routes avoid the no-go zones (config/site.yaml) that apply to the load
        self.payload_kg = float(self.declare_parameter('payload_kg', 0.0).value)
        self.planner = SitePlanner(payload_kg=self.payload_kg)
        self.create_timer(0.2, self._mission_tick)
        self.live_map = LiveMap()
        self.last_scan_raw = None
        self.create_timer(0.5, self._map_tick)

        self.get_logger().info(f'mission_server started, dashboard at http://0.0.0.0:{HTTP_PORT}/')

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        t = msg.twist.twist
        with self.lock:
            self.state['odom'] = {'x': p.x, 'y': p.y, 'yaw': _yaw_of(msg.pose.pose.orientation)}
            self.state['odom_twist'] = {'lin_x': t.linear.x, 'ang_z': t.angular.z}

    def _drop_cb(self, msg: PointCloud2) -> None:
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z')).tolist()
        with self.lock:
            self.last_drop = [tuple(p) if all(map(math.isfinite, p)) else None for p in pts]

    def _scan_cb(self, msg: LaserScan) -> None:
        finite = [r for r in msg.ranges if math.isfinite(r)]
        with self.lock:
            # raw floats (keeps +inf vs -inf) for the live map
            self.last_scan_raw = (list(msg.ranges), msg.angle_min, msg.angle_increment)
            self.state['scan'] = {
                'n': len(msg.ranges),
                'finite': len(finite),
                'min_finite': min(finite) if finite else None,
                'angle_min': msg.angle_min,
                'angle_increment': msg.angle_increment,
                # Full range array so the dashboard can plot real LiDAR
                # returns in world frame (robot pose + per-beam angle).
                # inf/nan left as-is; the client filters them, same as
                # the finite-count logic above.
                'ranges': [r if math.isfinite(r) else None for r in msg.ranges],
            }

    def _cmd_vel_cb(self, msg: Twist) -> None:
        with self.lock:
            self.state['cmd_vel'] = {'lin_x': msg.linear.x, 'ang_z': msg.angular.z}

    def _cmd_vel_nav_cb(self, msg: Twist) -> None:
        with self.lock:
            self.state['cmd_vel_nav'] = {'lin_x': msg.linear.x, 'ang_z': msg.angular.z}

    def _truth_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        with self.lock:
            self.state['truth'] = {'x': p.x, 'y': p.y, 'yaw': _yaw_of(msg.pose.pose.orientation)}

    def _localization_cb(self, msg: String) -> None:
        try:
            health = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            prev = (self.state['localization_health'] or {}).get('state')
            self.state['localization_health'] = health
            if prev in ('lost', 'relocalizing') and health['state'] not in ('lost', 'relocalizing'):
                # the pose was wrong: routes and learned obstacles built from it are too
                self.replan_pending = True
                self.live_map.clear()

    def _localized(self) -> bool:
        return (self.state['localization_health'] or {}).get('state') not in ('lost', 'relocalizing')

    def _battery_cb(self, msg: BatteryState) -> None:
        status = {BatteryState.POWER_SUPPLY_STATUS_CHARGING: 'charging',
                  BatteryState.POWER_SUPPLY_STATUS_FULL: 'full'}.get(msg.power_supply_status, 'discharging')
        with self.lock:
            self.battery_t = self._now()
            self.state['battery'] = {'pct': round(100.0 * msg.percentage, 1), 'status': status,
                                     'voltage': round(msg.voltage, 2), 'charge_speedup': self.charge_speedup}

    def _soc(self):
        """Call with self.lock held. State of charge 0..1, or None if unknown."""
        if self._now() - self.battery_t > BATTERY_STALE_S:
            return None
        return self.state['battery']['pct'] / 100.0

    def _job_energy(self, job, start):
        """Predicted Wh for a queued job from the robot's position: every leg
        planned, legs between load and unload carry the payload."""
        if job.id not in self.job_need_wh:
            legs = (job.spec or MISSIONS[job.mission])['legs']
            points = job.points or {}
            loaded_m = empty_m = dwell_s = 0.0
            here, loaded = start, False
            for station, action in legs:
                xy = points.get(station) or STATIONS[station][:2]
                route = (self.planner.plan(here, xy) if here else None) or [xy]
                d = route_length(here or xy, route)
                loaded_m, empty_m = (loaded_m + d, empty_m) if loaded else (loaded_m, empty_m + d)
                if action in ('load', 'unload'):
                    dwell_s += DWELL_S
                    loaded = action == 'load'
                here = xy
            self.job_need_wh[job.id] = job_energy_wh(loaded_m, empty_m, dwell_s, self.payload_kg)
        return self.job_need_wh[job.id]

    def _send_to_dock(self, now, start):
        """Call with self.lock held. Returns the first goal, or None if already there."""
        dock = STATIONS['dock'][:2]
        if start is not None and math.hypot(start[0] - dock[0], start[1] - dock[1]) < 0.3:
            return None
        self.mission = self.charge_trip = TransportMission.goto(*dock, now, start, self.planner)
        return self.mission.current_goal()

    def _supervisor_cb(self, msg: String) -> None:
        try:
            supervisor = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.state['supervisor'] = supervisor
            self.supervisor_t = self._now()

    def _status_cb(self, msg: String) -> None:
        with self.lock:
            self.state['mission_status'] = msg.data

    def _safety_cb(self, msg: String) -> None:
        try:
            safety = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.state['safety'] = safety

    def _now(self) -> float:
        return time.monotonic()

    def _mission_tick(self) -> None:
        now = self._now()
        goal = None
        just_failed = stop_driving = False
        with self.lock:
            if self.mission is not None:
                odom = self.state['odom']
                odom_xy = (odom['x'], odom['y']) if odom else None
                was_active = self.mission.active
                goal = self.mission.update(now, odom_xy, self.state['mission_status'])
                if self.replan_pending and odom_xy and self.mission.active:
                    goal = self.mission.replan_from(odom_xy, now) or goal
                    self.get_logger().info('re-localised: re-planned the current leg from the new pose')
                self.replan_pending = False
                just_failed = was_active and self.mission.phase == 'failed'
            soc = self._soc()
            if soc is not None and self.policy.must_return(soc) and \
                    self.mission is not None and self.mission.active and self.mission is not self.charge_trip:
                self.mission.abort(f'battery critical ({100 * soc:.1f} %) - returned to the dock', now)
                self.get_logger().warn(f'battery critical ({100 * soc:.1f} %): abandoning the mission, docking')
                odom = self.state['odom']
                goal = self._send_to_dock(now, (odom['x'], odom['y']) if odom else None)
                stop_driving = goal is None      # already at the dock
            self._record_finished_job(now)
            next_goal = self._start_next_job(now)
        if goal is not None:
            self.publish_goal(*goal)
        if next_goal is not None:
            self.publish_goal(*next_goal)
        if stop_driving:
            self.cmd_pub.publish(String(data='cancel'))
        if just_failed:
            # stop VFH+ driving toward the abandoned goal (same path as operator cancel)
            self.get_logger().warn(f'mission failed: {self.mission.abort_reason}')
            self.cmd_pub.publish(String(data='cancel'))
            with self.lock:
                self.state['goal'] = None

    def _map_tick(self) -> None:
        """2 Hz: fold the latest scan into the live obstacle map and hand the
        persistent learned obstacles to the planner."""
        with self.lock:
            odom, scan, drop = self.state['odom'], self.last_scan_raw, self.last_drop
            if not self._localized():
                return          # a wrong pose would turn real walls into 'learned obstacles'
        if odom is None or scan is None:
            return
        now = self._now()
        ranges, angle_min, inc = scan
        with self.lock:   # HTTP threads read the map too
            pose = (odom['x'], odom['y'], odom['yaw'])
            self.live_map.update(pose, ranges, angle_min, inc, now)
            if drop is not None:
                # objects below the LiDAR: what the drop sensor sees and the LiDAR does not
                lidar = [(ROBOT['lidar']['x_offset_m'] + r * math.cos(angle_min + i * inc), r * math.sin(angle_min + i * inc))
                         for i, r in enumerate(ranges) if math.isfinite(r)]
                self.live_map.update_low(pose, unseen_by_lidar(low_obstacles(drop), lidar), ground_points(drop), now)
            self.planner.set_dynamic(self.live_map.persistent(now))

    def clear_map(self) -> None:
        with self.lock:
            self.live_map.clear()
            self.planner.set_dynamic(None)

    def _record_finished_job(self, now) -> None:
        """Call with self.lock held. Moves the running job to history once
        its mission is over (complete / failed / aborted - including aborts
        caused by cancel or a manual map goal)."""
        job, m = self.queue.current, self.job_mission
        if job is None or (m is not None and m.active):
            return
        status = m.phase if m is not None and m.phase in ('complete', 'failed') else 'aborted'
        reason = m.abort_reason if m is not None else 'mission lost'
        self.queue.finish(job, status, reason, m.replans if m is not None else 0, now)
        self.job_mission = None
        self.get_logger().info(f'job #{job.id} {job.label}: {status}' + (f' ({reason})' if reason else ''))

    def _start_next_job(self, now):
        """Call with self.lock held. Starts the next queued job if the robot
        is free. Returns the first goal to publish, or None."""
        if self.mission is not None and self.mission.active:
            return None
        job = self.queue.next_to_start()
        if job is None:
            self.state['charging_hold'] = None
            return None
        odom = self.state['odom']
        start = (odom['x'], odom['y']) if odom else None
        soc = self._soc()
        if soc is not None:
            need = self._job_energy(job, start)
            hold = self.state['charging_hold']
            if hold is not None and not self.policy.charged(soc):
                return None
            if hold is None and not self.policy.can_start(soc, need):
                if not self.policy.can_start(self.policy.resume, need):
                    self.queue.mark_started(job, now)
                    self.queue.finish(job, 'failed', f'needs {need:.0f} Wh, more than a charge gives', 0, now)
                    return None
                after = 100 * self.policy.soc_after(soc, need)
                self.state['charging_hold'] = (f'job #{job.id} would end at {after:.1f} % (reserve '
                                               f'{100 * self.policy.reserve:.0f} %) - charging to '
                                               f'{100 * self.policy.resume:.0f} % first')
                self.get_logger().info(f'battery {100 * soc:.0f} %: {self.state["charging_hold"]}')
                self.job_need_wh.pop(job.id)       # re-estimate from the dock once charged
                return self._send_to_dock(now, start)
            if hold is not None:
                self.get_logger().info(f'charged to {100 * soc:.0f} % - starting job #{job.id}')
                self.state['charging_hold'] = None
        m = TransportMission(job.mission, now, start, self.planner, spec=job.spec, points=job.points)
        self.queue.mark_started(job, now)
        self.mission = m
        self.job_mission = m
        goal = m.current_goal()
        if goal is None:
            self.queue.finish(job, 'failed', m.abort_reason, 0, now)
            self.job_mission = None
            return None
        self.get_logger().info(f'job #{job.id} started: {job.label}')
        return goal

    def queue_action(self, data):
        """POST /api/queue. Returns (http_code, message)."""
        action = data.get('action')
        now = self._now()
        with self.lock:
            try:
                if action == 'add' and data.get('mission') == 'custom':
                    # pickup / dropoff: a station name or {"x": .., "y": ..}
                    ends = [v if isinstance(v, str) else (float(v['x']), float(v['y']))
                            for v in (data.get('pickup'), data.get('dropoff'))]
                    spec, points, label = custom_job_spec(*ends, planner=self.planner)
                    job = self.queue.add('custom', now, spec=spec, points=points, label=label)
                    return 200, f'job #{job.id} queued: {label}'
                if action == 'add':
                    job = self.queue.add(str(data.get('mission', '')), now)
                    return 200, f'job #{job.id} queued'
                if action == 'remove':
                    self.queue.remove(int(data.get('id', -1)))
                    return 200, 'removed'
                if action == 'clear':
                    self.queue.clear()
                    return 200, 'cleared'
                if action == 'pause':
                    self.queue.pause()
                    return 200, 'queue paused'
                if action == 'resume':
                    self.queue.resume()
                    return 200, 'queue resumed'
            except (KeyError, ValueError, TypeError) as ex:
                if isinstance(ex, (KeyError, TypeError)) and data.get('mission') == 'custom':
                    return 400, 'custom job needs pickup and dropoff: a station name or {"x": .., "y": ..}'
                return 400, str(ex)
        return 400, 'expected action: add|remove|clear|pause|resume'

    def get_state_json(self) -> bytes:
        with self.lock:
            now = self._now()
            snapshot = dict(self.state)
            if now - self.supervisor_t > 1.0:   # publishes at 20 Hz; silent = not running
                snapshot['supervisor'] = None
            snapshot['mission'] = self.mission.to_dict(now) if self.mission else None
            snapshot['queue'] = self.queue.to_dict(now)
            cells = self.live_map.cells(now)
            snapshot['live_map'] = {'cells': cells, 'count': len(cells)}
        return json.dumps(snapshot).encode('utf-8')

    def publish_goal(self, x: float, y: float) -> None:
        self.goal_pub.publish(Point(x=float(x), y=float(y), z=0.0))
        with self.lock:
            self.state['goal'] = {'x': float(x), 'y': float(y)}

    def publish_cmd(self, cmd: str) -> None:
        self.cmd_pub.publish(String(data=cmd))
        if cmd == 'cancel':
            with self.lock:
                self.state['goal'] = None
                if self.mission is not None:
                    self.mission.abort('cancelled', self._now())

    def manual_goal(self, x: float, y: float):
        """Operator-picked goal: rejects points outside the site or inside a
        known obstacle, otherwise aborts any active mission and drives a
        planned 'goto' mission there (same A* routing as transport
        missions - raw goals straight to VFH+ hit the same corner traps).
        Returns (http_code, message)."""
        error = validate_goal(x, y)
        if error:
            return 400, error
        with self.lock:
            if self.mission is not None:
                self.mission.abort('manual goal override', self._now())
            odom = self.state['odom']
            start = (odom['x'], odom['y']) if odom else None
            self.mission = TransportMission.goto(x, y, self._now(), start, self.planner)
            goal = self.mission.current_goal()
            if goal is None:
                return 409, f'cannot drive there: {self.mission.abort_reason}'
        self.publish_goal(*goal)
        return 200, 'ok'

    def start_mission(self, name: str):
        """Returns (http_code, message)."""
        if name not in MISSIONS:
            return 400, f'unknown mission {name!r}'
        with self.lock:
            if self.mission is not None and self.mission.active:
                return 409, f'mission {self.mission.name!r} already active - cancel it first'
            odom = self.state['odom']
            start = (odom['x'], odom['y']) if odom else None
            self.mission = TransportMission(name, self._now(), start, self.planner)
            goal = self.mission.current_goal()
            if goal is None:
                return 409, f'cannot start: {self.mission.abort_reason}'
        self.publish_goal(*goal)
        self.get_logger().info(f'transport mission started: {name}')
        return 200, 'ok'


def make_handler(node: MissionServerNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass  # keep the terminal quiet during the demo

        def end_headers(self):
            # without this Firefox kept showing a stale cached dashboard.html
            # after updates (observed: old page with no mission/safety panels)
            self.send_header('Cache-Control', 'no-store')
            super().end_headers()

        def _send_json(self, obj, code=200):
            body = json.dumps(obj).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/' or self.path == '/index.html':
                try:
                    with open(DASHBOARD_HTML_PATH, 'rb') as f:
                        body = f.read()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                except FileNotFoundError:
                    self._send_json({'error': 'dashboard.html not found'}, 500)
            elif self.path == '/api/state':
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                body = node.get_state_json()
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/api/layout':
                # The site model the planner and safety zones use: layout
                # boxes, or SLAM map obstacle cells plus keep-out boxes.
                items = SITE.draw_items()
                zones = [{'name': n, 'cx': z['box'][0], 'cy': z['box'][1], 'hx': z['box'][2], 'hy': z['box'][3],
                          'max_payload_kg': z['max_payload_kg'], 'reason': z['reason'],
                          'active': n in node.planner.no_go}
                         for n, z in load_no_go_zones().items()]
                self._send_json({'source': SITE.source, 'obstacles': items['boxes'],
                                 'cells': items['cells'], 'cell_size': items['cell_size'], 'no_go_zones': zones})
            elif self.path == '/api/stations':
                self._send_json({
                    'stations': [{'name': n, 'x': x, 'y': y, 'kind': k}
                                 for n, (x, y, k) in STATIONS.items()],
                    'missions': [{'name': n, 'material': s['material'],
                                  'legs': [{'station': st, 'action': a} for st, a in s['legs']]}
                                 for n, s in MISSIONS.items()],
                })
            else:
                self._send_json({'error': 'not found'}, 404)

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            raw = self.rfile.read(length) if length else b'{}'
            try:
                data = json.loads(raw.decode('utf-8') or '{}')
            except json.JSONDecodeError:
                self._send_json({'error': 'bad json'}, 400)
                return

            if self.path == '/api/goal':
                try:
                    x, y = float(data['x']), float(data['y'])
                except (KeyError, TypeError, ValueError):
                    self._send_json({'error': 'expected {"x":..,"y":..}'}, 400)
                    return
                code, message = node.manual_goal(x, y)
                if code == 200:
                    self._send_json({'ok': True})
                else:
                    self._send_json({'error': message}, code)
            elif self.path == '/api/queue':
                code, message = node.queue_action(data)
                if code == 200:
                    self._send_json({'ok': True, 'message': message})
                else:
                    self._send_json({'error': message}, code)
            elif self.path == '/api/mission':
                code, message = node.start_mission(str(data.get('mission', '')))
                if code == 200:
                    self._send_json({'ok': True})
                else:
                    self._send_json({'error': message}, code)
            elif self.path == '/api/cmd':
                cmd = data.get('cmd')
                if cmd == 'clear_map':
                    node.clear_map()
                    self._send_json({'ok': True})
                    return
                if cmd not in ('cancel', 'pause', 'resume', 'estop', 'clear_estop'):
                    self._send_json({'error': 'bad cmd'}, 400)
                    return
                node.publish_cmd(cmd)
                self._send_json({'ok': True})
            else:
                self._send_json({'error': 'not found'}, 404)

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = MissionServerNode()

    server = ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), make_handler(node))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
