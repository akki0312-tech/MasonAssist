# MasonAssist

**An autonomous tracked material transporter for construction sites — simulated in ROS 2 Jazzy and Gazebo Harmonic.**

MasonAssist carries materials around a construction site. It drives to a storage area, "loads" bricks or blocks, delivers them to where they're needed and returns to its dock. Along the way it avoids obstacles, slows down and stops for people, and reports everything live to a web dashboard, where an operator can queue jobs and intervene.

This is a **simulation project**. Nothing here has run on physical hardware.

---

## At a glance

| Area | Result | Evidence |
|---|---|---|
| Navigation | 11/11 runs complete across fixed jobs, a custom job, a 5-goal tour and an unmapped box dropped on the route; repeatable to about 1 s and 2 cm | [Navigation evaluation](#navigation-evaluation) |
| Localisation | odometry drifts like real track odometry (up to 4 m); with a SLAM map and AMCL, 6/6 jobs complete with 2–4 cm mean / 9 cm max pose error. Without localisation, 0/6. A lost robot is noticed and re-localises: moved mid-job 3/3 (detected in 2.2–2.4 s), started away from the dock 5/5 | [Localisation](#localisation-slam-map--amcl-vs-drifting-odometry) |
| Safety | an independent supervisor has the final say on every command. Every check was triggered live; a frozen navigation node, LiDAR relay, mission server or supervisor each stops the robot. An IMU tilt guard stops a loaded robot climbing or standing on slopes beyond its limit | [Safety supervisor](#safety-supervisor), [verification log](docs/VERIFICATION.md#safety), [tilt guard](docs/terrain/supervisor_guard.md) |
| Payload & terrain | 0–25 kg: no effect on slopes up to 30° concrete / 20° gravel and clay. 50 kg tips on 30–35°. The tilt guard catches being on such a slope. A **drop-off sensor** stops the loaded robot 0.70–0.80 m before an unmarked steep crest, so it no longer tips (zones: 0.18 m, where marked) | [Payload & terrain](#payload--terrain-simulation) |
| Hardware-ready | robot and site described in two config files; the robot plans on its SLAM map (7/7 runs, same as the authored layout) | [Planning on the SLAM map](#planning-on-the-slam-map), [Running on a real robot](#running-on-a-real-robot) |
| Battery | jobs start only if the battery is predicted to finish them above a 20 % reserve; otherwise the robot docks and charges to 80 % first. Below 10 % mid-trip it abandons the trip and docks. Both checked live | [Battery & charging](#battery--charging) |
| Low objects | a box lower than the LiDAR dropped on the route, unmarked: before, the robot drove into it 6/6 and every job failed; now it stops, learns the box and drives around it: 6/6 complete, closest pass 0.44 m | [Unmarked low objects](#unmarked-low-objects) |
| Tests | 288 unit tests; reproducible evaluation tools for navigation, mapping and terrain | [Tests](#tests) |

Every result comes from tools in this repository and can be re-run (`tools/`). The raw data is in `docs/`.

---

## What it does

- **Transport missions** — multi-leg jobs such as *brick pickup → building door → dock*, with load/unload stops and payload tracking. A **custom job** takes any pick-up and drop-off: a station or a point clicked on the map.
- **Job queue + history** — queue several deliveries and the robot runs them back to back. A failed or cancelled job pauses the queue until the operator resumes it. The queue and history are saved (`~/.ros/masonassist/queue.json`) and survive a mission-server restart. A job that was running at the time is not resumed: it is marked aborted, the queue pauses, and the robot stays stopped until the operator resumes.
- **Route planning** — A\* on the site's SLAM map (plus keep-outs for what the LiDAR can't map) plans corner-safe waypoints for every leg and every map click. The simulation's authored layout is an alternative (`--site=layout`).
- **Localisation** — odometry drifts the way real track odometry does (slip on distance and turning). The robot localises with AMCL against a map of the site built with SLAM (slam_toolbox), so it stays within a few centimetres of its true position. A monitor checks the LiDAR against the map and notices when the robot is lost; the robot then stops driving and turns in place until the monitor and AMCL find its pose again.
- **Live obstacle map** — obstacles the LiDAR sees that aren't in the site layout (debris, a new pallet) and that stay put for 4 s are learned into an occupancy grid. The robot reroutes around them immediately, and they clear again once the LiDAR sees through the empty space.
- **Local obstacle avoidance** — a VFH+ (Vector Field Histogram Plus) controller drives between waypoints using live 360° LiDAR.
- **Human-aware safety** — LiDAR returns that *aren't* part of the known site layout are treated as possible people or debris. The robot slows to 40 % within 2 m and stops within 1 m in its path, then resumes 1 s after the path clears.
- **Independent safety supervisor** — a separate node has the final say on every velocity command. It stops the robot if navigation, the LiDAR, odometry, the IMU or the operator link goes silent, latches the e-stop, clamps speed, blocks driving into anything at the body, keeps a loaded robot within a payload-dependent tilt limit, and stops before the ground ahead drops away too steeply or before an object too low for the LiDAR (both seen by a downward-looking sensor at the front). Below it, the tracks stop by themselves if commands stop arriving.
- **Recovery and failure handling** — escape and rotate-in-place recovery. If a leg makes no progress for 45 s it's re-planned, and after 2 re-plans the mission fails cleanly with a reason.
- **Operator controls** — pause, resume, cancel, emergency stop. Clearing an e-stop leaves the robot *paused*: it never starts moving again on its own.
- **Battery & auto-charging** — a simulated battery drains with time, distance and payload. Before each job the dispatcher plans its legs and predicts the energy; a job that would end below the reserve waits while the robot charges at the dock. A critically low battery ends the current trip and sends the robot to the dock.
- **Payload & terrain tested** — 0–50 kg loads on concrete, gravel and clay ramps up to 35°, in simulation. The drive has realistic acceleration limits.
- **Live dashboard** — map with the site layout, live LiDAR, trajectory, planned route, stations and the robot's true vs estimated pose; mission, safety, localisation, queue and history panels. Click the map to send the robot somewhere.
- **A living site** — two construction workers patrol their lanes and cross the robot's area. The site has material storage (bricks, blocks, cement, pipes, timber, sand), a partly built building with delivered pallets inside, scaffolding, a site office, toilets, a concrete mixer, a water tank, a generator with fuel drums, a waste skip, a formwork stack beside the brick route, traffic cones around a work zone, and loading-bay markings at each station.

---

## Quick start

**Requirements:**
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8) with `ros-jazzy-ros-gz`
- `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-joint-state-publisher`
- `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-amcl`, `ros-jazzy-nav2-map-server`, `ros-jazzy-nav2-lifecycle-manager`
- Python 3 with `numpy`; `matplotlib` and `pytest` for the evaluation tools and tests
- A web browser

It was developed and tested in a UTM ARM64 Ubuntu VM with software rendering (no GPU).

**Build:**

```bash
cd ~/Desktop/masonassist_ws          # or wherever you cloned it
source /opt/ros/jazzy/setup.bash
# optional, needs python3-rosdep (sudo rosdep init && rosdep update once):
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

**Run:**

```bash
./start_demo.sh              # Gazebo 3D window + robot + workers + dashboard
./start_demo.sh --headless   # no Gazebo window (much faster in a VM; the dashboard still shows everything)
./start_demo.sh --restart    # stop anything already running, then start
./stop_demo.sh               # stop everything cleanly
```

Then open **http://localhost:8080**.

The defaults are drifting odometry with AMCL localisation on the saved map, and no payload. Other options:

```bash
./start_demo.sh --payload=25                             # 25 kg pallet on the deck
./start_demo.sh --odometry=perfect --localization=none   # robot uses the simulator's true pose
./start_demo.sh --localization=none                      # drifting odometry, no localisation (it gets lost)
./start_demo.sh --site=layout                            # plan on the authored obstacle list instead of the SLAM map
./start_demo.sh --start=-5.5,-1,0                        # spawn away from the dock; localisation is not told
./start_demo.sh --battery=20                             # start at 20 % charge (charger runs 60x faster for the demo)
```

`start_demo.sh` refuses to start if a stack is already running, to avoid two controllers fighting over `/cmd_vel`. After startup it waits 5 s, then checks that every component is still running and that odometry, LiDAR, IMU, supervisor and navigation status are all flowing. If anything is missing, it names it, stops the partly started stack and exits with an error. Logs go to `/tmp/masonassist_demo/`.

<details>
<summary>Running the pieces manually (three terminals)</summary>

```bash
# 1 - simulation + robot + localisation + navigation + safety supervisor
#     (defaults: odometry:=drift localization:=amcl payload_kg:=0; add headless:=true for no GUI)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch masonassist_description gazebo.launch.py \
    world_file:=construction_site.world enable_vfh_plus:=true

# 2 - moving workers
source /opt/ros/jazzy/setup.bash
python3 src/masonassist_description/scripts/worker_mover.py

# 3 - mission server + dashboard (odometry/localization are only shown on the dashboard)
source /opt/ros/jazzy/setup.bash
python3 src/masonassist_description/scripts/mission_server.py \
    --ros-args -p pose_topic:=/robot_pose -p odometry:=drift -p localization:=amcl
#   the queue is saved to ~/.ros/masonassist/queue.json; -p queue_file:='' keeps it in memory only.
#   Clear queue on the dashboard empties the waiting jobs; delete the file to also forget the history.
```
</details>

---

## Architecture

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic - construction_site.world"]
    ROBOT["MasonAssist robot<br/>TrackedVehicle + OdometryPublisher (true pose)<br/>gpu_lidar"]
    WORKERS["worker_1 / worker_2"]
  end

  BRIDGE["ros_gz_bridge<br/>/cmd_vel /ground_truth/odom /scan_raw /clock<br/>set_pose service"]
  DRIFT["odom_drift<br/>realistic track odometry"]
  LOC["AMCL + map_server<br/>(saved SLAM map)"]
  MPP["map_pose_publisher"]
  SFF["scan_frame_fix"]
  TF["odom_to_tf_broadcaster<br/>robot_state_publisher"]
  VFH["vfh_plus_node<br/>VFH+ core + safety gate"]
  SUP["safety_supervisor<br/>watchdogs, e-stop latch,<br/>speed clamp, collision guard"]
  MS["mission_server<br/>missions, A* planner, live map,<br/>job queue, HTTP API"]
  WM["worker_mover"]
  UI["Browser dashboard<br/>localhost:8080"]

  ROBOT <--> BRIDGE
  BRIDGE -- "/scan_raw" --> SFF -- "/scan" --> VFH
  BRIDGE -- "/ground_truth/odom" --> DRIFT -- "/odom" --> TF
  SFF -- "/scan" --> LOC -- "map→odom TF" --> MPP
  DRIFT -- "/odom" --> MPP -- "/robot_pose" --> VFH
  VFH -- "/cmd_vel_nav" --> SUP -- "/cmd_vel (20 Hz)" --> BRIDGE
  SFF -- "/scan" --> SUP
  MS -- "/mission_cmd, /operator_heartbeat" --> SUP
  MS -- "/goal_pose, /mission_cmd" --> VFH
  VFH -- "/mission_status, /safety_status" --> MS
  SFF -- "/scan" --> MS
  MPP -- "/robot_pose" --> MS
  MS <-- "HTTP JSON" --> UI
  WM -- "set_pose" --> BRIDGE
  BRIDGE --> WORKERS
```

**How a delivery works:**
1. The operator queues a job in the dashboard.
2. `mission_server` takes the next job and plans a route with A\* over the site model (the SLAM map plus keep-outs, by default) and any learned obstacles, keeping 0.7 m from both. It publishes one waypoint at a time on `/goal_pose`.
3. `vfh_plus_node` steers toward the current waypoint with VFH+ on live LiDAR, using the localised pose (`/robot_pose`). Its safety gate limits speed near unmapped obstacles.
4. Every second, `mission_server` checks whether the remaining route now crosses a learned obstacle, and reroutes if it does.
5. It advances to the next waypoint when the robot reaches the current one, and marks a station reached only when the pose estimate confirms the robot is there.
6. Load or unload, then the next leg, and finally back to the dock.

### Safety supervisor

Navigation never drives the robot directly. `vfh_plus_node` publishes `/cmd_vel_nav`; `safety_supervisor` is the only publisher of `/cmd_vel`. It sends a command every 50 ms, and that command is zero unless all of these hold:

| Check | Stops with reason |
|---|---|
| E-stop pressed — latched; after Clear E-Stop still zero until Resume | `estop`, `hold_after_estop` |
| Mission cancelled — zero until a new goal | `cancelled` |
| `/scan` or `/odom` older than 0.5 s | `stale_scan`, `stale_odom` |
| Mission server heartbeat (`/operator_heartbeat`, 2 Hz) older than 2 s | `link_lost` |
| Navigation command older than 0.3 s (node hung or crashed) | `stale_cmd` |
| LiDAR return within 0.15 m of the body in the direction of travel — rotation still allowed | `collision_guard` |
| `/imu` older than 0.5 s | `stale_imu` |
| Tilt (IMU) at or above the payload's limit: 35° up to 25 kg, 22° at 50 kg. Released 2° below the limit; Resume allows creeping off at 0.1 m/s | `tilt_limit` |
| The body's leading edge, plus 0.25 m, would enter a no-go zone (from `site.yaml`) that applies to this payload. Rotation is allowed; a robot already inside may only creep out | `no_go_zone` |
| `/robot_pose` older than 0.5 s, when no-go zones apply | `stale_pose` |
| The ground ahead (drop-off sensor) falls away more steeply than the payload's tilt limit, or a beam finds no ground at all. Forward only: reversing and turning are allowed, and it releases only after the robot has backed or turned away | `drop_ahead` |
| `/drop_scan/points` older than 0.5 s | `stale_drop` |
| An object lower than the LiDAR (seen by the drop-off sensor, more than 0.06 m high, not seen by the LiDAR) in the body's lane less than 0.8 m ahead. Forward only, releases after backing or turning away, like `drop_ahead` | `low_obstacle` |

- **Speed limits:** speeds above 0.25 m/s / 0.5 rad/s are clamped, and to 0.1 m/s within 5° of the tilt limit.
- **Tilt limits** come from the terrain tests below. They stop a loaded robot climbing or standing on a slope that's too steep. They can't prevent rolling over a crest onto a steep descent, because the tilt only rises once the robot is already going over. Two things prevent it. **No-go zones** are steep slopes marked in advance in `site.yaml`, with a payload limit; the planner routes around them and the supervisor won't drive into them. The **drop-off sensor** sees an unmarked descent before the robot reaches it ([details](docs/terrain/supervisor_guard.md)).
- **Independence:** it runs separately from navigation, with its own rules in `safety_supervisor_core.py`, so a hung, crashed or misbehaving navigation node can't keep the robot moving.
- **Sim time:** command and sensor ages are measured in sim time (which is wall time on a real robot), with a 1.0 s wall-clock backstop. With the Gazebo window open, the simulation itself sometimes pauses, for up to 0.82 s of wall time in which only about 0.12 s of sim time passes. The robot can't move during those pauses, so they don't count as stale. Judged in wall time, they caused up to 11 false stops per mission.
- **Backstop below the supervisor:** the track controllers stop the tracks if no command has arrived for 0.5 s.

---

## Using the dashboard

**Map (left)**

| Layer | Meaning |
|---|---|
| Grey cells / boxes | The known site the planner uses: SLAM map cells, with keep-outs as dashed boxes (`--site=layout`: the authored obstacle boxes) |
| Red dots | Live LiDAR returns |
| Orange dots | LiDAR returns not explained by the layout — possible person or debris |
| Cyan line | Trajectory (the robot's pose estimate) |
| Dashed purple line | Planned A\* route for the current leg |
| Dark-orange squares | Learned obstacles (live map) |
| Coloured squares | Stations: storage (orange), delivery (green), dock (grey) |
| Cyan triangle | The robot and its heading — where it thinks it is |
| Faint grey triangle | Where the robot really is (simulator ground truth) |
| Red hatched boxes | No-go zones for the current load (grey when the load is under the zone's limit) |
| P / D circles | Pick-up / drop-off points chosen for a custom job |

Click anywhere on the map to send the robot there. Points outside the site or inside an obstacle are rejected with the reason shown.

**Panel (right)**
- **Mission status** — `navigating`, `reached`, `blocked`, `recovering`, `stalled`, `yielding` (stopped for a person/obstacle), `paused`, `estopped`, `idle`.
- **Safety** — `CLEAR`, `SLOW (distance)`, `STOP - yielding (distance)`, and how many unmapped returns are visible.
- **Safety supervisor** — `OK`, or why it's holding the robot (e-stop, hold, cancelled, stale LiDAR/odometry/IMU, operator link lost, obstacle at body, tilt limit), whether speed is being clamped, and the current tilt against its limit. Shows `not running` if its status stops arriving.
- **Robot pose** — the pose estimate, plus a **Localisation** line: mode, odometry type, and the live error against the simulator's truth.
- **Battery** — charge, charging / discharging / full and voltage. While the next job waits for a charge, the queue banner says why.
- **Velocity** — what navigation asked for (`/cmd_vel_nav`) next to what was sent to the robot (`/cmd_vel`).
- **Transport Missions** —
  - `+ Queue …` buttons for the two fixed jobs.
  - A **Custom job**: pick a pick-up and a drop-off from the station lists, or choose *point on map…* and click the map, then **+ Queue custom job**. The robot loads at the pick-up, unloads at the drop-off and returns to the dock. A job is rejected with the reason if a point is outside the site, inside an obstacle or unreachable, or if pick-up and drop-off are the same place.
  - The running job, waiting jobs (✕ to remove), Pause/Resume queue, Clear queue, and the current mission's legs, payload and elapsed time.
- **Job History** — every finished job with its result, run time, re-plans and failure reason.
- **Mission Controls** — Pause / Resume / Cancel Mission / Emergency Stop / Clear E-Stop.

| Control | Effect |
|---|---|
| Pause / Resume | Robot holds position / continues the same leg |
| Cancel Mission | Aborts the current job; the queue pauses |
| Emergency Stop | Zero velocity immediately, held until cleared |
| Clear E-Stop | Robot stays **paused** — press Resume to move again |

---

## Results

Everything below was measured in simulation in this repository's VM, with the tools in `tools/`. The samples are small: they show the system working and repeatable, not statistical reliability. The run-by-run records of how each feature was checked as it was built are in [`docs/VERIFICATION.md`](docs/VERIFICATION.md).

### Navigation evaluation

One command runs every scenario repeatedly, each from a clean restart with the robot at the dock. It writes `runs.csv` (one row per run), a trace per run, `summary.md` and a path plot:

```bash
python3 tools/eval_navigation.py                              # default set: 11 runs, ~45 min headless
python3 tools/eval_navigation.py --scenarios bricks --reps 1  # quick check
python3 tools/eval_navigation.py --gui                        # with the Gazebo window (slower)
```

Output goes to `eval_results/<timestamp>/`. The reference run below is committed in [`docs/eval/`](docs/eval/) ([summary](docs/eval/summary.md), [CSV](docs/eval/runs.csv)).

| Scenario | Success | Time (s) | Driven (m) | Path ratio | Min body clearance (m) | Max arrival error (m) | Reroutes | Supervisor stops |
|---|---|---|---|---|---|---|---|---|
| bricks_to_building | 3/3 | 151.7 ± 0.4 | 26.23 | 0.94 | 0.093 | 0.287 | 0 | 0 |
| blocks_to_scaffold | 3/3 | 165.9 ± 1.5 | 29.42 | 0.96 | 0.218 | 0.289 | 0 | 0 |
| custom job (map point → map point) | 2/2 | 114.2 ± 0.7 | 19.94 | 0.94 | 0.257 | 0.286 | 0 | 0 |
| 5 chained map-click goals | 1/1 | 157.1 | 28.12 | 0.95 | 0.101 | 0.293 | 0 | 0 |
| bricks + unmapped box dropped on the route | 2/2 | 162.0 ± 0.6 | 27.91 | 1.00 | 0.089 | 0.293 | 1 each | 0 |

![Driven paths](docs/eval/paths.png)

What the columns mean:
- **Path ratio:** distance driven ÷ shortest planned route. Just under 1 is normal, since the robot cuts waypoint corners and stops within 0.35 m of each station. The debris runs drive about 6 % further for the detour.
- **Body clearance:** the smallest gap between the robot's footprint and any obstacle's box in the site layout, which is conservative. The closest pass, about 0.09 m, is to the warning sign's box beside the building door. That box covers the whole sign, including its board above robot height; the actual gap to the 4 cm post at robot height was 0.27 m.
- **Run conditions:** this reference run used perfect odometry (the simulator's true pose), from before localisation and the drive acceleration limits were added. The localisation comparison below repeats these scenarios with drifting odometry and AMCL. After the acceleration limits, a bricks / blocks / goals check completed in 159 / 172 / 164 s.
- **Debris:** both debris runs learned the box (26 and 27 cells), rerouted once and completed.
- **Supervisor:** it never had to override navigation in these runs.

### Unmarked low objects

The 2D LiDAR scans 0.27 m above the ground, so it can't see a pile of bricks, a pallet base or rubble lower than that. The site's own low objects are keep-outs drawn in `site.yaml`, but a new one that nobody drew was invisible. The front drop-off sensor already looks at the ground 0.36–1.6 m ahead. It now also reports returns that rise more than 0.06 m above the robot's ground, more steeply than 45° (a box's face, not a ramp), where the LiDAR has nothing within 0.2 m. With those returns:
- the safety supervisor stops forward motion (`low_obstacle`), and
- the live map learns them in a separate layer that LiDAR beams can't clear (they pass over it), so the planner routes around them.

`tools/low_obstacle_test.py` drops a 0.5 × 0.5 m box, 0.12 or 0.2 m high, about 2 m along the planned route from the dock, on 3 routes, and sends the robot to the goal ([before](docs/low_obstacles/low_obstacles_before.md), [after](docs/low_obstacles/low_obstacles.md)).

| | Jobs complete | Closest gap to the box | What happened |
|---|---|---|---|
| Before | 0/6 | 0.00 m (every run) | drove into the box, made no progress, failed after 2 replans |
| After | **6/6** | 0.44–0.56 m | stopped (`low_obstacle`), learned the box (4–6 cells), drove around it; 94–106 s |

On the construction site (bricks, blocks, 5 goals) the supervisor never stepped in, and on the ramp lanes it never reported `low_obstacle` (ramps are not objects). In the unit tests' ray-cast a 0.15 m box is seen 1.2 m ahead of the body; an 0.08 m one only within about 0.6 m.

```bash
python3 tools/low_obstacle_test.py                       # 3 routes x 2 heights, ~15 min headless
```

### Localisation: SLAM map + AMCL vs drifting odometry

Real track odometry drifts: tracks slip, and skid-steer turning slips a lot. In simulation, the robot's `/odom` comes from `odom_drift`, which adds that kind of error to the simulator's true motion:
- +3 % on distance;
- +6 % on turning;
- a heading bias that slowly wanders, seeded so runs are repeatable.

Over a mission that adds up to 1–6 m of error. The robot localises against a map of the site, built once with SLAM, using AMCL.

**Map** (`tools/build_map.py`):
- slam_toolbox built the map from a 76 m coverage tour driven on drifting odometry, with the workers moved off site so people aren't mapped.
- During the tour, raw odometry was off by up to 6.7 m (mean 2.9 m); the SLAM pose was off by at most 0.088 m (mean 0.021 m).
- 99.9 % of the occupied map cells lie on known objects, and 68.6 % of the object outlines were mapped. The misses are the far corner column, the thin safety-tape posts and objects below the LiDAR's 0.27 m scan height.
- The map is in `maps/construction_site.{yaml,pgm}`.

![SLAM map](docs/map/construction_site_map.png)

**Three-way comparison:** the same scenarios (bricks ×2, blocks ×2, 5-goal tour ×2), each from a clean restart. Data: [`docs/localization/runs.csv`](docs/localization/runs.csv).

| Setup | Success | Pose error vs truth (mean / max) | Raw odometry drift (max) | Closest body clearance | Time vs perfect |
|---|---|---|---|---|---|
| Perfect odometry (simulator truth) | 6/6 | 0.000 / 0.009 m | — | 0.094 m | — |
| Drifting odometry, **no** localisation | **0/6** | 0.31–1.43 / 1.83 m | 1.83 m | **0.0 m** (contact) | — |
| Drifting odometry **+ AMCL** (default) | **6/6** | **0.022–0.037 / 0.090 m** | 4.17 m | 0.101 m | +0 to +3 s |

Without localisation:
- every job failed: "no route", "no progress after 2 replans", or a timeout;
- the robot touched obstacles;
- it learned up to 204 cells of phantom obstacles, because it saw the real walls where its drifted pose said there should be none.

With AMCL, every job completed with the same paths and times as perfect odometry.

![Pose error](docs/localization/pose_error.png)

```bash
python3 tools/eval_navigation.py --scenarios bricks,blocks,goals --reps 2 --odometry drift --localization amcl
python3 tools/eval_navigation.py ... --odometry drift --localization none     # to see it fail
python3 tools/build_map.py                                                    # rebuild the map
```

### Lost robot: detection and relocalisation

AMCL can lock onto a wrong pose and stay confident about it: after the robot was lifted and moved, its own position estimate still said ±0.08 m. `localization_monitor` checks independently. It projects the LiDAR returns from the believed pose and scores the fraction that land on something in the map. In normal missions, with workers walking past, the score never fell below 0.78 (median 0.99). With a wrong pose it was 0.12–0.20.
- **Lost:** a score below 0.6 for 2 s, or AMCL's position std above 1 m.
- **Response:** the mission pauses and the robot turns in place; the safety supervisor allows rotation only (`localization_lost`), and no obstacles are learned from the wrong pose. The monitor searches the whole map for where the current scan fits best. If one place clearly wins, it sets AMCL's pose there; if two places look alike, it searches again with the next view. AMCL's own global particle scatter is the fallback.
- **Gives up:** if it hasn't re-localised within 90 s, it stops turning and stays paused for the operator.
- **Recovered:** a score of 0.85 or more for 2 s, with a std below 0.3 m. The mission server then clears the live map and re-plans the current leg from the new pose.
- The dashboard shows the state and the scan fit, with a banner while the robot is lost.

`tools/relocalization_test.py`. Data: [`docs/localization/relocalization.csv`](docs/localization/relocalization.csv).

| Test | Result | Detected | Re-localised | Pose error after | Driven while lost |
|---|---|---|---|---|---|
| Kidnap: teleported 2.9–7.7 m during a bricks job | **3/3** jobs completed | 2.2–2.4 s | 3.0–7.8 s | 0.013–0.018 m | 0.04–0.11 m |
| Started away from the dock (`--start`) | **5/5** localised, then drove to the dock | during startup | 2.4–8.0 s | 0.032–0.071 m | — |

A robot started away from the dock is found while the stack is still starting up, so for those runs the time comes from the monitor's own log.

```bash
python3 tools/relocalization_test.py                         # 3 kidnaps + 5 start-away runs
python3 tools/relocalization_test.py --kidnaps 1 --starts 0  # one kidnap
```

### Payload & terrain (simulation)

`tools/terrain_test.py` loads the robot with 0 / 15 / 25 / 50 kg and drives it on a test world of ramps.
- **Payload:** a pallet of bricks fixed on the deck, `--payload=KG` in `start_demo.sh`. Its height follows its mass, so a heavier load also raises the centre of gravity.
- **Ramps:** concrete (μ 1.0) at 10° / 20° / 30° / 35°, gravel (μ 0.6) at 10° / 20° / 30°, and wet clay (μ 0.4) at 10° / 20°, plus a 10° side slope.
- **Driving:** commands go straight to the tracks (no navigation or supervisor), at 0.2–0.25 m/s, with the drive's 0.5 m/s² acceleration limit.

Full tables: [`docs/terrain/summary.md`](docs/terrain/summary.md); data: [`results.csv`](docs/terrain/results.csv).

| | 0 kg | 15 kg | 25 kg | 50 kg |
|---|---|---|---|---|
| Climb from level ground | 10–30° concrete, 10–20° gravel and clay | same | same | 10–20° only |
| Hold and hill start, placed on the slope | all slopes up to 35°, no slide | same | same | **tipped over on 35°** |
| Downhill stop from 0.25 m/s | 0.07 m; 0.10 m on 20° clay; 0.18 m on 30° gravel | same | same | 0.07 m up to 20°; **1.3 m slide on 30° gravel; tipped over on 30° and 35° concrete** |
| Flat stop from 0.25 m/s | 0.067 m | 0.076 m | 0.065 m | 0.075 m |
| 10° side slope | stable, no sideways drift | same | same | same |

What the results show:
- **Up to 25 kg the robot is unaffected.** It handled every slope up to 30° on concrete and up to 20° on gravel and clay, with no slip, no slide-back and 7–10 cm stopping distances.
- **50 kg is the limit case.** The load's centre sits about 0.43 m above the ground. Braking down a 30° slope, or simply standing on 35°, tipped the robot over (pitch about 90°). On 30° gravel it slid 1.3 m before stopping.
- **Operating limit taken from these results:** with a 50 kg load, stay on slopes of 20° or less; empty or at 25 kg, up to 30° on concrete.
- **The safety supervisor's IMU tilt guard enforces part of this** ([results](docs/terrain/supervisor_guard.md)). With 50 kg it stops the robot climbing onto 30° and holds it when it's standing on 30–35°, while loaded 20° slopes and the empty robot on 30° are unaffected. It **can't** prevent the crest roll-over: with 50 kg, driving off the plateau onto 30° or 35° tipped the robot whether at a constant 0.1 m/s, at 0.25 m/s, with or without a stop. The tip happens as it rolls over the edge, before the tilt reaches the limit. Avoiding it needs the slope known in advance. **No-go zones** do that: with every ramp of 30° or more marked as a zone for loads over 25 kg, the 50 kg robot stopped **0.18 m before the crest** of the 30° and 35° concrete and 30° gravel descents, still level, instead of tipping or sliding. The empty robot and loaded 20° slopes were unaffected ([results](docs/terrain/supervisor_guard.md#no-go-zones-added-after-the-tilt-guard)). **With no zones at all**, the drop-off sensor stopped the 50 kg robot **0.70–0.80 m before** those crests, level, while 50 kg on 20° and the empty robot on 30° drove down and up as before ([results](docs/terrain/supervisor_guard.md#drop-off-sensor-added-after-the-zones)).
- **Approach corners:** climbs from level ground onto 35° concrete and 30° gravel stalled at the sharp corner where the ground meets the ramp, even empty. Placed directly on those slopes, it held and drove up. That's an approach-geometry limit, not a grip limit.
- **Why the drive has acceleration limits:** this test first showed the tracks changing speed instantly (stopping in under 2 cm from 0.25 m/s). The drive now accelerates and brakes at 0.5 m/s², about 7 cm to stop.
- **This is a rough model.** It uses Coulomb friction, where weight cancels out of grip, which is why payload mostly matters through tipping. Real tracks on soil also sink and shear, and real motors have torque limits. Read these numbers as relative, not absolute.

![Pitch while climbing](docs/terrain/pitch_profiles.png)

```bash
python3 tools/terrain_test.py                                   # full matrix, ~80 min
python3 tools/terrain_test.py --payloads 0 --lanes concrete_10  # quick check
python3 tools/terrain_test.py --supervisor                      # tilt guard + no-go zones
python3 tools/terrain_test.py --supervisor --no-zones           # tilt guard + drop-off sensor only
```

### Battery & charging

The simulated battery (`battery_sim`, simulation only) publishes the standard `sensor_msgs/BatteryState` on `/battery_state`; on a real robot the BMS driver publishes it instead. The energy model in `config/robot.yaml` (`battery:`) is assumed, not measured:
- **Pack:** 960 Wh (24 V, 40 Ah); 480 W dock charger; charging when the robot stands within 0.35 m of the dock.
- **Draw:** 40 W idle (computer, LiDAR, IMU), plus 0.07 Wh per metre driven and 0.0007 Wh per metre per kg of payload.

**Policy** (`battery_core.py`, in `mission_server`):
- **Before each job:** every leg is planned from the robot's position, and the energy predicted from route length, load/unload stops and the payload on loaded legs. If the battery would end the job below **20 %**, the job waits; the robot drives to the dock and charges to **80 %**, then the job starts on its own. A job that would need more than a charge gives fails with the reason.
- **During any trip:** below **10 %**, the trip is abandoned and the robot docks. An abandoned job pauses the queue, like any aborted job.
- **No `/battery_state`:** the policy is off and jobs run as before.

**Live checks** (`--battery`, charger sped up 60× so a charge takes about a minute):

| Test | Result |
|---|---|
| Start away from the dock at 20.3 %, queue a bricks job | job held ("would end at 19.9 %"); drove to the dock, charged 20 → 80 % in 75 s, then ran the job to completion. Predicted 0.42 % for the job, used 0.4 % |
| Start away from the dock at 10.05 %, send a far map goal | crossed 10 % on the way: trip abandoned, robot drove back to the dock and charged to full |
| Default start (100 %) | no hold; the regular demo is unchanged |

A bricks job uses under half a percent, so a full charge runs for hours; the low starting charges above are how the policy is exercised in a short demo.

### Planning on the SLAM map

By default the robot works from the **SLAM map**, not from a hand-written obstacle list. That's the path a real robot takes on a site it has only mapped.
- **Obstacles for planning:** route planning, the "unmapped return = possible person" check, the live map and goal validation all use the map's occupied and never-seen cells.
- **Keep-outs:** added for what a 2D LiDAR can't map. Every object lower than 0.5 m is one, along with pallet bases and a taped-off area.
- **Map cleanup:** four speckle cells are erased.

All of this is in `config/site.yaml`. `--site=layout` switches back to the simulation's authored list. Same scenarios, same conditions ([details](docs/eval/site_map/summary.md)):

| Site source | Success | Blocks job (sim time) | Closest real clearance | Max pose error |
|---|---|---|---|---|
| SLAM map + keep-outs (default) | 7/7 | 144 s | 0.133 m | 0.103 m |
| Authored layout | 7/7 | 167 s | 0.148 m | 0.084 m |

The map records objects at their real size, while the authored boxes are padded. That opens a shorter route to the scaffold and makes blocks jobs about 20 s faster; elsewhere the times are equal.
- **Keep-outs were measured, not guessed.** A first map-mode run passed 2 cm from a 0.37 m rubble pile whose footprint the LiDAR had only partly mapped. Every object lower than 0.5 m is now a keep-out, and a test enforces that.
- **"Real" clearance** is measured against the world's actual collision shapes at robot height. The older box-based number is still recorded alongside it.

---

## Running on a real robot

The logic doesn't change: navigation, safety supervisor, missions, dashboard, SLAM and AMCL all talk to standard ROS topics. What changes is configuration and a hardware layer underneath.

**Configuration (no code changes):**
- **`config/robot.yaml`:**
  - body size, LiDAR mount and min range, and the bearings where the robot's own body blocks the LiDAR;
  - navigation radius and safety margin;
  - speed limits, collision-guard margin and tilt limits;
  - battery capacity, draw and charging thresholds.
  
  Copy it, measure the real robot, and set `MASONASSIST_ROBOT_CONFIG=/path/robot.yaml`.
- **`config/site.yaml`:**
  1. Build a map of the site: drive the robot around with `localization:=slam`, as `tools/build_map.py` does in simulation.
  2. Draw keep-outs for anything lower than the LiDAR or off-limits, and no-go zones (with a payload limit) over steep slopes.
  3. Erase speckle.
  4. Set the stations and missions.
  
  Then point `MASONASSIST_SITE_CONFIG` at the file.

**Hardware layer (new code):**

| Simulation | Real robot |
|---|---|
| Gazebo + `ros_gz_bridge`, TrackedVehicle | A motor-driver node: `/cmd_vel` → left/right track speeds. The 0.5 m/s² acceleration limit and the 0.5 s command timeout must be in the motor-controller firmware |
| `OdometryPublisher` → `odom_drift` | Track-encoder odometry publishing `/odom` and TF `odom→base_footprint`, ideally fused with the IMU (e.g. `robot_localization`) |
| Gazebo LiDAR + `scan_frame_fix` | The LiDAR's ROS driver, publishing `/scan` in `laser_frame` |
| Gazebo IMU | IMU driver → `/imu` |
| Gazebo drop-off sensor (5 × 8 beams) | A downward-tilted depth camera or ToF/LiDAR array about 0.4 m up at the front, publishing `/drop_scan/points` in the sensor frame; set its rows, columns and height in `robot.yaml` (`drop_sensor:`) |
| `battery_sim` | The BMS driver, publishing `sensor_msgs/BatteryState` on `/battery_state`, and a real dock charger with contacts |
| Software e-stop | A hardware e-stop circuit that cuts motor power. The software one stays as a second layer |
| `worker_mover`, `/ground_truth/odom`, `set_pose` | Not used |
| `start_demo.sh` + `gazebo.launch.py` | A `robot.launch.py` with the same nodes, `use_sim_time:=false`, and the URDF of the real robot |

The simulation stays useful alongside the real robot: the same nodes run in both, so every change can be checked with `tools/eval_navigation.py` first.

---

## HTTP API

All endpoints are on `http://localhost:8080`.

| Method | Path | Body | Notes |
|---|---|---|---|
| GET | `/api/state` | | pose estimate (`odom`) and true pose (`truth`), scan, commanded velocities (`cmd_vel_nav`, `cmd_vel`), supervisor, safety, localisation mode and health, battery (`battery`, `charging_hold`), goal, mission, queue, live map |
| GET | `/api/layout` | | known obstacle boxes |
| GET | `/api/stations` | | stations and predefined missions |
| POST | `/api/queue` | `{"action":"add","mission":"bricks_to_building"}` | also `remove` (`id`), `clear`, `pause`, `resume`; 400 on bad input |
| POST | `/api/queue` | `{"action":"add","mission":"custom","pickup":"block_pickup","dropoff":{"x":-5.5,"y":-1.0}}` | custom job; `pickup` / `dropoff` = station name or `{"x","y"}`; 400 with the reason if it can't be run |
| POST | `/api/mission` | `{"mission":"blocks_to_scaffold"}` | start immediately; 409 if a mission is active |
| POST | `/api/goal` | `{"x":-3.0,"y":-3.0}` | planned trip to a point; 400 if outside the site or inside an obstacle |
| POST | `/api/cmd` | `{"cmd":"estop"}` | `pause`, `resume`, `cancel`, `estop`, `clear_estop`, `clear_map` (forget learned obstacles) |

```bash
curl -X POST localhost:8080/api/queue -H 'Content-Type: application/json' \
     -d '{"action":"add","mission":"bricks_to_building"}'
curl -X POST localhost:8080/api/queue -H 'Content-Type: application/json' \
     -d '{"action":"add","mission":"custom","pickup":{"x":4.5,"y":-1.5},"dropoff":"scaffold"}'
```

## ROS interfaces

| Name | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `scan_frame_fix` → everyone (360° LiDAR, frame `laser_frame`) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Gazebo `OdometryPublisher` (true 3-D pose) → `odom_drift`; also read by evaluation and the dashboard's true-pose marker |
| `/odom` | `nav_msgs/Odometry` | `odom_drift` → TF `odom→base_footprint`, AMCL, supervisor |
| `/map` | `nav_msgs/OccupancyGrid` | `map_server` (saved SLAM map) → AMCL |
| `/imu` | `sensor_msgs/Imu` | Gazebo IMU on the robot (10 Hz) → `safety_supervisor` (tilt guard) |
| `/drop_scan/points` | `sensor_msgs/PointCloud2` | Gazebo drop-off sensor (10 Hz, 5 × 8 beams, sensor frame) → `safety_supervisor` (drop guard, low objects), `mission_server` (live map) |
| `/robot_pose` | `nav_msgs/Odometry` (frame `map`) | `map_pose_publisher` (AMCL's `map→odom` + `/odom`) → `vfh_plus_node`, `mission_server` |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `vfh_plus_node` → `safety_supervisor` |
| `/cmd_vel` | `geometry_msgs/Twist` | `safety_supervisor` → bridge → TrackedVehicle (20 Hz, always) |
| `/operator_heartbeat` | `std_msgs/String` | `mission_server` → `safety_supervisor` (2 Hz) |
| `/supervisor_status` | `std_msgs/String` (JSON) | `safety_supervisor` → `mission_server`: `reason`, `clamped`, `front_clear_m`, `tilt_deg`, `tilt_limit_deg`, `zone` |
| `/goal_pose` | `geometry_msgs/Point` | `mission_server` → `vfh_plus_node` (one waypoint at a time) |
| `/mission_cmd` | `std_msgs/String` | `pause`, `resume`, `cancel`, `estop`, `clear_estop` (read by `vfh_plus_node` and `safety_supervisor`) |
| `/mission_status` | `std_msgs/String` | `vfh_plus_node` → `mission_server` |
| `/safety_status` | `std_msgs/String` (JSON) | `vfh_plus_node` → `mission_server` |
| `/battery_state` | `sensor_msgs/BatteryState` | `battery_sim` (or a real BMS driver) → `mission_server` (1 Hz) |
| `/world/masonassist_world/set_pose` | `ros_gz_interfaces/SetEntityPose` | `worker_mover` → Gazebo |

---

## Tests

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 -m pytest src/masonassist_description/test/
```

288 tests covering:
- the VFH+ core and node, and LiDAR self-occlusion handling;
- safety zones and the safety supervisor, including the tilt guard, no-go zones and the drop-off guard (ground profiles ray-cast over crests, edges, holes, ramps and walls) and low-object detection (boxes vs ramps, bumps and what the LiDAR sees);
- the A\* planner, the live obstacle map, the mission sequencer and the job queue (including saving and restoring it);
- the robot and site config files, and the SLAM-map site model (keep-outs, cleanup, every leg routable on the map);
- world-vs-obstacle-registry consistency;
- drifting odometry and pose composition (including a teleport that odometry must not see);
- the localisation monitor, and the supervisor allowing rotation only while lost;
- the battery model and the charging policy;
- the evaluation metrics, the payload model and the terrain world;
- controller selection.

---

## Limitations

- **Simulation only** — no hardware testing.
- **The drop-off sensor only looks ahead** — it stopped the 50 kg robot before every steep descent tested, without zones. A false stop part-way down the allowed 20° slope with 50 kg (5 of 12 runs) came from the sensor's 1 cm range steps and is fixed: 12/12 reach the bottom now. The 50 kg margin is still thin (20° allowed, limit 22°), so a real sensor's accuracy must be set in `robot.yaml` (`range_err_m`). But it sees nothing sideways or behind (when reversing), and how early it catches an edge depends on its mounting height. The simulated ground is clean: water, glass, dark or very rough ground are untested. Marking known steep slopes as no-go zones remains the stronger protection. In simulation, Gazebo's IMU orientation is exact.
- **Odometry drift is modelled, not physical** — `odom_drift` adds track-odometry-style errors to the simulator's true motion. A real robot's drift will have its own character, and AMCL's noise parameters may need retuning.
- **Keep-outs are still hand-made, but no longer the only protection** — planning uses the SLAM map, but a 2D LiDAR can't map objects lower than its scan plane, so the site's known low objects are keep-out boxes in `config/site.yaml`. Here they come from the simulation's knowledge of the world; on a real site an operator draws them. A *new* low object nobody drew is now seen by the front drop-off sensor (6/6 test boxes avoided), but only straight ahead: not beside or behind the robot, not under 0.06 m, and an 0.08 m object only within about 0.6 m. Right in front of the body (closer than ~0.36 m) is a blind spot, so the stop latches until the robot backs or turns away. A learned low object stays on the map until the sensor sees ground there again or the map is cleared. There is no Nav2. The live map only learns objects that stay put for 4 s.
- **Relocalisation needs a distinctive view** — AMCL starts at the dock; a lost robot (moved mid-job, or started elsewhere) is found by matching its scan against the map, which worked in 8/8 test runs. Where two places look alike, the monitor keeps turning and searching, and gives up after 90 s for the operator. A real site that changes a lot from the map would make this harder.
- **"Unmapped" is not person recognition** — anything not in the layout (a person, debris, a new pallet) triggers the safety zones the same way.
- **LiDAR self-occlusion mask** — two 9° bands where the robot's own tracks block the LiDAR are ignored. A very narrow obstacle that sits *only* inside those bands could go unseen; in that case the controller reports no data and stops rather than driving on.
- **The emergency stop is software** — the supervisor sends zero velocity, but on a real robot the e-stop must also cut motor power in hardware. If the supervisor itself hangs, the track controllers' 0.5 s command timeout stops the robot (measured: stopped in 0.62 s, moved 0.12 m). A real robot needs the same timeout in its motor controllers.
- **The collision guard is a last resort** — it only checks a straight lane the width of the body in the direction of travel, ignores the two self-occlusion bands, and has a 0.15 m margin sized for 0.25 m/s.
- **Workers are teleported**, not physics-driven, so they can't be pushed by the robot.
- **The battery model is assumed** — capacity, draw and charger power are plausible values, not measurements, and turning costs no more than driving straight (skid-steer turning really costs a lot). The job estimate assumes 0.15 m/s average speed. Battery and charging are simulated: the dock has no physical contacts, and nothing stops the robot at 0 % except the 10 % return rule.
- **Gazebo's 3D window is CPU-heavy** with software rendering; use `--headless` on slow machines.

---

## Repository layout

```
start_demo.sh / stop_demo.sh            one-command demo start/stop
tools/eval_navigation.py                repeatable navigation evaluation -> CSV, summary, path plot
tools/build_map.py                      SLAM mapping tour -> maps/construction_site.{yaml,pgm} + quality check
tools/terrain_test.py                   payload x slope x surface test matrix -> docs/terrain/ (--supervisor: tilt guard)
tools/relocalization_test.py            lost-robot tests (kidnap, start away) -> docs/localization/relocalization.csv
tools/low_obstacle_test.py              unmarked low box on the route -> docs/low_obstacles/
tools/make_terrain_world.py             generates worlds/terrain_test.world
docs/eval/, docs/localization/,         reference results: navigation evaluation, localisation
  docs/map/, docs/terrain/                comparison, SLAM map, payload & terrain
docs/eval/site_map/                     planning on the SLAM map vs the authored layout
docs/VERIFICATION.md                    run-by-run verification log
src/masonassist_description/
  launch/gazebo.launch.py               simulation, bridges, robot spawn (+payload), localisation, VFH+, safety supervisor
  launch/terrain_test.launch.py         vehicle-only stack for terrain tests
  models/masonassist/model.sdf          robot model (tracks with acceleration limits and command timeout, LiDAR, IMU, odometry)
  worlds/construction_site.world        construction site: stations, materials, building, facilities, workers
  worlds/terrain_test.world             ramp lanes (slope x surface) and a side slope
  maps/construction_site.{yaml,pgm}     SLAM map of the site (AMCL localises on it)
  config/robot.yaml                     robot parameters (body, LiDAR, speeds, tilt limits, battery, drop-off sensor)
  config/site.yaml                      site: obstacle source (SLAM map / layout), keep-outs, no-go zones, stations, missions
  config/terrain_site.yaml              no-go zones for the terrain test world (generated)
  config/amcl.yaml, slam_mapping.yaml   localisation and mapping parameters
  scripts/
    vfh_plus_core.py                    VFH+ algorithm (ROS-free)
    vfh_plus_node.py                    ROS controller: VFH+, recovery, escape, safety gate
    safety_supervisor_core.py           independent safety rules (ROS-free)
    drop_guard.py                       drop-off sensor -> ground profile ahead -> too steep? low object? (ROS-free)
    safety_supervisor.py                ROS node: /cmd_vel_nav -> checks -> /cmd_vel
    safety_zones.py                     human-aware slow/stop logic (ROS-free)
    site_planner.py                     A* route planner on the known layout + learned obstacles (ROS-free)
    live_map.py                         live obstacle map from LiDAR (ROS-free)
    transport_mission.py                stations, missions, custom jobs, mission sequencer (ROS-free)
    job_queue.py                        job queue and history (ROS-free)
    mission_server.py                   ROS node + HTTP API + dashboard server
    dashboard.html                      the web dashboard
    worker_mover.py                     moves the construction workers; site obstacle registry
    odom_drift_core.py / odom_drift.py  drifting track odometry from the true pose (ROS-free core + node)
    map_pose_publisher.py               /robot_pose = map->odom (AMCL) + /odom
    battery_core.py / battery_sim.py    battery model + charging policy (ROS-free) / simulated battery node
    localization_monitor_core.py / localization_monitor.py
                                        lost-robot detection (scan vs map) + global relocalisation (ROS-free core + node)
    robot_config.py                     loads config/robot.yaml (ROS-free)
    site_model.py                       site obstacles from the SLAM map + keep-outs, or the authored layout (ROS-free)
    site_config.py                      site config path + no-go zones (ROS-free, light)
    payload_model.py                    loaded pallet link for the robot model (ROS-free)
    eval_metrics.py                     evaluation metrics: path length, clearance, arrival error, map quality (ROS-free)
    scan_frame_fix.py, odom_to_tf_broadcaster.py   LiDAR frame and TF helpers
  test/                                 pytest suite
```

## Development history / legacy files

These are kept because they record how the project got here, and some are still covered by tests, but they aren't part of the current system:

| File | What it was |
|---|---|
| `HANDOFF.md` | Original robot geometry, TF and propulsion validation notes. Its target spec says "~80 kg including payload"; the simulated robot is 100 kg plus payload. |
| `scripts/simple_obstacle_avoidance.py`, `scripts/validation/baseline_obstacle_avoidance.py`, `test/test_baseline_obstacle_avoidance.py` | The first reactive obstacle-avoidance controller and its validation, replaced by VFH+. It can still be started with `enable_obstacle_avoidance:=true` (mutually exclusive with VFH+). |
| `worlds/masonassist.world` | The original empty test world; still the launch file's default `world_file` (`start_demo.sh` uses `construction_site.world`). |
| `worlds/vfh_plus_validation.world` | Obstacle course used to validate VFH+ behaviour. |
| `worlds/nav2_mapping.world`, `maps/masonassist_mapping_v1.*` | An early SLAM experiment on a small world, before the construction site existed. |
| `launch/display.launch.py`, `config/masonassist.rviz` | RViz view of the robot model. |

## License

MIT — see [LICENSE](LICENSE).
