# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

ROS 2 **Jazzy** workspace (Ubuntu 24.04) with two deployment targets sharing one algorithm core:

- **Real robot** — Unitree Unilidar L1/L2 (also Livox/Velodyne/Ouster/Hesai) LiDAR-inertial
  odometry, optional GPS/UTM georeferencing, optional RGB colorization and loop closure.
- **VRX simulation** — an autonomous WAM-V USV: Point-LIO odometry → water-surface cloud
  filtering → Nav2 → differential thrust.

The core algorithm is **Point-LIO**: per-point (high-bandwidth) LiDAR-inertial odometry using
an iterated Kalman filter on manifold (IKFoM) with ikd-Tree map management.

**Git history is thin.** The repo was initialized with two commits (both from 2026-09, the
second one de-submoduling `src/vrx/` into plain directories), so `git log`/blame will not
explain *why* code looks the way it does — most of the codebase predates the initial commit.
The reasoning lives in unusually dense code comments (read them before "simplifying" a value),
in `report*/`, and in the root `CHANGES_*.md` files. Many constants are the result of recorded
A/B experiments; changing one silently invalidates a report.

**Single workspace.** The VRX packages were merged into `src/vrx/` (the old `~/lidar_project/vrx_ws`
overlay is gone), so everything builds and sources together.

## Build & test

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

colcon build --packages-select usv_navigation     # focused rebuild
colcon test --packages-select usv_navigation      # pytest + ament_copyright/flake8/pep257
colcon test-result --verbose
```

Only `usv_navigation` and `orbbec_reconstruction` have real unit tests — all pure algorithm
functions, no ROS graph: `test_dynamic_obstacle_tracker.py`, `test_geodesy.py`,
`test_mavlink_rtk_bridge.py`, `test_system_diagnostics.py`, `test_target_waypoint_serial.py`.
Run a single case with `install/setup.bash` sourced:

```bash
python3 -m pytest src/usv_navigation/test/test_mavlink_rtk_bridge.py -k mission -v
```

Everything else is validated by live diagnostic scripts, not unit tests:
`src/lidar_timestamp_adapter/test/` holds `verify_*.py` / `measure_*.py` / `diag_*.py` for
topics, TF, timing lag, stationary LIO drift, costmap pipeline and water rejection. Run them
against a live chain with `python3`. `./test_nav2.sh` is a Nav2 dry-run (spawns all nodes,
needs no sim or LIO).

**A stale `build/` breaks C++ packages after a system upgrade.** `usv_cloud_filter` once failed
with `没有规则可制作目标"/opt/ros/jazzy/lib/libfastcdr.so.2.2.7"` purely because apt had moved
libfastcdr 2.2.7 → 2.2.8 while the CMake cache still pinned the old path — the package's source
was untouched. Clear `build/<pkg> install/<pkg>` rather than editing code.

## Running the VRX USV chain

`./usv.sh start` runs the whole chain in order and is the normal entry point;
`stop` / `status` / `restart` manage it. Logs land in `.usv_logs/`, PIDs in `.usv_pids`.
The seven steps, which are also the individual scripts:

| # | Script | What it starts |
|---|--------|----------------|
| ① | `./sim.sh [world]` | VRX Gazebo sim (default `sydney_regatta`) + `clock_bridge_watchdog` |
| ② | `./lio.sh [norviz]` | `cloud_filter` (NaN/water reject) + Point-LIO + LIO RViz |
| ③ | — | water-surface cloud filter (`usv_cloud_filter`), started after a TF check |
| ④ | `./nav.sh` | Nav2 stack + `costmap_3d_markers` + `click_to_goal` goal gateway |
| ⑤ | `./bridge.sh` | `usv_control_bridge`: Nav2 velocity → differential thrust |
| ⑥ | — | `usv_click_gazebo`: click in the Gazebo view → Nav2 goal |
| ⑦ | `./view.sh [2d]` | 3D navigation RViz |

GPS anchoring (`./gps.sh`, `navsat_transform_node`) is **commented out** of `usv.sh`:
VRX's simulated GPS jumps and makes the boat "fly" in RViz. `./ekf.sh` is a separate optional
EKF chain, also not part of `usv.sh` — if used it must be cold-started after `sim.sh` and
`lio.sh` and never restarted mid-run (a Gazebo clock jump explodes the EKF `dt` and
`/odometry/filtered` diverges to NaN).

```bash
./goto.sh 20 10 [yaw]   # send a Nav2 goal; 'here' prints pose, 'cancel' aborts
./boat.sh fwd 15        # manual driving, auto-zeros thrust (fwd/back/left/right/stop)
USV_DYNAMIC_TRACKER=true ./usv.sh start   # enable the dynamic-obstacle tracker (default off)
```

`./goto.sh` and `usv.sh` deliberately verify **actual** readiness (every managed Nav2 node
`active [3]`, both action servers present) rather than trusting a live launch PID. Keep that
property when editing them — a surviving launch parent does not mean the chain is usable.

**Between experiment runs**, always `./usv.sh stop && ros2 daemon stop`, then confirm with `ps`
that gz / ros2 / rviz / nav2 / laserMapping / cloud_filter / bridge are all gone. Stale launch
parents create duplicate TF and control writers.

## Running the real robot

```bash
ros2 launch my_mapping_launcher mapping_no_gps.launch.py   # ★ driver → Point-LIO → RViz
ros2 launch my_mapping_launcher all_in_one.launch.py       # + GPS/UTM fusion
ros2 launch my_mapping_launcher with_camera.launch.py      # + camera
ros2 launch point_lio mapping_unilidar_l1.launch.py        # Point-LIO only (also _l2, avia, mid360, ouster64, velody16, horizon)
./demo.sh                                                  # interactive: 1) plain LIO 2) RGB map 3) both
```

For the **dual-antenna RTK + Nav2** real-boat chain (no simulator, no thrust), `./real_boat.sh`
wraps `ros2 launch my_mapping_launcher real_boat_system.launch.py` — full setup and wiring in
`MAVLINK_RTK_SETUP.md` (Chinese). The RTK/MAVLink pieces are in `usv_navigation`:

- `mavlink_rtk_bridge.py` — minimal hand-rolled MAVLink subset over pyserial (no external
  mavlink dep): FC telemetry UART → `/gps/fix`, `/gps/heading` (ENU yaw = π/2 − compass),
  `/gps/status` (JSON diagnostics). Also uploads the path as a MAVLink mission when
  `mission_upload_enabled:=true`. With `target_input_enabled:=true` it **additionally**
  accepts a target pushed by the FC on that same UART via `POSITION_TARGET_GLOBAL_INT`
  (msgid 87) and republishes it as `/target/fix` — the same interface
  `target_waypoint_serial` produces, so the downstream conversion chain is untouched.
  The two are mutually exclusive (`real_boat_system.launch.py`'s `target_input_via_mavlink`
  flips both, since two publishers of `/target/fix` would race). With
  `mission_download_enabled:=true` the bridge instead **pulls the FC's own mission** as a GCS
  (`MISSION_REQUEST_LIST` 43 → `MISSION_COUNT` 44 → `MISSION_REQUEST_INT` 51 →
  `MISSION_ITEM_INT` 73 → `MISSION_ACK` 47) and publishes it as a `GeoPath` on
  `/target/geopath` — the multi-waypoint entry point. Only `MAV_CMD_NAV_WAYPOINT` items are
  kept; command-only items carry lat/lon 0 and would otherwise inject a waypoint at (0, 0).
  Skipped items still consume a `MISSION_REQUEST_INT` — `seq` is dense and must not be
  short-circuited.

  Upload and download **compose only via `mission_download_once`** (the default): the
  operator's Mission-Planner mission is read once, and the boat owns the FC mission from then
  on. The node holds the *first* upload back until that read completes (so an empty `/plan`
  cannot `MISSION_CLEAR_ALL` the operator's mission before it is read), then resumes the
  queue. Continuous polling together with `mission_upload_enabled` is **rejected with
  `ValueError`** — the boat would read its own uploaded plan straight back as the target.
  Real-boat session runbook: `REAL_BOAT_OPERATIONS.md` (Chinese) — pre-flight checks,
  Mission Planner setup, the read-then-upload flow, readiness fields to watch, and
  troubleshooting. Full design and FC-side questions in `MAVLINK_FC_INTEGRATION.md`.

  **Mode B restart trap:** after the boat uploads, the FC mission *is* the boat's own planned
  path, not the operator's intent. Re-push the mission from Mission Planner before every
  session, and start the Jetson **after** writing it (once-mode reads on startup only).

- `heading_to_imu.py` — fuses RTK absolute yaw with L1 IMU roll/pitch → `/gps/heading_imu`
  (stops publishing if RTK yaw goes stale >2.5 s).
- `geodetic_goal_planner.py` / `geodetic_path_publisher.py` / `target_to_goal.py` /
  `target_waypoint_serial.py` — path-only WGS84 ↔ UTM ↔ metric goal conversion and serial
  target input. **These compute/republish paths and never send `NavigateToPose` or thrust.**
  Target input has three mutually exclusive producers: `/target/fix` → `target_to_goal`
  (single goal, from either the serial text protocol or MAVLink msgid 87), and
  `/target/geopath` → `target_waypoints_to_goals` (ordered route, from the serial
  `WAYPOINTS,...` protocol or a MAVLink mission download). All feed
  `geodetic_goal_planner`, which submits the whole ordered route to
  `ComputePathThroughPoses` in one shot.
- `usv_monitor/` — Qt5 dashboard for real-boat diagnostics; reads params and writes only the
  explicitly listed core params, never actuators. `Vue/` is the newer web equivalent (below).

### Real-boat launch composition and waypoint chain

`real_boat_system.launch.py` is a real top-level chain, not just the RTK bridge. It declares
its own L1 driver node + sensor TFs, includes `point_lio`'s `mapping_unilidar_l1.launch.py`,
`usv_cloud_filter`, `usv_localization`'s `navsat_only.launch.py`, `navigation.launch.py` (Nav2)
and `geodetic_io.launch.py`, staggered by `TimerAction` (t=2 LIO, t=3 cloud filter, t=4 navsat,
t=5 Nav2, t=5.5 geodetic I/O, t=7 RViz). GPS is a branch: `gps_protocol:=mavlink` (default)
starts `mavlink_rtk_bridge` **instead of** the NMEA driver via `IfCondition`/`UnlessCondition`.
**It starts no thrust bridge** — the real boat is path-only; the thrust
`usv_control_bridge` is never launched here.

Note this chain's TF root differs from the generic `all_in_one` one: `mapping_unilidar_l1.launch.py`
sets `odom_header_frame_id: camera_init` / `odom_child_frame_id: base_link`, so Point-LIO
publishes **`camera_init → base_link` directly** — there is no `aft_mapped` frame on the real
boat. (`start_mapping.launch.py`, used by `all_in_one`, is the one that introduces
`aft_mapped → body` for `robot_localization`.)

**Consequence — `base_link` on the real boat is the L1 IMU body, ~0.30 m above the water**,
not the hull centre. All `z_*` cloud-filter and Nav2 `min_obstacle_height` thresholds in
`cloud_filter_params_real.yaml` / `nav2_params_real.yaml` are offset from that datum (the
lower bounds are **negative** on purpose: buoy returns and spray sit below `base_link`). In
sim the same datum *is* the water surface. Do not copy thresholds between the two configs, and
do not "fix" a negative `structure_z_min` — elevating it deletes marker buoys from the
costmap input. This was mis-derived once from the sim config and cost 0.30 m of clearance
(`CHANGES_2026-09-11_review_fixes.md` §4).

`geodetic_io.launch.py` is where WGS84 input becomes a metric path, in this order:

```
target_waypoint_serial  serial /target/geopath  ─┐
                                                 ├─→ target_waypoints_to_goals ─→ /goal_poses
target_to_goal  (single target → 1-n point PoseArray) ─┘
                                                 │
                                    geodetic_goal_planner
                                    (ComputePathThroughPoses, use_start=false)
                                                 │
                                          /plan (Path) ─→ geodetic_path_publisher
```

Two invariants that were expensive to get right (`CHANGES_2026-09-08_waypoint_planning.md`):

- **One-shot, not per-segment.** `geodetic_goal_planner` sends the whole ordered route to
  `ComputePathThroughPoses` and gets back a *single* continuous path. The guarantee is that
  `/plan` shows either nothing or one complete route — never "half of the new + half of the old".
  Do not regress it to per-segment `ComputePathToPose` chaining.
- **Goal generation counters.** `click_to_goal` and `geodetic_goal_planner` both tag each
  request with a monotonic generation and compare before touching shared state. Without this,
  "cancel goal A → immediately send B" clears B's handle (or lets A's late result clear B's
  `_busy`), and B can never be cancelled. Preserve the generation checks when editing either.

Waypoint input is validated up front: `strict_waypoint_validation` and `reject_zone_mismatch`
default `true`, so one bad waypoint or a cross-UTM-zone route **rejects the whole route** rather
than silently planning a subset. A rejection must go through `_reject_route()`, which logs *and*
publishes an empty `PoseArray` — a bare `return` leaves `geodetic_goal_planner` replanning the
previous route while the operator believes the new one was accepted, and `_last_waypoints=None`
makes that route permanently unretryable (`CHANGES_2026-09-10_bug_sweep.md` §3).
`experiments/send_waypoints.py` sends a route without commanding motion (`x y x y…` or
`--geodetic lat lon…`).

Distances are bounded by the costmap, not by GPS: `max_target_distance_m` /
`max_waypoint_distance_m` are **45 m**, matching `goal_guard_real.yaml` and the 100×100 m
rolling global costmap (the boat sits at its centre, ±50 m). Raising them without enlarging the
map just lets the planner be handed goals it cannot represent — memory is O(n²).

### Real-boat data monitor (`Vue/`)

A Vue 3 + ECharts web dashboard (separate npm project, `Vue/node_modules` gitignored) that
connects straight to `rosbridge_server` on `:9090` — it is a browser-side replacement for the
Qt `usv_monitor`. It renders a topic-flow topology with per-topic health, GPS-vs-LIO trajectory
overlay, live trend charts, and rosapi `get_param`/`set_param` read/write.

```bash
cd Vue && npm install && ./start_monitor.sh    # dev (HMR); add 'build' for the built bundle
```

`src/topics.js` is the single source of truth for the monitored topics and their parsers —
if a topic shows `red` in the topology the parser's fields no longer match the message; a grey
node means the topic simply has no data. Non-sim topics only (real boat), so start
`./real_boat.sh` (or the equivalent launch) first.

**The `ok` field means "did the parser succeed", never "is the system healthy".** Business
state — preflight not ready, FC heartbeat lost — must be surfaced by `PreflightPanel`, not by
flipping `ok`. Binding `ok` to `preflight_ok` or `heartbeat_received` makes an ordinary
"no LiDAR attached" show up as **解析异常**, which is wrong and was reverted twice
(`CHANGES_2026-09-10_bug_sweep.md` §三之二). Latency fix applied in the same pass: every topic
subscribes with an explicit `throttle_rate` — `/aft_mapped_to_init` and `/unilidar/imu` arrive
at ~2.7 kHz (see `covariance_injector.py:70`) and unfiltered would saturate the public tunnel.
Rendering must be driven by the 1 Hz clock, not a `deep: true` watcher (a deep watcher fires
per message and rebuilds the whole ECharts option, defeating the throttle).

Its top panel is a **pre-flight checklist**, fed by `usv_navigation/system_diagnostics` — a
node that exists because rosbridge can only see ROS topics, not serial devices, processes or
SoC temperature. It publishes `/usv/system_status` (JSON) and `/usv/preflight_ok` (Bool);
checks are split into **blocking** (device present/R-W, device not held by another process —
these gate `preflight_ok`) and **advisory** (node liveness, temperature, memory, disk, TF). The
in-use check is disabled when started from `real_boat_system.launch.py` because that launch
itself opens the ports; run the node standalone *before* the launch to use it as a real gate.

It also reports two things the browser structurally cannot: **TF `camera_init → base_link`**
(a browser cannot query TF, and a broken tree is the most common real-boat failure) and
**point counts for six cloud topics**. The browser must never subscribe to the clouds
directly — a PointCloud2 can be megabytes per frame and would saturate the tunnel — so only
the derived counts cross the wire. `/usv/structure_map_cloud` is listed in
`cloud_frozen_topics` because it **freezes after `structure_map_freeze_after_s` by design**;
without that exemption its ever-growing age would read as a permanent failure on a healthy
boat. `classify_cloud` treats **0 points as a fault**, not as "received successfully" — an empty
cloud means the filter chain is failing (TF break, everything cropped, upstream dead).

The web topic list is **real-boat only**: `/wamv/thrusters/*` and `/usv/safety_stop` were
removed because `usv_control_bridge` is never launched by `real_boat_system.launch.py`, so
they would sit permanently grey and mislead troubleshooting.

Deploying this to a public server is in `VUE_MONITOR_DEPLOYMENT.md` (Chinese). The short
version: rosbridge has **no authentication of its own**, so it binds `127.0.0.1` and is
reached only through the nginx reverse proxy in `deploy/nginx-usv-monitor.conf`, which carries
`auth_basic` (verified: external requests get 401). `deploy/` also holds the systemd units for
that proxy and the tunnel. An external review claimed the port was exposed without auth; it
was not — check `deploy/` before "fixing" it.

## Core algorithm — `point_lio_ros2/`

ROS 2 port of [Point-LIO](https://github.com/hku-mars/Point-LIO) with Unitree + VRX support.

- `src/laserMapping.cpp` — main node. Consumes a LiDAR cloud + IMU, publishes odometry on
  **`/aft_mapped_to_init`** (not `/Odometry`), `/cloud_registered`, `/Laser_map`, `/path`, and
  the `camera_init → aft_mapped` TF.
- `src/Estimator.cpp/h` — the ESKF on IKFoM manifolds. Two parallel filters: IMU-rate prediction
  and LiDAR-rate correction. State = pose, velocity, IMU biases, extrinsic, gravity.
- `src/preprocess.cpp/h` — per-vendor point struct handlers + time-based deskew.
- `src/IMU_Processing.hpp` — forward/backward propagation for per-point undistortion.
- `src/parameters.cpp/h` — YAML → global variables. Add new tunables here **and** in `parameters.h`.
- `include/IKFoM/` (submodule), `include/ikd-Tree/`, `include/FOV_Checker/`.
- `Log/plot*.py` — plot logged IMU/state/timing text files.

**Local modifications beyond upstream Point-LIO** (no git history to reveal them):

- **ZUPT** — an IMU stationarity detector plus zero-velocity update, ~77 references in
  `laserMapping.cpp` and configured by the `zupt_*` keys in `config/vrx_wamv.yaml`. It exists
  because a stationary WAM-V drifted on featureless water. `zupt_position_hold_enable` stays
  `false`: ZUPT constrains velocity, not absolute position.
- PCD saving is flushed **only on graceful SIGINT** (`laserMapping.cpp:1466`). Setting
  `pcd_save_en` at runtime via `ros2 param set` will not trigger a write.

`config/vrx_wamv.yaml` drives `launch/mapping_vrx.launch.py`, which starts three nodes:
`lidar_timestamp_adapter`'s `cloud_filter` (Gazebo `gpu_lidar` emits NaNs that break Point-LIO;
it also rejects returns below `sensor_z_min` to drop the water sheet), `pointlio_mapping`, and
the static `aft_mapped → wamv/wamv/base_link` identity TF. That TF is deliberately owned here,
not by Nav2, so the TF tree is connected before navigation starts.

## Frames

Real robot:

```
camera_init (world origin, set by Point-LIO)
  └── aft_mapped (LIO odometry output)
       └── body (identity to aft_mapped; bridges to robot_localization)
            └── gps_link (measured antenna lever-arm, set in start_mapping.launch.py)
```

VRX sim — same root, different base link, no EKF/GPS by default:

```
camera_init  →  aft_mapped  →  wamv/wamv/base_link
```

`camera_init` **is** Nav2's global frame. `/aft_mapped_to_init` is the odom source directly.
Goals, costmaps, `/cloud_registered` and markers are all in `camera_init`, which is why
`./goto.sh` and RViz "Publish Point" use it unmodified. Sim topics differ from the real robot:
thrust on `/wamv/thrusters/{left,right}/thrust` (Float64), GPS on `/wamv/sensors/gps/gps/fix`.

## USV cloud topology (the part that needs a map)

`usv_cloud_filter/src/obstacle_filter.cpp` is one node with **two independent input paths and
four outputs**. Getting these confused is the easiest way to break navigation:

| Output | Frame | Built from | Consumer |
|--------|-------|-----------|----------|
| `/usv/raw_obstacle_cloud` | `wamv/wamv/base_link` | raw Gazebo scan | **both Nav2 costmaps** (`lidar_cloud`) |
| `/usv/safety_cloud` | base_link | raw Gazebo scan | control bridge emergency stop |
| `/usv/structure_map_cloud` | `camera_init` | `/cloud_registered`, accumulated then **frozen** | dynamic tracker's static-map subtraction |
| `/usv/structure_cloud` | base_link | `/cloud_registered` | `nav_data_logger`, `feature_nav_node` |
| `/usv/costmap_cloud` | base_link | `/cloud_registered` | nothing — legacy/rollback only |

The raw Gazebo scan (`/wamv/sensors/lidars/lidar_wamv_sensor/points`) feeds the costmaps and the
safety stop so obstacle avoidance does not depend on LIO registration. The registered cloud
feeds the persistent structure map. Filtering: self-mask (`self_mask_mode: wamv_geometry`, which
removes float/beam/deck/CPU-case geometry — the old central rectangle hid real bow obstacles),
height band, `max_range: 35 m` crop, 0.1 m voxel, radius outlier removal.

Two non-obvious invariants:

- **Height cropping happens after TF into base_link**, so `z≈0` is the local *boat* vertical
  datum rather than a fixed world height. Thresholds (`structure_z_min`) are tuned against
  measured buoy return heights; raising them deletes marker buoys from the input. On the real
  boat that datum is ~0.30 m above the water, so its lower bounds are negative — see the
  real-boat section above.
- **`output_frame` must stay a boat frame.** Nav2's obstacle layer treats the observation frame's
  origin as the sensor origin for range filtering and raytrace clearing. In `camera_init` the
  "sensor" would sit at the map origin and local avoidance breaks as the boat travels.
- `structure_map_*` accumulates for `structure_map_freeze_after_s` (15 s) then freezes, so the
  tracker subtracts a genuine static map rather than the current moving-target scan from itself.
  The freeze path must also **clear `structure_map_candidates_`** — it is a separate branch from
  the pre-freeze `clear()` and omitting it grows memory without bound on long runs.

`usv_navigation/dynamic_obstacle_tracker.py` (off unless `USV_DYNAMIC_TRACKER=true`) runs
static-map subtraction → XY connected components → nearest-track association → alpha-beta
velocity filter → short-horizon prediction, publishing `/usv/dynamic_obstacle_cloud` in base_link
as a *second* costmap source. Its `expected_update_rate` is `0.0` on purpose: a nonzero value
would mark the whole costmap stale in tracker-disabled runs and time out the planner.

## Nav2 configuration (`usv_navigation/config/nav2_params.yaml`)

The WAM-V is a **differential-thruster boat that cannot rotate in place**. `use_rotate_to_heading`
stays `false`, and the recovery actions are reduced to `spin`/`drive_on_heading`/`wait` with
`backup` removed (Jazzy exposes these through `behavior_server`, not the older
`behavior_plugins` list).

It **can** reverse, and `allow_reversing` is deliberately **`true`**: the planner uses
`motion_model_for_search: REEDS_SHEPP` (not DUBIN) with `minimum_turning_radius: 7.0`, which
emits short reverse segments instead of a 360° loop. With `allow_reversing: false` RPP refuses
to track those segments and the boat stalls on its own plan. Measured reverse authority is
0.435 m/s (79% of forward), so those segments are executable. In-place rotation remains
disabled — that is the genuinely impossible manoeuvre for this hull, reversing is not.

- Planner `SmacPlannerHybrid`, `allow_unknown: true` while both costmaps set
  `track_unknown_space: true` — unobserved cells must not block the start pose on a rolling map,
  but real point-cloud obstacles remain impassable.
- Controller `RegulatedPurePursuitController`, `desired_linear_vel: 0.6` m/s. Higher speeds made
  the turning radius exceed the Dubins assumption and caused circling/shore collisions.
- Footprints differ per config and must not be copied between them: the VRX WAM-V is
  `[[2.6,1.1],[2.6,-1.1],[-2.3,-1.1],[-2.3,1.1]]` (4.9 × 2.2 m) while the measured real boat is
  `[[0.792302,0.295345],…]` (1.21 × 0.62 m, inscribed radius ≈ 0.31 m). Both set
  `inflation_radius: 3.0`; keep inflation ≥ the circumscribed footprint radius
  (3.0 ≥ 2.69 m for the WAM-V — the real boat has far more margin than it needs).
- Plain `nav2_costmap_2d::ObstacleLayer`, not STVL: STVL retained voxels after the scan cleared
  them, which ghosted. Both costmaps are `rolling_window` with `clear_after_reading: true`.
- `xy_goal_tolerance: 2.0` in both configs (`general_goal_checker`).
- A custom BT (`config/usv_nav_to_pose.xml`) does bounded 0.25 Hz replanning; `navigation.launch.py`
  rewrites the placeholder path to an absolute one via `RewrittenYaml`. It also **declares
  `params_file` as a launch argument** — `RewrittenYaml` uses it, and leaving it undeclared only
  fails at run time (substitutions are lazy, so `generate_launch_description()` alone looks fine).

Plugin parameter paths in `ros2 param` land are **dotted**, not slashed:
`GridBased.minimum_turning_radius`, `inflation_layer.inflation_radius`. Any tool (including
`Vue/src/params.js`) using `/` there silently fails to read or write.

`click_to_goal` is the **single goal gateway**, not a passthrough: `/clicked_point` and
`/goal_pose` are validated against `config/goal_guard.yaml` (distance limit, free-and-known
costmap cell, `reject_unknown: true`) and then submitted to the `NavigateToPose` **action**.
Publishing `/goal_pose` alone does not command Nav2. `feature_nav_node` is intentionally **not**
launched — it stays available for offline experiments only.

## Control bridge (`usv_control_bridge/`)

`control_bridge.py` maps `/cmd_vel_smoothed` to differential thrust with a **drag-model
feed-forward and deliberately no velocity PID**:

```
F  = k_v_lin*vx + k_v_quad*vx*|vx|        (coefficients from the WAM-V URDF: x_u=51.3, x_uu=72.4)
dF = k_yaw * wz * yaw_sign
left = F - dF,  right = F + dF            → /wamv/thrusters/{left,right}/thrust
```

The EKF twist diverges to ±60 m/s while the boat physically moves <1 m/s, so feeding it to an
inner velocity loop drove the thrusters full-scale every cycle. RPP already closes the outer
loop on position. If the boat circles the wrong way the bug is upstream in RPP/odometry sign —
`yaw_sign` is the one safe inverter here.

The bridge also owns an **independent forward-corridor emergency stop** driven by
`/usv/safety_cloud` (see `safety_*` params in `config/bridge_params.yaml`), separate from Nav2's
costmap so a planner fault cannot remove collision protection. Two traps live here:
`safety_swept_margin_m` is **read by nothing** — it is computed for a diagnostic log only, so
tuning it does not tighten avoidance; and an **empty `safety_cloud` must not trigger the stop**
(the height band already removed the water, so an empty cloud on open water is correct — making
it fail-safe would freeze the boat in open water).

## Orbbec RGB-D reconstruction (`orbbec_reconstruction/`)

A **standalone** indoor RGB-D reconstruction package (Orbbec Astra Pro Plus → RTAB-Map →
Open3D). It does **not** touch Point-LIO, GPS, Nav2 or the FC, and can be run on its own.
Design doc: `ORBBEC_3D_RECONSTRUCTION_PLAN.md`; operator detail: the package's `README.md`
(both Chinese).

```bash
ros2 launch orbbec_reconstruction camera.launch.py            # camera only (M0 acceptance)
./scripts/check_camera.sh                                     # separate terminal, exit≠0 = fail
ros2 launch orbbec_reconstruction record.launch.py session_name:=room_001
ros2 launch orbbec_reconstruction mapping.launch.py session_name:=room_001
ros2 launch orbbec_reconstruction playback_mapping.launch.py bag_path:=reconstruction_output/room_001/raw
./scripts/export_rtabmap.sh reconstruction_output/room_001
~/venvs/open3d/bin/python src/orbbec_reconstruction/orbbec_reconstruction/open3d_fusion.py \
  --session reconstruction_output/room_001
```

Two structural decisions worth keeping:

- **Record and SLAM are separate entry points.** Real-time SLAM steals CPU/GPU and degrades
  capture; recording first means one MCAP can be replayed under different parameters, which is
  the precondition for reproducibility on this machine.
- **Open3D lives in its own venv.** There is no aarch64 `python3-open3d` in apt (and definitely
  no wheel for the arm64 Jetson). Letting pip and ROS share the system interpreter breaks the
  ROS environment; the fusion script exchanges RGB-D frames, intrinsics and trajectory through
  **plain files**, not ROS messages, so the two never meet.

Three things that must be measured rather than assumed:

- **`depth_scale` cannot be queried.** The driver exposes only the `enable_depth_scale` switch;
  the real value is consumed inside `ob_camera_node.cpp` from the SDK's `getValueScale()` and is
  never published (`ros2 param get /camera/camera depth_scale` → *Parameter not set*). Getting it
  wrong scales the whole model and looks completely normal. `scripts/measure_depth_scale.py`
  recovers it from the driver's own point cloud; measured `0.00100000` (8 samples, 1.7 %
  spread). `open3d_fusion.py` **refuses to run** without it.
- **Depth topic names come from `ros2 topic list`,** never from an assumption — with
  `depth_registration:=true` some driver versions publish
  `/camera/depth_registered/image_raw`. Override with `depth_topic:=…`.
- **The camera is a USB 2.0 device by specification**, so plugging it into a USB 3 port changes
  nothing (it negotiates 480 M). What matters is **supply quality**: through two hub levels it
  browns out, which shows as dropped frames and reconnects. `check_camera.sh` validates **hub
  depth**, not link speed, on purpose.

Unit tests cover pure logic only (config keys not broken — alignment on, point cloud off,
depth range consistent; launch files compile; the fusion script's refusal path). Closed-loop
drift, dimensional error and model completeness require real hardware and live in the plan's
§10–11 procedure, not in pytest.

## Other packages

Real robot:

- **`unitree_lidar_ros2/`** — SDK wrapper publishing `/unilidar/cloud` + `/unilidar/imu`; links
  the prebuilt `unitree_lidar_sdk/lib/<arch>/libunitree_lidar_sdk.a`.
- **`unitree_lidar_sdk/`** — vendor SDK v1.0.10. Wire protocol is **MAVLink** over UDP
  (`include/mavlink/`, custom `SysMavlink` dialect).
- **`my_mapping_launcher/`** — pure-launch orchestration. `all_in_one.launch.py` staggers startup
  (t=0 driver + NMEA GPS, t=2 Point-LIO, t=4 UTM fusion + RViz), and must pass `rviz:=false` down
  when it includes `mapping_unilidar_l1.launch.py` — that launch defaults `rviz` to `true` and
  otherwise opens a **second** RViz alongside `start_mapping`'s. `start_mapping.launch.py` adds
  the `aft_mapped→body` and `body→gps_link` static TFs plus `navsat_transform_node`
  (`config/navsat_params.yaml`: `use_odometry_yaw: true` to trust LIO heading over the
  magnetometer, `zero_altitude: true` to trust LiDAR Z over GPS altitude).
  `PCD/pcd_to_utm.py` converts output PCD to UTM/LAS using a hardcoded georeferencing transform.
- **`my_gps_driver/`** — `/gps/fix` → smoothed, accuracy-filtered `/gps/path` + LINE_STRIP marker.
- **`lidar_camera_fusion/`** — projects LiDAR into the camera image; `/colored_cloud` (per-frame)
  and `/colored_map` (accumulated in `camera_init`, TRANSIENT_LOCAL). Embeds a 90° baseline
  LiDAR→camera rotation; `roll/pitch/yaw` params are degrees on top of it and are live-tunable
  via `rqt_reconfigure` (a change clears and rebuilds the map). **Extrinsics are not fully
  calibrated — color drift is expected.**
- **`visual_loop_closure/`** — ORB keyframe DB + SE(3) Gauss-Newton/LM pose graph; loop
  constraints are identity. Publishes `/optimized_path`, `/loop_status`, `/loop_markers`.
- **`camera_tools/`**, **`OrbbecSDK_ROS2/`** — Astra Pro Plus depth reader (Y11 2-byte LE) and
  the vendor camera driver (used by `orbbec_reconstruction`; **never modify its source**).
- **`Tools/`** — Jetson-side serial agent that runs ROS 2 actions from a PC serial assistant.

Sim:

- **`usv_localization/`** — optional GPS/EKF chain (`ekf.yaml`, `navsat.yaml`,
  `covariance_injector`), disabled by default.
- **`usv_perception/`** — offline Python camera perception: buoy detector (HSV + LiDAR range
  gating), cloud colorizer, water filter.
- **`usv_click_gazebo/`** — Qt/C++ Gazebo GUI plugin, `/gazebo/click/point` → `/goal_pose`.
- **`vrx/`** — 5 upstream packages: `vrx_gz`, `vrx_ros`, and `vrx_urdf/{wamv_description,
  wamv_gazebo,vrx_gazebo}`.
- `usv_navigation` extra nodes: `costmap_3d_markers` (lifts lethal local-costmap cells into
  3D boxes for RViz; visualization only), `clock_bridge_watchdog` (restarts the Gazebo→ROS
  `/clock` bridge if it stalls), `nav_data_logger` (fixed-cadence CSV of pose/goal/commanded vs
  achieved velocity/cross-track error/all cloud point counts — the MATLAB comparison input).
- **`local_planning_experiment.launch.py`** (in `usv_navigation`, but runs against the *real*
  L1/Point-LIO, no sim) — a deliberate path-only planner test: obstacle filtering +
  `planner_server` + RViz + point-click goal, with **no** controller, BT navigator, GPS, Gazebo
  or actuator bridge. It proves the LIO→costmap→planner chain while the vessel is stationary and
  is the safe way to exercise planning on the real boat. Runbook in
  `experiments/LOCAL_PLANNING_NO_GPS.md`.

## Experiments, data and reports

Not scratch directories — they are the project's evidence base and its only change history.

- `experiments/` — trial runners and offline analysis: `run_static_obstacle_trial.sh`,
  `run_dynamic_ab_trial.sh`, `run_static_plan_trial.sh`, `run_sudden_obstacle_trial.sh`,
  `compare_navigation_trials.py` (`static` / `dynamic` subcommands), `record_nav_path.py`,
  `nav_trial_analysis.py`, `compute_ekf_ab_metrics.py`, plus probe/measure scripts.
- `analysis/`, `report*/matlab/` — MATLAB plotting scripts.
- `data/`, `report*/data/` — raw CSVs. **Filename suffixes are load-bearing:** only `_valid`
  runs are usable for conclusions; everything else is retained for audit (disk exhaustion,
  bad `yaw_sign`, ROS param syntax errors, goal-coordinate contamination). Check the summary
  table's `validity` / `notes` columns before citing a number.
- `report/` LIO + obstacle-filter improvements → `report2/` EKF vs Point-LIO A/B →
  `report3/` current post-fix navigation results (`README.md` has the full experiment runbook,
  `USV_SYSTEM_TECHNICAL_DOCUMENTATION.md` the system write-up). `report4/` is the sudden-obstacle
  (injected mid-cruise) avoidance experiment. Its `CHANGES.md` records two bugs that are **already
  fixed** in the current configs — carry the lessons, not the numbers:
  - Nav2 `default_server_timeout` / `bt_loop_duration` are in **milliseconds**. `20` meant 20 ms;
    it is now `500`/`100`. A one-second server timeout is a config error.
  - Obstacle-injection coordinates must come from **Gazebo world truth**, not drifted LIO.
    LIO error here reached 4.7 m and *concealed* a near-collision (LIO said 6.7 m, truth 2.0 m).
    Any "collision?" / "how far?" judgement uses ground truth. Its `max_iterations` bump to
    300000 was **reverted** — latency measurements disproved the planner-hang hypothesis.
  Reports are written in Chinese; match that language when adding to them.
- `PROJECT_GUIDE.md` — the consolidated operator-facing guide (Chinese): how to run the boat,
  what every node does, and how to use the web monitor. This is the one to hand to a human;
  `CLAUDE.md` is the one for an agent.
- `USV_NAV_TECH_PLAN.md`, `MIGRATION_NOTES.md` — the navigation technical plan and the
  vrx_ws merge notes. `AGENTS.md` holds the repository style guide. Root
  `CHANGES_<date>_<topic>.md` files (e.g. `CHANGES_2026-09-08_waypoint_planning.md`) are the
  de-facto change log for real-boat work since git history is thin — write one when you make a
  non-trivial change to the real-boat stack, in Chinese, matching the existing ones. Several of
  them also record **review findings that turned out to be false** (a non-bug `kill 0`, a
  `TimeoutExpired` that *is* caught, an "exposed" rosbridge that already had auth) — worth
  reading before "fixing" something a reviewer flagged.

Prefer running a matching `experiments/` runner over inventing a new measurement path, so results
stay comparable with the recorded baselines.

**Verification standard on this project.** Self-consistent unit tests have twice proven
*green while wrong*: the MAVLink `MISSION_ITEM_INT`/`POSITION_TARGET_GLOBAL_INT` decoders were
built from the same wrong field table the tests used. What actually caught them was
**round-tripping against an existing encoder**, **driving a real `ros2 launch` through every
parameter combination**, and **diffing byte offsets against the authoritative common.xml**.
Match that bar: prefer executing the real node/launch and comparing against ground truth over
adding another unit test that agrees with the code.

## Environment constraints

**This machine has no internet.** Gazebo must resolve worlds/models locally. A
"Fuel world download failed" error means `GZ_SIM_RESOURCE_PATH` is wrong — rebuild the vrx
packages (the install hooks regenerate it) rather than patching env vars by hand. The old
`vrx_ws` had pre-migration absolute paths baked into its hooks, which is exactly this failure.
The same constraint is why `orbbec_reconstruction` cannot pip-install Open3D into the system
interpreter.

**GPU rendering must use the NVIDIA dGPU.** `sim.sh`, `view.sh` and `usv.sh` export
`__NV_PRIME_RENDER_OFFLOAD=1` and `__GLX_VENDOR_LIBRARY_NAME=nvidia`. On the iGPU, `gpu_lidar`
drops to ~3 Hz and RViz's costmap rendering hits a GLSL shader crash (black map/cloud).
`GZ_SIM_RESOURCE_PATH` and `GZ_GUI_PLUGIN_PATH` are set by the launch scripts, not by hand.

Writes to `~/.ros/log` may be denied in this environment; the scripts redirect launch logs to
`.usv_logs/` accordingly. Treat `build/`, `install/`, `log/`, `Log/`, `.usv_logs/`, `.usv_pids`,
`.manual_logs/`, `reconstruction_output/` and `.pytest_cache/` as generated output.

## Prerequisites

`ros-jazzy-pcl-ros`, `ros-jazzy-pcl-conversions`, `ros-jazzy-visualization-msgs`,
`libeigen3-dev`, `robot_localization`, `nmea_navsat_driver`, `livox_ros_driver2` (needed for its
custom messages even with Unitree LiDARs), and `unilidar_sdk` / `unilidar_sdk2` for L1 / L2.
For reconstruction: `ros-jazzy-rtabmap-ros`, `ros-jazzy-image-transport-plugins`,
`ros-jazzy-depth-image-proc` (available from the Jetson apt sources as rtabmap 0.23.7 /
depth-image-proc 5.0.13), plus the Orbbec udev rules installed from
`src/OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh`.

## Critical configuration notes

1. **IMU parameters are hardware-specific.** `satu_acc`, `satu_gyro`, `acc_norm` must match the
   physical IMU; wrong values break the ESKF. The VRX config sets saturation to 100.0 because a
   simulated IMU never saturates.
2. **Per-point timestamps are mandatory.** `Failed to find match for field 'time'` means the
   PointCloud2 lacks them and Point-LIO cannot run. `time_lag_imu_to_lidar` compensates clock
   offset (0.0 in sim — sensors share the Gazebo clock).
3. **`extrinsic_est_en: false`** whenever extrinsics are known; enable only for online calibration.
4. **`pcd_save_en: true`** accumulates scans to `PCD/scans.pcd` on graceful shutdown;
   `interval: -1` keeps everything in one file.
5. **MAVLink message layout is defined by field-size-descending order, not struct order.**
   Re-derive offsets from common.xml (`POSITION_TARGET_GLOBAL_INT`'s `type_mask` is at **48**,
   after nine floats) and keep `_CRC_EXTRA` entries — a missing/wrong CRC extra makes the parser
   silently drop the frame. MAVLink 2 truncates trailing zero bytes, so a short payload is legal
   and must be tolerated. **`source_system` is 200, not 255** — 255 is the conventional GCS
   identity and collides with Mission Planner on a shared link.
6. **The heartbeat check must validate identity and expire.** Lock to the first HEARTBEAT's
   sysid/compid, count foreign heartbeats, and drive `heartbeat_received` from
   `heartbeat_timeout_s` against `heartbeat_age_s` — a latched boolean keeps the web UI saying
   "online" after the FC is gone, hiding exactly the failure that matters. Download failures
   likewise must release the upload gate (`mission_download_max_polls`) instead of setting a
   permanent "completed" flag.
7. Put new parameters in the owning package's `config/`, new launch files in `launch/`, lowercase
   descriptive names (`navigation.launch.py`). Python is 4-space PEP 8 `snake_case`; C++ follows
   each package's existing standard and brace style.
