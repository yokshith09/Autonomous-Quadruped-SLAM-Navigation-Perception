# Architecture

How the navigation system is built and how data moves through it. Verified against the code on 2026-12-11
(`file:line` references are to that state). For the reasons behind the design, see `DECISIONS.md`; for weak spots,
`KNOWN_ISSUES.md`.

## 1. Process model

- **One Python process, one thread.** `main_agentic.py` connects to CoppeliaSim over the ZMQ remote API (TCP
  127.0.0.1:23000, `main_agentic.py:189-194`), puts the simulator in **stepped mode** and drives everything from one loop
  (`main_agentic.py:317-552`). Each loop iteration ends with `sim.step()`.
- **Control step = 0.05 s simulated (20 Hz).** Measured from `runs/20261115_001709/trajectory.csv` (t = 0.00, 0.05,
  0.10 ...). The step length is set in the scene file, not in code.
- No ROS, no GPU, no threads, no multiprocessing.

## 2. Scheduling: declared vs actual agent rates

Each agent is constructed with an `update_rate_hz` (`main_agentic.py:229-247`), but **`BaseAgent` and the bus do not
enforce it**. The main loop decides who runs by step count:

| Agent | Declared rate (constructor, shown in README/slides/report and `manifest.json`) | Actual call rule (`main_agentic.py`) | Actual rate at 0.05 s/step | Calls in the 1800 s final scene 1 run (`agents.csv`) |
|---|---|---|---|---|
| Perception | 10 Hz | every step (:353) | 20 Hz | 36 001 |
| SLAM | 10 Hz | every step (:378) | 20 Hz | 36 001 |
| Mapping | 10 Hz | every step (:386) | 20 Hz | 36 001 |
| Frontier | 1 Hz | `step_count % 10 == 0` (:401) | 2 Hz | 3 601 |
| Planning | 5 Hz | `step_count % 5 == 0` (:415) | 4 Hz | 7 201 |
| Locomotion | 20 Hz | every step (:423) | 20 Hz | 36 001 |
| Supervisor | 2 Hz | `step_count % 10 == 0` (:432) | 2 Hz | 3 601 |

Order inside one step: ground-truth sample (scoring) -> Perception -> SLAM -> Mapping -> (true-pose reference grid every
2nd step) -> Frontier -> Planning -> Locomotion -> Supervisor -> HUD/metrics. Every call goes through
`RunTelemetry.step()` (`evaluation/run_telemetry.py:188`), which times it and lets exceptions through.

## 3. Message bus (`agents/bus.py`)

- **Latest-value store plus synchronous callbacks**, not a queue (`bus.py:96-128`). `publish()` stores the message as the
  topic's latest value under a lock, then calls subscriber callbacks on the caller's thread. `get_latest(topic)` returns
  the last message; there is no history.
- Callback exceptions are caught and printed as `[MessageBus ERROR]` (`bus.py:117-119`).
- Message types: `PoseMsg, ScanMsg, ThumbMsg, RGBDMsg, GridMapMsg, FrontierTargetMsg, PathMsg, ActuationMsg,
  MissionEventMsg` (`bus.py:8-93`).

| Agent | Subscribes | Publishes |
|---|---|---|
| Perception | none (reads the simulator's Kinect) | `sensor/rgbd`, `sensor/scan` |
| SLAM | `sensor/scan`, `control/actuation`, `sensor/thumb`, `pose/ground_truth` (only with `--ground-truth-nav`) | `pose/slam`, `pose/state`, `mission/event` (loop closure) |
| Mapping | `sensor/scan`, `pose/state`, `control/actuation`, `mission/event` | `map/grid`, `mission/event` (objects) |
| Frontier | `pose/state`, `map/grid`, `mission/event` | `frontier/target`, `mission/event` |
| Planning | `frontier/target`, `pose/state`, `mission/event` | `plan/path`, `mission/event` |
| Locomotion | `plan/path`, `pose/state`, `sensor/scan` | `control/actuation` (joint targets, leg odometry, gyro increment), `mission/event` (`ROBOT_STUCK` ...) |
| Supervisor | `mission/event`, `pose/state`, `map/grid` | nothing (exports a report at shutdown) |

`main_agentic.py` itself publishes `pose/ground_truth` every step (:346) and `sensor/thumb` every 3rd step (:354-358).

## 4. Agents (`agents/`)

| Agent | Job | Uses | Key constants |
|---|---|---|---|
| `perception_agent.py` | Depth frame -> body-frame 3D points -> 2D scan; drop (floor-edge) detection ahead | `core/sensors.py` | scan band z 0.04-0.60 m (`SCAN_MAX_Z`), map/obstacle band up to 0.20 m (`OBSTACLE_MAX_Z`), self-mask radius 0.22 m, stride 4; median ~629 points per scan |
| `slam_agent.py` | Pose from leg odometry + gyro, corrected by ICP; gyro bias measured during stand-still (`CALIBRATE`), zero-velocity hold meanwhile | `core/slam.py` | `GYRO_SETTLE_S = 2.0` |
| `mapping_agent.py` | Log-odds grid from scan points at the SLAM pose; watershed room segmentation every 20 steps; doorways; obstacle blobs ("entities"); stuck places pinned as occupied | `core/grid.py`, SciPy | — |
| `frontier_agent.py` | Next goal: operator route waypoint, else frontier viewpoint (room sweep / global / nearest baseline); patrol; return to start | `core/planner.py`, `core/grid.py`, `spatial_memory.py`, Numba | `STANDOFF_M 0.50`, `ROUTE_REACHED_M 0.6`, `ROUTE_STALL_S 60`, `ROUTE_REQUIRED_STALL_S 300`, `DOOR_MAX_FAILS 2`, `REQUIRED_NARROW_M 2.0` |
| `planning_agent.py` | A* path + smoothing; switch to a new path only if <= 85 % as long | `core/planner.py` | `PATH_SWITCH_GAIN 0.85` |
| `locomotion_agent.py` | Pure pursuit on the path, turn in place, trot gait, stall watchdog (progress + hip load), recovery turn, tipped detection, stand-still for gyro calibration | `core/robot.py` | `LOOKAHEAD_M 0.40`, `STALL_LOAD_RATIO 0.015`, `RECOVERY_TURN_RAD 1.2`, `progress_timeout_s 15` |
| `supervisor_agent.py` | Knowledge graph (rooms, doorways, entities), episodic event log, mission report | `knowledge_graph.py`, `episodic_memory.py`, `spatial_memory.py` | `DOORWAY_MATCH_M 0.6` |

Support modules (all in use): `knowledge_graph.py` (Room/Doorway/Entity nodes, `CONNECTS_VIA`, `LEADS_TO`, `LOCATED_IN`),
`episodic_memory.py` (append-only timeline), `spatial_memory.py` (hash-grid place memory for retired frontiers, failed
doorways, patrol). `base.py` holds `BaseAgent` with `handle_error()` (count + traceback, no restart).

Frontier states: `INTRA_ROOM_SWEEP`, `INTER_ROOM_TRANSIT`, `GLOBAL_EXPLORATION`, `NEAREST_FRONTIER`, `MISSION_COMPLETE`.

## 5. Core algorithms (`core/`)

- **`robot.py`** — simulator interface for the robot. **6 joints**: `FrontJoint`, `BackJoint` (hips) and four leg joints
  (`robot.py:54-60`). Trot gait (`FREQ 6.5`, `HIP_AMP 0.48`). **Heading is set directly** with `setObjectOrientation`,
  rate-limited to 0.06 rad/step (`steer_heading`, `robot.py:129-143`, "simulation shortcut F23"). Leg odometry =
  calibrated gait-speed curve x per-scene `ODOM_SCALE` (no lateral term). Gyro = true yaw change + bias (±0.05 deg/s) +
  noise (0.10 deg/s), seeded `random.Random(0)` (`robot.py:78-102`). `contact()` is for scoring only.
- **`sensors.py`** — Kinect model: FOV 60 deg, depth 0.1-8 m, `f = (W/2)/tan(FOV/2)`, back-projection into the body frame.
- **`slam.py`** — 2D point-to-line ICP (25 iterations, 0.35 m correspondence, PCA normals) against a **submap of recent
  keyframes** (8 by default, 16 in the scene 2 profile; new keyframe every 0.5 m or 25 deg). Gates: max step 0.80 m /
  120 deg, RMSE 0.05, translation must agree with odometry, yaw disagreement <= 3 deg, degeneracy filter on. Optional
  Manhattan heading prior (gain 0.1, scene 1 only). Until a second keyframe exists ICP is scan-to-scan; standing there
  (no leg odometry, < 0.05 deg per update, for 1 s) holds the position (F84). **Loop closure** (`KeyframeLoopManager`):
  search radius 2.5 m, >= 12 s apart, correction gate 0.10 m + 0.03 m per metre walked, capped at 0.50 m, yaw <= 5 deg,
  then a **robust (DCS) pose-graph** solve. Optional checks (camera ORB, confirmation, map consistency, closure
  degeneracy) are **off by default**.
- **`grid.py`** — `BayesianOccupancyGrid`, 5 cm cells, log-odds (+0.85 / -0.4, clamp ±2), Numba ray-cast kernel with a
  Python fallback, frontier detection.
- **`planner.py`** — 8-connected A* with diagonal cost and corner-cut prevention; obstacles dilated by
  `CLEARANCE_CELLS = 4` (0.20 m); narrow mode 3 cells (0.15 m); soft wall cost from a distance transform; optional
  `allow_unknown` (optimistic planning, used only for route targets); line-of-sight smoothing.
- **`loop_verify.py`** — ORB + RANSAC inlier count on RGB thumbnails (used only with `--loop-camera-inliers > 0`).
- **`viz.py`** — OpenCV HUD (not used with `--headless`).

## 6. Scene profiles

`scene_profile()` (`main_agentic.py:51-63`) takes the **loaded .ttt file name**, lower-cases it, strips a trailing
`(n)`, and loads `config/scenes/<key>.json` if it exists; otherwise scene 1 defaults in code apply. There is no CLI flag.

| Setting | Scene 1 (`robot_working.ttt`, defaults) | Scene 2 (`SearchRescueScene (1).ttt` -> `searchrescuescene.json`) |
|---|---|---|
| Map window | ±5.5 m | ±8.25 m (`map_half_m`) |
| Leg odometry scale | 1.0 | 0.701 |
| Gyro stand-still calibration | none | 62 s |
| Manhattan prior / ICP yaw weight | 0.1 / 0.1 | 0 / 0 |
| Submap keyframes | 8 | 16 |
| Room sweep | on | off |
| Narrow gaps | off unless `--narrow-gaps` | on |
| Operator route | none | 71 waypoints, `route_required` [1, 2, 3, 4]; older routes kept as `route_v1_*`, `route_v2_*` |
| Return point | start pose | start pose (`return_point` not set) |
| Scoring truth | `evaluation/data/scene_truth.json` | `evaluation/data/scene_truth_searchrescuescene.json` (mesh) |

## 7. Mission lifecycle

1. Connect, stop any running simulation, patch the Kinect child scripts, find sensors and joints, load the profile.
2. Create the bus and seven agents, `initialize()` each, attach telemetry; mark a small area around the start as free.
3. Start stepped simulation. Scene 2: stand still for gyro calibration.
4. Loop (section 2) until `--max-time` (default 3000 s), `--max-steps`, simulator stopped, `q` in the HUD, or
   `--stop-on-complete`. Without that flag the run continues after exploration is complete (owner's rule) and only
   records `complete_at`. When no reachable frontier is left, `FrontierAgent._finish()` (`frontier_agent.py:332`) sends
   the robot to the return point (start pose unless the profile sets `return_point`; `return_home` defaults to true,
   `main_agentic.py:304-305`) and stops it there. Only with `return_home: false` does it patrol stale areas instead.
   Return to start was added in `c117bd5` (2026-11-15 13:08), after both final runs were recorded.
5. `finally` block: shut agents down, stop the simulator, save the recording, knowledge graph and timeline, telemetry,
   `truth_eval`, `REPORT.md`.

## 8. Ground-truth boundary

- Ground truth (true pose, contact, scene geometry) is read every step **for scoring and logging only**: ATE, the
  true-pose reference grid, collision count, `truth_eval`.
- It reaches navigation only with `--ground-truth-nav` (ablation), where SLAM publishes the true pose as `pose/state`
  (`slam_agent.py:141-146`).
- The **start pose** is read from the simulator and SLAM starts there (no global localisation).
- The gyro model is derived from the true yaw change plus bias and noise (a sensor model, not a leak).
- `evaluation/audit.py` checks statically that no ground truth reaches the estimator. Background: a ground-truth odometry
  leak was found and removed on 2026-10-11 (`DECISIONS.md`, D1).

## 9. Run outputs (`runs/<YYYYMMDD_HHMMSS>/`)

`manifest.json`, `metrics.json`, `agents.csv` (per agent: calls, errors, latency), `progress.csv`, `trajectory.csv`
(`t_s, gt_x/y/yaw, est_x/y/yaw`), `truth_eval.json`, `REPORT.md`, `map_overlay.png`, `artifacts/` (grid, knowledge
graph, timeline) and `recording.npz` (every scan, odometry step and gyro increment; **git-ignored**, local only). The loop
also overwrites `accuracy_results/` and `captured_matrices/` (both git-ignored).

## 10. Evaluation pipeline (`evaluation/`)

| Group | Scripts |
|---|---|
| Called by every run | `run_telemetry.py`, `accuracy_evaluator.py`, `truth_eval.py`, `report.py` |
| Replay and benchmarks (need a local `recording.npz`) | `slam_replay.py`, `ablate.py`, `baselines.py` (odometry, BreezySLAM), `cartographer_bench.py` (Docker, ROS 2 Humble), `noise_stage.py`, `tum_pioneer.py`, `exploration_compare.py`, `compare_runs.py`, `comparison.py`, `benchmarks.py` (published numbers only) |
| Checks | `audit.py`, `room_coverage.py`, `gait_bench.py` |
| Scene and route setup | `scene_truth.py`, `scene_truth_mesh.py`, `load_scene.py`, `floor_calibration.py`, `route_from_drawing.py` |
| One-off probes | `icp3d_probe.py` (needs `--record-3d`), `stall_probe.py` |
| Documents and figures | `phase2_report.py`, `phase2_diagrams.py`, `project_report.py`, `results_pdf.py`, `baseline_pdf.py`, `docx_export.py`, `make_figures.py`, `report_figures.py`, `report_figure_*.py`, `drawio_kit.py`, `pipeline_icons.py`, `scene_figure.py`, `coverage_plot.py` |

Replay reproduces a live run's SLAM to 0.01 cm, so SLAM changes are tested offline on recordings first.

## 11. Tests

`python -m pytest -q tests` -> **91 passed** (about 30 s, no simulator; one third-party anyio deprecation warning).
`test_agents.py` 61, `test_slam_accuracy.py` 13, `test_run_telemetry.py` 9, `test_compare_runs.py` 3,
`test_noise_stage.py` 3, `test_baselines.py` 2. Not covered: `main_agentic.py`, `core/robot.py` and the
simulator-dependent paths.
