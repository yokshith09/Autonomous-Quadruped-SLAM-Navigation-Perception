# Porting the system to the AgileX LIMO Pro (ROS 2 Foxy)

Branch: `limo-ros2` (created 2026-12-11 from `improve/exploration` at `6a0f15e`). All robot work happens here; the
simulation work on `improve/exploration` and `main` stays untouched. Status (2026-12-11): **implemented and rehearsed
against a mock LIMO over real ROS 2 Foxy; not yet run on the robot.** Steps to run it: `LIMO_RUNBOOK.md`.

## 1. The target robot (verified)

Sources: AgileX `limo_pro_doc` (`Limo Pro Ros2 Foxy user manual(EN).md`, repo updated 2026-08-20) and the driver code in
`agilexrobotics/limo_ros2` branch `foxy` (`limo_base/src/limo_driver.cpp`, `limo_bringup/launch/*`).

| Item | LIMO Pro | Our simulated robot |
|---|---|---|
| Body | Wheeled, 322 x 220 x 251 mm, 4.8 kg, max 1 m/s; modes: four-wheel differential, Ackermann, track, Mecanum | Quadruped, 6 joints, trot gait, ~0.09 m/s |
| Computer | **NVIDIA Jetson Orin Nano** (6-core Cortex-A78AE, 8 GB, 1024-core GPU) — not the older Jetson Nano | Laptop CPU |
| OS / ROS | Ubuntu 20.04, ROS 2 Foxy (ROS 1 also installed; each terminal asks which to use) | Windows, no ROS |
| Python | 3.8 (Ubuntu 20.04 system Python; `rclpy` for Foxy is built for it) | 3.12 |
| 2D lidar | EAI YDLIDAR **T-mini Pro, 360 deg** -> `/scan` (`sensor_msgs/LaserScan`, frame `laser_frame`, static TF `base_link -> laser_frame` at z 0.02 m) | none |
| Depth camera | ORBBEC **Dabai**, depth 0.3-3 m, FOV 67.9 x 45.3 deg, 640x400 @ 30 fps (`ros2 launch astra_camera dabai.launch.py` or `orbbec_camera`) | Kinect, 60 deg, 0.1-8 m |
| IMU | HI226 -> `/imu` (`sensor_msgs/Imu`, frame `imu_link`) | synthetic gyro |
| Wheel odometry | `/odom` (`nav_msgs/Odometry`, `odom -> base_link`; TF only if `pub_odom_tf`) | gait-speed curve |
| Motion command | `/cmd_vel` (`geometry_msgs/Twist`) | joint targets + heading set directly |
| Bring-up | `ros2 launch limo_bringup limo_start.launch.py` (chassis + lidar) | `main_agentic.py` starts the simulator |
| Remote control | Mobile app (Bluetooth), keyboard teleop launch, remote desktop | none |

Still to confirm **on the robot** (`ros2 topic list`, `ros2 topic info`, `ros2 run tf2_tools view_frames`): the Dabai
depth and `camera_info` topic names, the `base_link -> camera` transform, and which motion mode the robot is set to.

## 2. Python and ROS 2 compatibility (verified 2026-12-11)

- **`rclpy` is the library.** On Foxy it exists only for the system Python 3.8 (`/opt/ros/foxy/lib/python3.8/...`). Our
  program must therefore run on Python 3.8, not 3.12.
- **Our runtime code is Python 3.8 compatible.** `main_agentic.py`, `agents/*.py`, `core/*.py` and the telemetry/replay
  modules parse under the 3.8 grammar, with no 3.9+ annotations.
- **Dependencies need 3.8 versions:** `numpy 1.24.4`, `numba 0.58.1` (+ `llvmlite 0.41.1`), `scipy 1.10.1`,
  `opencv-python 4.10.0.84`. Every one has a **Python 3.8 ARM64 (aarch64) wheel** on PyPI, so they install on the Orin
  Nano with pip. Pinned in `requirements-foxy.txt`.
- **Tests under Python 3.8 with those pins: 89 of 91 pass.** The two failures (`test_compiled_raycast_matches_python`,
  `test_compiled_wavefront_matches_python`) compare the Numba kernels with their pure-Python fallbacks. The **compiled
  kernels give bit-identical maps on 3.8 and 3.12**; only the Python fallback differs under NumPy 1.24 (831 of 14 641
  cells, by one free-space step), most likely NumPy 1.x vs 2.x type promotion. With Numba installed the robot uses the
  compiled path, so behaviour matches the simulator; the fallback should still be fixed (task L10).
- Your PC's Foxy setup (WSL distro `Ubuntu-20.04-ROS2-Foxy`): Ubuntu 20.04.3, Python 3.8.10, `rclpy` imports;
  `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `tf2_ros` present; **missing**: pip, scipy, OpenCV, Numba, `cv_bridge`;
  NumPy is 1.17.4 (too old).

## 3. What changes and what stays

The simulator is touched in only three files: `core/robot.py` (43 simulator calls), `core/sensors.py` (11),
`main_agentic.py` (26), plus two calls in `locomotion_agent.py`. The bus, SLAM, mapping, frontier, planning,
supervisor, knowledge graph and evaluation code do not call the simulator.

| Part | Change | Size |
|---|---|---|
| `agents/`, `core/slam.py`, `core/grid.py`, `core/planner.py`, bus, supervisor | **Unchanged** (parameters may need a robot profile) | — |
| New `ros2_main.py` (entry point) | `rclpy` node: subscribes `/scan`, `/odom`, `/imu` (and depth if used), publishes `/cmd_vel`; a 20 Hz ROS timer steps the agents in the same order as `main_agentic.py`; time from the ROS clock; records the same `recording.npz` and run folder | New, medium |
| `core/robot.py` -> new `core/limo.py` | Odometry delta from `/odom`, yaw rate from `/imu`, `cmd_vel(v, w)`; no gait, no joints, no `setObjectOrientation` | New, small |
| `locomotion_agent.py` | Output linear/angular velocity instead of gait + direct heading; turn in place with `angular.z` (differential mode). Stall detection by odometry progress (no hip torque on wheels); the recovery logic stays | Medium |
| `perception_agent.py` | **Option A (recommended first):** use `/scan` from the 360 deg lidar as `sensor/scan`. **Option B:** keep the depth pipeline on Dabai depth images (intrinsics from `camera_info`, extrinsics from TF, range 0.3-3 m). Height bands (tables) need option B or both | Small (A) / medium (B) |
| Scene profile | New `config/scenes/limo_<place>.json` (map size, no gyro stand-still if IMU bias is low, Manhattan prior only indoors, odometry scale 1.0) | Small |
| Safety | Speed cap (e.g. 0.3 m/s at first), zero `/cmd_vel` on exit and on any exception, stop if `/scan` or `/odom` go stale, keep the LIMO app/remote as the hardware stop | Small, **required** |
| Evaluation | No ground truth on a real robot: ATE needs an external reference (motion capture, surveyed marks) or return-to-start error; map scored against a measured floor plan. `evaluation/tum_pioneer.py` already converts ROS bags with `rosbags`, so a recorded `ros2 bag` can be replayed offline with the same tools | Medium |

Things that get simpler: the heading shortcut and the hand-tuned gait odometry disappear (real wheels, real IMU).
Things that get harder: real sensor noise, no ground truth, real-time limits (no stepped simulator), and the Orin Nano is
slower per core than the laptop (our p95 step was already 140-160 ms there; must be measured on the robot).

## 4. Ways to run it

| Way | How | Pros | Cons |
|---|---|---|---|
| **1. On the robot (recommended)** | Copy the branch to the Orin Nano, `pip install -r requirements-foxy.txt`, `ros2 launch limo_bringup limo_start.launch.py`, then `python3 ros2_main.py` | No network delay; works without Wi-Fi; the target the course plan names | Must check pip on the robot and CPU headroom |
| 2. On the PC over Wi-Fi | Same `ROS_DOMAIN_ID` on robot and PC, PC runs `ros2_main.py` | Easier debugging, PC is faster | Wi-Fi latency and dropouts in the control loop; ROS 2 discovery from **WSL2 is unreliable** (NAT, multicast) and needs extra network setup |
| 3. Native ROS 2 package (`ament_python`) | Wrap `ros2_main.py` as a package with a launch file | `ros2 launch` integration | More boilerplate; only worth it once way 1 works |
| Not recommended | Replace our stack with LIMO's own Nav2/Cartographer demos | — | Then it is not our system |

## 5. Does it need pending tasks first?

| Pending task (`TASKS.md`) | Needed before the robot port? |
|---|---|
| T14 Supervisor `try/except` | **Yes, with the safety stop.** On a real robot an unhandled exception must stop the motors; wrap all agent steps and send zero velocity |
| T12 pin code for results | Yes for any result you report: record the commit and diff in every robot run |
| T13 declared vs actual agent rates | Yes, measure on the Orin Nano; the real-time budget matters on hardware |
| T26 re-verify measurement tools | Partly: telemetry and replay are reused; ATE/`truth_eval` need a real-world reference instead |
| T20 flaky timing test | No (but run the 3.8 test suite on the robot) |
| T1-T7 slide/report corrections, T10/T25 scene 2, T27 benchmarks redo, T24 simulator target | No, independent |
| T17 leg-driven turning | No longer relevant (wheels) |
| T28 remote control | Partly answered: the LIMO already has app and keyboard teleoperation; our system could also accept goals on a ROS topic later |

New prerequisites (not in `TASKS.md` before): robot topic and TF check, pip and the pinned packages on the robot, a safe
test area, a real-world reference for accuracy, and a choice of sensor (lidar, depth, or both).

## 6. Task list for this branch

| # | Task | Depends on |
|---|---|---|
| L1 | On the robot: `ros2 topic list`, `ros2 topic hz /scan /odom /imu`, camera topics, `view_frames`; note motion mode | robot access |
| L2 | Install `requirements-foxy.txt` on the robot (and pip if missing); run `python3 -m pytest -q tests` there | L1 |
| L3 | `core/limo.py` + `ros2_main.py` skeleton: read topics, publish zero `/cmd_vel`, log rates; no motion | L1 |
| L4 | Safety layer: speed cap, stale-sensor stop, zero velocity on exit/exception (includes T14) | L3 |
| L5 | Perception option A (`/scan`) -> SLAM + mapping with the robot pushed by hand or teleoperated; record a bag | L3 |
| L6 | Locomotion to `/cmd_vel`, stall by odometry progress; first autonomous run in a small closed area | L4, L5 |
| L7 | Robot profile `config/scenes/limo_*.json` | L5 |
| L8 | Evaluation without ground truth: return-to-start error, measured floor plan, bag -> recording replay | L5 |
| L9 | Optional: perception option B (Dabai depth), compare with A on the same bag | L5 |
| L10 | Fix the pure-Python fallbacks for NumPy 1.24 so the two equivalence tests pass on 3.8 | — |
| L11 | Measure loop time on the Orin Nano (T13) | L6 |

## 7. Implementation status (2026-12-11)

| Part | File | State |
|---|---|---|
| ROS 2 interface (`/scan`, `/odom`, `/imu` in, `/cmd_vel` out) | `core/limo.py` (`make_io`, `LimoRobot`) | Done. Drop-in for `LizardRobot`; speed cap 0.20 m/s (`--max-speed`), turn cap 0.8 rad/s; forward motion refused when anything is within 12 cm of the front bumper |
| Lidar perception (option A) | `agents/lidar_perception_agent.py` | Done. Same `ScanMsg` as the camera agent; SLAM and mapping step only on a new scan |
| Entry point | `ros2_main.py` | Done. `--check`, `--no-drive`, autonomous mode; 20 Hz loop; stops on stale sensors (0.5 s), Ctrl+C or any exit; every agent step contained; results in `runs/limo_<time>/` with commit + uncommitted diff |
| Robot profile | `config/scenes/limo.json` | Starting values: clearance 0.30 m, **Manhattan prior off** (it pulled heading 17 deg wrong when walls were not aligned with the start heading), gyro stand-still 10 s, map +-8 m |
| Locomotion | `agents/locomotion_agent.py` | One change: orientation through `robot.orientation()` (simulator path unchanged) |
| Mapping | `agents/mapping_agent.py` | `ray_sample_rate` attribute (24 as before; 1 for the lidar) |
| Python 3.8 / NumPy 1.24 | `core/grid.py`, `agents/frontier_agent.py` | Python fallbacks use float32 steps, so they match the compiled kernels on NumPy 1.x (L10 done) |
| Rehearsal tool | `evaluation/limo_mock.py` | Mock LIMO for ROS 2 Foxy: 7 x 4 m two-room floor, 360 deg scan, odometry, IMU with gyro bias, collision check with the LIMO's 0.195 m half-diagonal |
| Install list | `requirements-foxy.txt` | numpy 1.24.4, numba 0.58.1, scipy 1.10.1, opencv-python-headless 4.10.0.84 (all have Python 3.8 ARM64 wheels) |

**Verification (2026-12-11):**
- Tests: 99 passed on Python 3.12 and 3.8 (NumPy 1.24.4, Numba 0.58.1, SciPy 1.10.1).
- ROS 2 rehearsal in the PC's `Ubuntu-20.04-ROS2-Foxy` WSL (real `rclpy`, mock robot): `--check` reads all three topics.
  Three autonomous missions on the final code: all explored both rooms through the doorway and returned to the start
  (stopping 0.29-0.34 m from it, the 0.40 m return radius); **0 collisions, 0 agent errors**; position error against
  the mock's true path 3.2 / 3.9 / 6.8 cm RMSE (max 16.8 cm); loop p50 about 4 ms, p95 about 32 ms. Cutting the sensor
  feed mid-run stopped the robot and paused the agents. Runs kept as `runs/mock_limo_*` (with `mock_truth.csv`).
- Found and fixed during rehearsal: heading pulled 17 deg by the Manhattan prior (map sealed the doorway, return path
  unreachable, robot idle for 95 s); the robot grazed a box corner with the quadruped's 0.20 m clearance.

**Not verified yet (needs the robot):** real topic names and rates, lidar direction and mounting offset, self-hits,
real wheel slip and IMU bias, Orin Nano loop time, behaviour near low obstacles. The mock has no physics (no slip).

**Known limits of this version:** lidar only (Dabai depth not used yet, L9); obstacles below the lidar plane are not
seen; if the way back to the start becomes unreachable the robot waits in place (no fallback goal) until `--max-time`.