# LIMO Pro: status, findings and next robot session (2026-12-12)

Branch `limo-ros2-robot`. Every number here comes from a run folder named next to it.

## 1. What happened on 2026-12-11 (checked against the run folders)

| Owner's understanding | Check | Evidence |
|---|---|---|
| We cloned our system onto the robot | Correct | every `manifest.json`: profile path `/home/agilex/agentic/...`, commit `5296f92` |
| We connected the robot to our PC and executed commands from the PC | Partly: the PC was only a terminal. Over ssh, every command, the agents, SLAM and planning ran **on the robot's computer**; the PC sent no data and did no computing | terminal log: `ssh agilex@172.17.80.120`, prompt `agilex@master` |
| All runs and data were saved on the robot | Correct, in `/home/agilex/agentic/runs/` | `[DONE] ... Results in /home/agilex/agentic/runs/...` |
| We collected all the generated data | 6 run folders copied; one is incomplete | `runs/limo_20261211_164529` holds only `manifest.json` (300 s run, ended without saving; now fixed: ssh close / kill saves like Ctrl+C) |

Runs: 2 without driving (`155543`, `160248`), 3 driving at 0.15 m/s stopped by Ctrl+C after 38, 68 and 108 s
(`161358`, `161534`, `161648`), 1 lost (`164529`). Sensors measured: `/scan` 10 Hz, 247 beams, **-110..110 deg (the rear
140 deg is blind)**; `/odom` 50 Hz; `/imu` 100 Hz. 0 agent errors. Safety stops (bumper rule refused forward motion)
23, 17 and 38 steps. The raw sensor streams were not recorded, so these runs cannot be replayed offline.

## 2. The questions

**Why idle for the first 10 s?** Gyro calibration: the gyro's bias is measured while the robot stands still
(`gyro_calibration_s` was 10). `trajectory.csv` shows state `CALIBRATE` until 10 s. Now 5 s, announced in the terminal;
the depth camera also measures its height and tilt from the floor in the same 5 s.

**Why was the chair not detected?** The logs do not show which run or where (no bump sensor is read, and no video), so
this is the explanation that fits the hardware, not a measured cause: the 2D lidar measures one horizontal plane at its
own height. Chair legs are 2-3 cm thick (a few beams at most, and a cell needs two hits to count as occupied), crossbars
and seat edges are above or below the plane, and the rear 140 deg is not measured at all, so a turn on the spot can swing
the rear into something never seen. The depth camera was not used.

**Fix (built):** the depth camera (`core/depth.py`) adds everything in front of the robot between 4 cm and 40 cm above
the floor to the map, in a camera layer that lidar rays cannot erase; the bumper stop and the obstacle envelope use it
too, so an obstacle stays known when it is too close for the camera. Tested on a mock robot with a 0.18 m box the lidar
cannot see: **camera off: 4 collisions** (`runs/mock_limo_20261212_000800_no_camera`); **camera on: 0 collisions in 2
runs** (`mock_limo_20261212_000330_camera_v1`, `_001103_camera`; the mock's collision count for `_000557_camera` was not
kept). The mock has perfect depth (no noise, no missing pixels), so this shows the method, not the real camera. Floor fit recovered the mock camera's
true 0.15 m / 10 deg as 0.152 m / 10.3 deg.

**Reliable return to start (built):**
1. Time kept back: the robot starts returning when the time left equals the trip home (distance at 60 % of the speed
   cap + 20 s), not when the clock runs out. Before, `--max-time` simply stopped the robot wherever it was.
2. Goal is a reachable cell within 0.5 m of the start (run `161534` stopped 0.41-0.46 m away and never finished).
3. If the start cannot be reached on the current map, it retraces its own driven path (earliest reachable breadcrumb).
   Unit test `test_return_retraces_breadcrumbs_when_start_is_cut_off`.

**Accurate obstacles and mapping:** lidar for walls and SLAM, camera for low and high obstacles; frames taken while
turning faster than 0.3 rad/s are skipped (they put walls 2-3 deg off, mock run `_000330_camera_v1`). Accuracy against
truth can only be measured on the mock (no ground truth on the robot); on the robot it needs a tape-measured room.

## 3. Live map, visited places, terminal output (built)

- `http://<robot-ip>:8080`: on the PC, and on the robot's own screen as `http://localhost:8080` (not yet tried on the
  robot's screen). Colours are printed under the map: unknown, free, lidar obstacle (red), camera obstacle (orange),
  frontier (cyan, still to explore), visited floor (pale green, within 0.5 m of the path), path driven, plan, start,
  robot outline at true size, 1 m scale bar.
- Visited places: breadcrumbs every 0.35 m with time (used for the return and for patrolling); visited area in m2.
  Across runs: not built (needs re-localising in a saved map; see section 5).
- Terminal every 5 s, each value from a named source: pose (SLAM estimate), driven (wheel odometry), mapped free area
  (map), visited area (map + path), nearest lidar return and nearest camera obstacle (distance and bearing from the
  robot centre), commanded speed, safety stops. The agents' own lines go to `agent_log.txt` with times; the terminal
  keeps decisions and warnings. Size-only "chair" labels are gone (now "obstacle", not printed).
- Photos: a colour image every 1 m driven, saved with its map pose (`snapshots/index.csv`): input for the model later.

## 4. Use case

**First look inside a room or floor before people enter** (the navigation half of the team's first-response pipeline):
the robot is put down at the door, explores within a time budget, maps walls and low obstacles, photographs what it
passes with the map position of each photo, and is back at the door before the time is up. The responder gets the map,
which parts were seen and which were not, where obstacles block the way, and the photo log for the detection model.
What matters in that job, and what was built for it: not hitting low things (camera layer), being back on time (time
kept back, retrace), and a record a person can check (every number traceable to a sensor; photos tied to the map).

## 5. Needs the robot (not verified by any test here)

1. Depth topic names and encoding on the LIMO (`/camera/depth/image_raw`, `/camera/depth/camera_info` assumed;
   `ros2 topic list | grep camera`), and that the floor fit succeeds on the real floor (terminal line `[CAMERA] floor
   plane fitted ...`).
2. Camera position `camera_x_m` 0.10 (estimate) and that the camera looks straight ahead (yaw not measured).
3. Load on the Jetson with depth on (`loop_ms_p95` in `summary.json`; was 37-50 ms without it).
4. A chair test: chair in the path, camera on, then off; count contacts by watching.
5. Return-on-time with a short `--max-time` (e.g. 120 s) in a large room.
6. Web page on the robot's own screen.
7. Record raw data for offline replay: `ros2 bag record /scan /odom /imu /camera/depth/image_raw
   /camera/depth/camera_info` in another terminal during a run.

Not built yet: memory across runs (re-localisation in a saved map), rear sensing (the rear 140 deg stays blind; turns on
the spot rely on the map remembering what was seen), use of the colour image for detection (the model's job).
