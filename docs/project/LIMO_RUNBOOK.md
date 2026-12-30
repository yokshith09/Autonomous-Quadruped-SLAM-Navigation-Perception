# LIMO Pro runbook: from first connection to an autonomous run

Branch `limo-ros2`. The program runs **on the robot** (Jetson Orin Nano): it reads the robot's own sensor topics
(`/scan`, `/odom`, `/imu`) and sends motion commands on `/cmd_vel`. Do the steps in order and send the output of each
step marked **[send]** back before moving on.

## 0. Safety first

- The lidar sees one horizontal plane at its own height. Anything lower (cables, low boxes, a step down) is invisible
  to the program. Clear the test area of low objects.
- The program refuses to drive forward when the lidar sees something within 12 cm of the front bumper, and stops the
  robot if `/scan` or `/odom` go quiet for 0.5 s. These are software stops; keep the hardware stop at hand.

- Test in a closed area (a room or a fenced corner, at least 3 x 3 m), nothing fragile, no stairs or drops (the lidar
  cannot see a floor edge).
- Put the LIMO in **four-wheel differential mode** (it must turn in place; Ackermann mode cannot).
- Keep the LIMO app or remote ready: it is the hardware stop. In the terminal, **Ctrl+C** stops the program and sends
  zero velocity.
- First autonomous runs: `--max-speed 0.15` (default cap 0.20 m/s; the robot can do 1 m/s).

## 1. Get a terminal on the robot

Any of: monitor + keyboard on the robot; the remote desktop described in the AgileX manual (section 1.10); or SSH from
your PC on the same Wi-Fi: `ssh agilex@<robot-ip>` (find the IP on the robot with `hostname -I`).
Every new terminal on the LIMO asks whether to load ROS 1 or ROS 2: **choose 2**.

## 2. Copy the code to the robot

Either (needs the branch on GitHub):
```
git clone -b limo-ros2 https://github.com/yokshith09/Autonomous-Quadruped-SLAM-Navigation-Perception.git ~/agentic
```
or copy the repository folder from your PC (USB stick, or `scp -r` over Wi-Fi) to `~/agentic` and check out
`limo-ros2` there.

## 3. Install the Python packages (once)

Shortcut for steps 3 and 5: start the drivers (step 4), then run `bash limo_setup.sh` and send its whole output.

```
cd ~/agentic
python3 --version                       # expect 3.8.x
python3 -m pip --version || sudo apt install -y python3-pip
python3 -m pip install --target ~/agentic_site -r requirements-foxy.txt
echo 'export PYTHONPATH=~/agentic_site:$PYTHONPATH' >> ~/.bashrc && source ~/.bashrc
python3 -c "import numpy, scipy, numba, cv2, rclpy; print(numpy.__version__, scipy.__version__, numba.__version__)"
python3 -m pytest -q tests              # optional (needs pytest); expect 99 passed
```
`--target` keeps these packages out of the system Python, so the robot's own ROS tools are not affected.
**[send]** the output of the `python3 -c ...` line.

## 4. Start the robot's drivers (terminal 1)

```
ros2 launch limo_bringup limo_start.launch.py
```
This starts the chassis (`/odom`, `/imu`, `/cmd_vel`) and the lidar (`/scan`). Leave it running. It does not start by
itself after boot (16 Dec): without it `--check` says "No data on: scan, odom, imu".

## 5. Check the sensors (terminal 2)

```
cd ~/agentic
ros2 topic list
python3 ros2_main.py --check
```
Expected: `/scan` about 6-12 Hz with a few hundred usable points, `/odom` and `/imu` at tens of Hz, "upright 1.00".
**Direction check:** hold a box about 0.5 m straight in front of the robot and run `--check` again: "Nearest return
straight ahead" must drop to about 0.5. If the box shows up only when it is behind or beside the robot, the lidar is
mounted rotated: re-run with `--lidar-yaw-offset-deg 180` (or 90 / -90) until it is right, and use that value in every
later command. **Self-hit check:** with nothing within 0.5 m of the robot, "Nearest return in any direction" must be
the nearest wall. If it is under 0.25 m, the lidar is seeing part of the robot: add `--self-mask-m` with a value a
little above it to every command. **[send]** the `ros2 topic list` and both `--check` outputs.

## 6. Map without driving (robot moved by you)

```
python3 ros2_main.py --no-drive --max-time 180
```
The program never publishes `/cmd_vel` in this mode. Drive the robot slowly round the area with the LIMO app or
keyboard teleop (`ros2 launch limo_bringup limon_teletop_keyboard.launch.py` in a third terminal). The status line every
5 s shows the estimated pose; it should follow what the robot does. Results: `runs/limo_<time>/` (`map.png`,
`trajectory.csv`, `summary.json`). **[send]** `summary.json` and `map.png`.

## 7. First autonomous run

Start the camera first (another terminal): `ros2 launch orbbec_camera dabai.launch.py enable_ir:=false`. The package
is `orbbec_camera`, not `astra_camera`. `enable_ir:=false` is needed: with the IR stream on, the colour stream sends no
frames over the robot's USB 2.0 port. The `[ERROR] Failed to set 2035` line is harmless. Without depth images
the program does not start (21 Dec 2026); `--allow-no-camera` overrides that, only for a floor without low obstacles.

```
python3 ros2_main.py --max-speed 0.15 --max-time 300 --record
```
The robot stands still for 5 s (gyro calibration), then explores, then drives back to where it started and stops.
Watch it; Ctrl+C or the app stops it. `--record` also saves the raw lidar, odometry and IMU (`runs/<id>/bag/`, with
`ros2 bag record`) so a problem can be replayed on the PC.

**What it says:** `[START]` = it first drives a short way straight, because the lidar cannot see beside its rear;
`[COVERAGE] entering the room at (x, y)` / `room entered` = rooms come first, nearest first, driven to their middle,
then explored (`in the room: target ...`);
`given up for now` = the way in was closed on the map or it made no progress (it tries again after 60 s);
`[RETURN]` = time to go home. `summary.json` has `waits_for_people`.

**If it gets stuck:** after 0.6 s of refused motion it prints `[MANOEUVRE]` with the moves it will make (turn / drive,
also backwards). `[BUMP]` means it pushed against something without moving and now backs away. Only after 10 s without
progress the older ladder follows (`[RECOVERY]`: forget nearby marks, turn once round, go back along the path).
`summary.json` has `longest_stall_s`, `manoeuvres`, `manoeuvres_failed`, `bumps` and `covered_m2`.

**Robot screen:** in another terminal on the robot, `DISPLAY=:0 xdg-open http://localhost:8080` opens the live page on
the robot's own screen (a Firefox `glxtest` warning is harmless).

**Live map and camera:** while the program runs, open `http://<robot-ip>:8080` in a browser on the PC (same Wi-Fi; the
robot IP is the one used for ssh). Map and camera picture are side by side (stacked on a narrow screen). The map shows the room layout: black = wall or obstacle
(lidar and camera together), white = seen floor, green = explored floor, grey = not seen, blue = path driven, orange =
plan and target, red = robot, S = start. Below it the status line and the camera image. The next picture is loaded only
when the last one has arrived. `--view-port 0` turns the page off, `--camera-topic ''` the camera.

The terminal shows `mapped .. m2`: the floor area seen as free. The `explored %` of older runs was that area as a share
of the whole 16 x 16 m map window, not of the room, so 25 % was about 64 m2. It keeps rising while the robot stands
still because the lidar keeps filling in cells it sees far away. **[send]** `summary.json`, `map.png` and the terminal output.

**After a sensor was moved or replaced:** the program needs the exact place and direction of the lidar and the camera.
Record two runs with `--record`, copy them to the PC and run `python -m evaluation.limo_mount runs/<id1> runs/<id2>`; put
the result into `core/limo.py` (`LIDAR_MOUNT`) and `config/scenes/limo.json` (`camera_x_m`, `camera_y_m`,
`camera_yaw_deg`). A wrong lidar direction of 10 degrees was enough to close all room doors on the map.

**Terminal reacts slowly over ssh:** during a run, look at the processor load with `uptime` and `top` on the robot and at
the Wi-Fi with `ping <robot-ip>` on the PC. Close the live page on all but one screen.

**All rooms:** the robot explores one room at a time before it goes on. Five minutes at 0.15 m/s are not enough
for every room of the lab; for all rooms and the way back use, for example,
`python3 ros2_main.py --max-speed 0.25 --max-time 600 --record`. `[COVERAGE] room explored after .. s` tells why it
left a room (covered, time share used, or a hall).

## 8. Longer runs

Raise `--max-time` (e.g. 600) and `--max-speed` (at most 0.20 at first) once step 7 is clean. For a larger area raise
`map_half_m` in `config/scenes/limo.json`. To record raw data for offline replay: `ros2 bag record /scan /odom /imu
/cmd_vel` in another terminal.

## What each result file holds

| File | Content |
|---|---|
| `summary.json` | end reason, duration, loop time p50/p95, overruns, agent errors, returned to start, final pose, loop closures |
| `trajectory.csv` | estimated pose and raw wheel-odometry pose per control step |
| `map.png`, `occupancy_log_odds.npy` | the map |
| `maps/<t>.npz` | the map and the camera marks every 60 s (float16): what the robot knew when it chose a target |
| `knowledge_graph.json`, `mission_timeline.md` | rooms, doorways, events |
| `manifest.json`, `uncommitted.diff` | exact code (commit + any local changes), arguments, profile |

## If something goes wrong

| Symptom | Likely cause / fix |
|---|---|
| `[ERROR] No data on: scan` | Bring-up not running, or the terminals use different `ROS_DOMAIN_ID`; check `ros2 topic list` in terminal 2 |
| `[SAFETY] sensor data stale` | Lidar or chassis driver stopped; robot is held still; restart terminal 1 |
| Robot turns the wrong way or drives off | Stop it. Check the motion mode (differential), then the `--check` direction test |
| Map smeared or doubled | Wheels slipping, or the lidar offset is wrong; repeat step 6 slowly |
| `ModuleNotFoundError` | `PYTHONPATH` not set in this terminal: `export PYTHONPATH=~/agentic_site:$PYTHONPATH` |
