# Handoff to Antigravity: LIMO Pro real-robot exploration (from 18 Dec 2026)

Antigravity owns the work from here: plan, code, test, run the mock, analyse robot runs, document. The owner runs the
real robot and sends the terminal output and run folders. Read this file fully before the first change.

> **Superseded on 21 Dec 2026:** the owner moved the work back to Claude. Sections 4-6 describe the state before
> `docs/results/limo_rebuild_2026-12-21.md`; sections 7 and 8 (robot test protocol, presentation) are still valid.

## 1. Context (read these first)

| File | Why |
|---|---|
| `CLAUDE.md` | Repo rules (branch, commits, ground truth, numbers) - they apply to you |
| `docs/project/ARCHITECTURE.md` | Agents, bus, loop. LIMO entry point is `ros2_main.py` |
| `docs/project/PROGRESS.md` | Entries of 16-17 Dec: every batch, its evidence and robot results |
| `docs/research/01-05_*.md` | Research on the robot problems (16 Dec), with verified arXiv IDs |
| `docs/results/limo_robot_runs_2026-12-16.md` | First robot run table |

Robot: AgileX LIMO Pro, ROS 2 Foxy, Jetson, Python 3.8. 220 deg lidar (rear 140 deg blind), wheel odometry, IMU,
Orbbec DaBai depth camera. Body 322 x 220 mm (half-width 0.11 m); turning on the spot sweeps a 0.195 m radius.
Code on the robot: `~/agentic` (git pull of branch `limo-ros2-robot`). Branch for all work: `limo-ros2-robot`.

Key files: `ros2_main.py` (20 Hz loop, profile, recovery, LOOK_AND_GO escape, summary.json), `core/limo.py` (cmd_vel
safety: bumper stop, turn sweep check, edging, reverse, free_distances/pick_escape_bearing), `core/depth.py` (camera
floor fit, CameraLayer marks), `core/planner.py` (A*, clearance margins), `agents/frontier_agent.py` (target choice,
geodesic field, patrol, return home), `core/recovery.py` (clear/spin/return ladder), `config/scenes/limo.json`
(profile), `evaluation/limo_mock.py` (mock robot), `tests/test_limo.py`.

## 2. Owner's requirements (acceptance target)

Runs are 5 minutes: `--max-time 300`.
1. Never stall: longest stall under 10 s; no left-right rocking in place.
2. Passes through doorways (measured 65, 75, 95 cm) into the next rooms.
3. Covers the maximum area, and only then returns to the start; ends at the start.
4. Drives straight while the way is free; when an obstacle appears, turns left or right toward the more open side.
5. No unnecessary U-turns or full rotations.
6. Safety margin as narrow as safely possible; zero touches.

## 3. Hard rules

- Owner is the sole author: never add Claude/Anthropic/Gemini/AI co-author or "Generated with" lines. Use the
  existing git identity. Push only `limo-ros2-robot`; never touch `main`.
- Simulator truth only for scoring; LIMO has no truth: never invent it.
- Every number in docs or commit messages comes from a run folder, a mock log or a test. One run is one sample.
- Simulator path (`main_agentic.py`) must not change behaviour: new behaviour is off by default and switched on in
  `ros2_main.py` / `config/scenes/limo.json`.
- ASCII console output. Python 3.8 syntax on the robot (no `match`, no `X | Y` types).
- Before each commit: `python -m pytest -q tests` all pass (one timing test, `test_run_telemetry`, can flake: rerun it
  alone), and the mock suite (section 6.1) shows no regression.
- One problem per batch. Each batch: PROGRESS.md entry (problem, evidence, fix, test and mock numbers), and update
  `docs/project/KNOWN_ISSUES.md` / `TASKS.md` when a problem opens or closes.
- Robot safety: speed cap 0.15 m/s; bumper checks in `core/limo.py` must stay in every motion path.

## 4. Open problems (state on 17 Dec, commit d6a0ccd)

Fixed and confirmed on the robot (do not reopen without evidence): early finish, frontier/A* corner disagreement,
recovery return latch, freeze at a wall, freeze beside a table edge, missing log lines. Last robot run 162046:
0 recoveries, longest stall 8.7 s, 18 m driven, 12.1 m2 visited, 70.7 m2 mapped, no touches.

### O1. Doorways are closed on the map (highest priority)
- Symptom: runs 151544, 152808, 154803, 155602, 162046: the robot drives up to a 65-95 cm door, logs "N frontiers
  left, none reachable" and turns back. Never enters the next room.
- Evidence: `python -m evaluation.limo_reach runs/limo_20261217_151544`: frontier cells reachable 0/1583 at 30 and
  25 cm, 4 at 20 cm, 7 at 15 cm. With `--no-camera`: 753 at 15 cm. The map shows door edges doubled/thick (lidar line
  + camera line 5-15 cm beside it). Arithmetic: 60 cm real gap -> ~30-45 cm on the map (5 cm cells, pose error,
  camera marks); the planner needs ~2 x margin + 5 cm.
- Tried: margin 0.25 -> 0.20 m (not enough); 0.15 m everywhere (mock clutter: 12 touches on a chair leg - rejected);
  skip depth frames while turning > 0.35 rad/s (helped, not enough).
- Candidate fixes (try in this order, measure each with limo_reach on the saved maps first):
  a. Graded cost instead of one hard margin (Nav2 inflation layer idea; layered costmaps, Lu et al. 2014): lethal only
     within body half-width + ~0.05 m (~0.16 m); cost decays to 0 at 0.30 m; A* and the frontier geodesic field use
     the SAME cost (they must agree: corner-cut bug P2 came from disagreement).
  b. Two footprints: travel checks the real rectangle; the 0.21 m sweep circle only where the plan turns on the spot
     (SCAN-Planner arXiv 2606.19555: body-shape-aware checking).
  c. Thinner walls: a cell counts as wall only after repeated hits; camera marks only where the lidar has no wall
     within ~0.10 m (the camera is for low obstacles the lidar misses, not to thicken walls).
  d. Project depth frames with the pose at the image timestamp instead of skipping turning frames.
- Validate: (1) limo_reach on 151544/154803/162046 maps: frontiers beyond doors reachable at the new rule;
  (2) mock: add a `--doors` scenario to `evaluation/limo_mock.py` (two rooms joined by 0.65 m and 0.75 m gaps) -
  must pass through both, 0 touches; mock clutter stays at 0-3 touches (person path) over 3 runs;
  (3) robot: trajectory crosses each door, owner confirms, 0 touches.

### O2. "Home" is declared by the robot's own estimate (P7)
- Symptom: home declared within 0.5 m of its estimate; estimate is 0.5-1.0 m wrong (16 Dec: odometry 0.78-1.0 m,
  eye ~1 m). Run 142717: estimate (0.01, -0.48) vs odometry (-0.39, 0.57).
- Fix: "recognise the start": store the lidar scan at t=0 (after calibration); near home, scan-match the live scan
  to it (PL-ICP, Censi 2008, or correlative, Olson 2009); declare home only on a good match (low RMSE, enough
  inliers), and correct the pose from the match; otherwise keep approaching / searching.
- Validate: owner puts tape X at the start and measures final distance. Pass: <= 0.30 m in 3 of 3 runs.
  Log the match RMSE and correction in summary.json.

### O3. Return timing vs maximum area
- Rule now: return when t > max_time - (15 + 1.25 x straight distance / 0.15). It ignores the real path length.
- Fix: use the geodesic distance home (frontier field) for the reserve, and per-target feasibility: choose a target
  only if (go there + way home) fits in the time left (FIG-OP arXiv 2203.06316, budget-aware exploration).
- Validate: summary `return_started_s`, time left on arrival (target 5-30 s of 300), mapped area vs no-return run
  from the same start (should be >= 85 % of it).

### O4. Unnecessary rotations, U-turns, left-right rocking
- Fixed partly: batch 6 (turn cost 4 m, far penalty), batch 7 (LOOK_AND_GO). Still seen in 155602 before batch 7.
- Fix ideas: hysteresis on target switching (new target must beat the committed one by a margin), steering
  hysteresis, VFH+ style sector choice already exists (`pick_escape_bearing`) - reuse it for normal obstacle
  avoidance, not only escapes.
- Metrics (add to summary.json, computed from trajectory.csv / commands):
  `turn_reversals` (sign changes of w with |w| > 0.3 within 3 s), `uturns` (heading change > 150 deg within 6 s
  outside LOOK_AND_GO), `rotation_per_m` (total |yaw change| in rad / metres driven).
- Validate: robot runs show turn_reversals and uturns down vs 162046 baseline; owner sees no rocking.

### O5. Slow control loop
- loop p95 170-260 ms on the robot (budget 50 ms); mock ~25-30 ms. `summary.json` now has `agent_ms_p95` per agent
  (runs after 26351a1) - read it first to find the cost.
- Fix ideas: run SLAM / depth / map rendering / snapshots in a worker thread or at lower rate; throttle the live
  view; avoid recomputing the geodesic field every frontier step.
- Validate: robot loop_ms_p95 < 80 ms, loop_overruns < 20 % of steps; no change in mock results.

### O6. Moving people
- Mock clutter (walking person) gives 0-6 touches depending on timing; most at v = 0 (person walks into robot).
- Fix ideas: stop and wait when something moves in front; short TTL for camera marks of moving things.
- Validate: mock clutter 0 touches in 3 of 3 runs; robot test with a person walking slowly across (owner ready to
  Ctrl+C).

### O7. Camera node can get stuck
- Run 153538: no depth frames ("camera none"); `uvc_open res-6` = device busy (an old node held it).
- Fix: at start, wait up to 10 s for depth frames; if none, print a clear error and exit (flag `--no-camera` to run
  without). Validate: start with the camera node stopped -> clear message and exit code != 0.

### O8. Escape costs distance
- Batch 7 mock: driven 24-25 m -> 19-20 m (escapes take time). Tune trigger (5 s) and drive length (0.8 m) after
  robot data; do not remove it.

## 5. How to work each batch

1. Pick one open problem. Write down the measurable pass condition first (section 4).
2. Reproduce on data: saved maps (`limo_reach`), recordings, or the mock.
3. Change the smallest code; add tests in `tests/test_limo.py`.
4. `python -m pytest -q tests`.
5. Mock suite (6.1), compare with the previous commit (keep a worktree of the previous commit to run the same suite).
6. Commit, push, PROGRESS.md entry with numbers. Then give the owner the robot test steps (section 7).
7. Analyse the robot run folder (section 6.3) before the next batch.

## 6. Validation methods

### 6.1 Mock (WSL, before every robot test)
`bash scripts/limo_mock_par.sh 300 "open|" "wall|--start 0.25,1.0,0" "trapin|--trap-drive-in" "clut|--clutter"`
(run in WSL distro `Ubuntu-20.04-ROS2-Foxy`, from `/mnt/e/project_phase1/Agentic_pipeline`). The mock reports true
body contacts ("collisions: N"). Pass: 0 contacts in open/wall/trapin, clutter no worse than before, longest stall
< 10 s, home reached when return is on. Add `--doors` (O1) when built.

### 6.2 Offline on saved robot data
- `python -m evaluation.limo_reach runs/<id> [--no-camera]` - reachability by margin (doorways, closed maps).
- `map.png`, `snapshots/*.jpg` (camera pictures every 1 m with pose in `snapshots/index.csv`), `agent_log.txt`
  (all [ESCAPE]/[RECOVERY]/[RETURN]/[CAMERA] events), `trajectory.csv` (estimate and odometry), bag in `bag/`
  (raw sensors; replay offline, e.g. through slam_toolbox, to compare maps).

### 6.3 Robot run metrics (per run, from summary.json + owner)
| Metric | Source | Target |
|---|---|---|
| Touches | owner watches | 0 |
| Longest stall | `longest_stall_s` | < 10 s |
| Mapped area | `free_area_m2` | maximise (baseline 162046: 70.7 m2 in 180 s) |
| Visited area | `visited_area_m2` | maximise (baseline 12.1 m2) |
| Rooms entered | trajectory vs owner's floor sketch | all reachable rooms |
| Home error | owner's tape from the start mark | <= 0.30 m |
| Time used | `duration_s`, `return_started_s` | uses ~all 300 s, arrives home before the end |
| Rotation quality | `turn_reversals`, `uturns`, `rotation_per_m` (O4) | down vs baseline |
| Loop speed | `loop_ms_p95`, `loop_overruns` | p95 < 80 ms |
| Escapes / recoveries | `escapes`, `recoveries` | few; recoveries ~0 |

## 7. Robot test protocol (owner)

Start: terminal 1 `ros2 launch limo_bringup limo_start.launch.py`; terminal 2
`pkill -f orbbec_camera_node; ros2 launch orbbec_camera dabai.launch.py enable_ir:=false`; terminal 3 checks
`ros2 topic hz /scan` and `ros2 topic hz /camera/depth/image_raw`, then
`cd ~/agentic && git pull && python3 ros2_main.py --max-speed 0.15 --max-time 300 --record`
(for a no-return test: `sed 's/"return_home": true/"return_home": false/' config/scenes/limo.json > /tmp/noret.json`
and add `--profile /tmp/noret.json`). Calibration must print `[CAMERA] floor plane fitted`.
Copy the run: `scp -r agilex@172.17.80.120:~/agentic/runs/<id> E:\project_phase1\Agentic_pipeline\runs\`.

Fixed scenarios (same start mark, same furniture, 3 runs each when a batch claims a fix):
- S1 open area start; S2 start 0.25-0.4 m beside a wall; S3 near a table end; S4 room-to-room through the 65/75/95 cm
  doors; S5 among chairs; S6 (optional) a person walking slowly across.

## 8. How to present results (no simulator truth on the robot)

In CoppeliaSim we scored against ground truth (ATE, map F1). On the real robot use measured references instead:
1. Floor plan: owner measures room sizes and door widths with tape; compare wall-to-wall distances on `map.png`
   (map accuracy, cm error) and coverage = mapped area / measured floor area (%).
2. Home error with tape (localisation drift over the run).
3. Per-scenario table (S1-S6): mean and range over 3 runs of the metrics in 6.3.
4. Before/after per batch: same scenario, previous commit vs new commit.
5. Figures: map.png with trajectory per scenario; a phone video of one run per scenario.
6. Optional reference map: replay the recorded bag through slam_toolbox and compare the two maps.
Say "one run" when it is one run; give ranges, never a single best run as the result.

## 9. Antigravity CLI note
Headless calls (`agy -p ...`) could not run terminal commands (auto-denied); edits worked. If running headless, ask
the owner (or an interactive session) to run pytest, the mock and git.
