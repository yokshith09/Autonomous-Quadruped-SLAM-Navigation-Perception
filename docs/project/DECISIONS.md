# Decisions

Important technical and process decisions: what was chosen, what else was tried, why, and the evidence. Fix numbers
(F1-F83) refer to `FIXES.md` and `PROGRESS.md`, where the full evidence lives. Numbers are ATE RMSE unless stated.
**Before re-proposing an idea, check section C: most obvious SLAM tweaks were already tried and rejected.**

## A. Process and measurement

| ID | Decision | Why / evidence | Source |
|---|---|---|---|
| D1 | **Ground truth is used for scoring only.** Odometry = calibrated gait-speed curve; gyro = simulated (bias 0.05 deg/s, noise, seed 0). Static audit (`evaluation/audit.py`) checks it | On 2026-10-11 a ground-truth odometry leak was found; every earlier number (e.g. "0.79 cm ATE") is void | memory `slam_odometry_gt_leak`, commit `cf879c1` |
| D2 | Measure an honest baseline before optimising; every value from a run; missing = `n/a` | Owner's spec | `OBJECTIVES.md`, baseline run `20261024_210638` |
| D3 | **Replay first.** Record a run once, test SLAM variants offline (~80 s vs ~17 min live), confirm live only for winners. Scene 2 changes judged on a 9-replay mean (3 recordings x 3 seeds) | Replay reproduces live SLAM to 0.01 cm; one live run is one sample of a chaotic route | `PROGRESS.md` 11-13/14 |
| D4 | One fix per commit with an evidence checklist; work on `improve/exploration`; `main` only with owner approval | Owner's rule | `IMPROVEMENT_PROTOCOL.md` |
| D5 | **One code base, per-scene profiles.** Results reported as an average across environments | Shows generalisation; owner decision 2026-11-14 | `docs/results/BEST_RESULTS_ALL_ENVIRONMENTS.md` |
| D6 | Scene 1 final figure = current code (14.8 cm), not run 34 (11.7 cm) | Run 34's code from today's start heading gives 32.0 cm; run 34 had a favourable start (-1.304 vs -1.268 rad) | `PROGRESS.md` 11-15 A/B |
| D7 | Results frozen as final (tags `final-multi-env-v1`, then `-v2`); rescue route task deferred | Owner decision 2026-11-14 | `PROGRESS.md`, `TODO_RESCUE_ROUTE.md` |
| D8 | Benchmarks only on identical data (same recordings for every SLAM method); published numbers only from verified sources | Fair comparison | `docs/results/benchmarks_*.md`, memory `benchmark_sources` |
| D9 | Run continues to `--max-time` after exploration is complete (`--stop-on-complete` to end early) | Owner's rule: new frontiers can still appear | `main_agentic.py:408-412` |

## B. Algorithms

| ID | Decision | Alternatives / why | Evidence | Source |
|---|---|---|---|---|
| D10 | Depth camera + 2D slice SLAM, agents on a message bus, pure Python | Cost, weight, CPU-only real time; agents replaceable alone | Not quantified | `PANEL_GUIDE.md` 11 |
| D11 | **Point-to-line ICP** | Point-to-point fails | Ablation: point-to-point = odometry only (291 cm scene 1) | `docs/results/benchmarks_ablation_robustness.md` |
| D12 | **Scan-to-submap** (F36): 8 keyframes scene 1, **16 scene 2** | Scan-to-scan / 3 keyframes worse; camera sees only 60 deg | Scan-to-scan 131.8 vs 11.7 cm; scene 2 replay 16.3 -> 13.9 cm, full run 37.2 (8) vs 28.8 (16). **Not fully settled**: on run 19's recording 8 scored slightly better | `PROGRESS.md` 11-07, 11-14, 11-15 |
| D13 | Odometry-agreement gate fixed (1 cm + 100 % of step) | KISS-ICP adaptive gate worse on 5/5 recordings; looser gates worse | Gate rejects ~70 % of matches, but they are real mismatches | `RESEARCH.md`, `PROGRESS.md` 11-13/14 |
| D14 | Loop-closure gate 0.10 m + 0.03 m/m walked, yaw <= 5 deg | Fixed 0.3 / 1.0 m gates worse | Replay run 2: 72.9 -> 21.8 cm | `FIXES.md` F36 |
| D15 | Loop closures correct **position only** | Heading-rotating closures (F37) collapsed heading to 22 deg (live run 3) | Heading error <= 0.8 deg after | `FIXES.md` F37 |
| D16 | Closure cap 1.5 -> 0.70 -> **0.50 m** | Every closure > 0.5 m with the current gait was wrong | Run 29 replay 30.7 -> 17.6 cm | F53, F59 |
| D17 | **Robust pose graph (DCS)** for closures (F61) | A hard shift could never be undone; plain least squares | Replay mean 25.6 -> 19.3 cm, worst 49.1 -> 28.7; first setting with no large regression on any recording. Mixed on one scene 2 recording | `PROGRESS.md` 11-14 |
| D18 | Stand-still **gyro calibration per scene** (scene 2: 62 s, scene 1: none) | Scene 1's right-angle prior cancels gyro bias; rubble has none | Without it scene 2: 178 cm; 6 s left 0.011 deg/s bias | `PROGRESS.md` 11-14 |
| D19 | **Manhattan heading prior in scene 1 only**; ICP yaw weight 0 in scene 2 | Rubble is not rectilinear | Scene 2 replay 20.3 -> 12.4 cm with both off; scene 1 without prior 296 cm | commit `49dd92a` |
| D20 | No periodic gyro re-calibration | Heading is not the limiting error in scene 2; translation is | Oracle per-segment bias 43.3 cm vs 28.8 cm as recorded | `PROGRESS.md` 11-15 |
| D21 | Height bands split (F62): map and bumper 0.04-0.20 m, scan matching 0.04-0.60 m | One lowered band for both was worse live | Run 33 map accuracy 2.6 cm; robot walks under tables | `PROGRESS.md` 11-14 |
| D22 | Planner clearance 0.20 m (F47); narrow 0.15 m opt-in (F65), only within 2 m of a required waypoint | Footprint radius ~0.13 m; narrow clearance touched a vehicle 2.9 m out | Fewer contacts | F47, F65, `frontier_agent.py:73` |
| D23 | Frontier viewpoint 0.50 m back from unknown **areas** (patches < 0.35 m ignored) (F72, F77, F79) | Floor-edge drop; camera speckle made 76 % of frontiers unusable | Run 15 stopped at 76 % coverage; run 16 96.6 % of reachable floor seen | `PROGRESS.md` 11-14 |
| D24 | Turning cost instead of a heading bonus (F44, F70) | Bonus caused back-and-forth | Run 11 swept cleanly | `PROGRESS.md` |
| D25 | **Operator-drawn route** for scene 2 (route v3, 71 waypoints, required waypoints 1-4 = building passage) instead of pure frontier choice | Frontier choice alone left the north side and the building unexplored | Ours vs nearest-frontier: floor 90.0 vs 78.7 %, stuck 3 vs 12.5 (averages) | `PROGRESS.md` 11-14/15, `route_from_drawing.py` |
| D26 | Route progress measured as remaining **path length**; optimistic planning through unknown cells for route targets (F83) | Straight-line progress skipped waypoints on detours | Run 16 skipped waypoints 25-26 | F80-F83 |
| D27 | Return to start after exploration (`c117bd5`) | FR-01: bring the map back | Unit test only | `frontier_agent.py:332` |
| D28 | Floor-coverage patrol (F63) when `return_home` is off | Robot never stood under the table | Run 34 went under the table in 29 s | `PROGRESS.md` |
| D29 | Heading set directly in simulation (F23) | Simulation shortcut, kept | Listed as limitation | `core/robot.py:16` |

## B2. Owner decisions, 2026-12-11

| ID | Decision / statement by the owner | Consequence | Tasks |
|---|---|---|---|
| D30 | **Scene 2 is not completed.** The robot did not pass through the building; TC-02 "through the building" was reported wrongly | Scene 2 results are not final; testing in scene 2 is to be redone | T1, T10 |
| D31 | **The operator route is a reference only, not accurate, and optional.** It was drawn as guidance | The route must not be treated as ground truth or as the success criterion; exploration should cover the scene with or without it (supersedes the "required waypoints" emphasis of D25 as a goal; the mechanism stays in code) | T10, T25 |
| D32 | **Measurement tools are probably fine but will be verified again** | Re-check telemetry, `truth_eval`, audit, ATE/F1 definitions against known cases before new results are reported | T26 |
| D33 | **Benchmarks need a redo** | Existing benchmark tables (`docs/results/benchmarks_*.md`) stay as history but are not final; redo after D32 and on new final runs | T27 |
| D34 | Progress is reported to the owner on request; decisions are recorded in this file | Keep `DECISIONS.md`, `TASKS.md`, `PROGRESS.md` current | — |

**Open question (owner, 2026-12-11): can the robot be controlled remotely?** Facts from the code: the program talks to
CoppeliaSim through the ZMQ remote API (`RemoteAPIClient()`, `main_agentic.py:192`), with the host fixed to the local
machine (connection check to `127.0.0.1:23000`, `main_agentic.py:190`). There is **no teleoperation**: no command
channel for an operator to drive the robot or send goals during a run; the only live input is the HUD key `q` to quit
(`main_agentic.py:502`), and the operator route is read once from the scene profile at start. The ZMQ API itself can
connect over a network, so running the program on another machine than the simulator, or adding a goal/teleop topic on
the bus, is possible but not implemented. Not decided yet (T28).

| D35 | **Port the system to the AgileX LIMO Pro (ROS 2 Foxy) on a separate branch limo-ros2** (owner, 2026-12-11). Use `rclpy` on Python 3.8; keep the agents and algorithms, replace only the simulator interface | Old work stays on `improve/exploration` and `main`. Plan and verified facts: `LIMO_ROS2_PORT.md` | L1-L11 |
| D36 | **LIMO: scan-to-map matching, one manoeuvre planner with the exact body shape, coverage exploration** (2026-12-21) instead of ICP, a chain of escape rules and frontier exploration | Real recordings: ICP used 12-48 % of scans, the escape rules undid each other (run `limo_20261221_111233`), a 12 m lidar "explores" a hall from its doorway. The simulator system keeps ICP and frontiers | `docs/results/limo_rebuild_2026-12-21.md` |
| D37 | **LIMO: measured sensor mounting; rooms first** (2026-12-22): each room behind an opening under 0.95 m is entered to its middle, nearest first, before the coverage score decides | Robot runs of 21 Dec looked into three rooms from the door and turned back; the lidar is turned by -10.5 deg and sits 0.12 m ahead, which closed the doors on the map. No learning (RL): these were faults in geometry and rules, and trial-and-error on the robot means collisions | `docs/results/limo_rebuild_2026-12-21.md` sections 5-7 |
| D38 | **LIMO: room by room, and more room around small things** (2026-12-22): a room is explored until 85 % of its floor is covered or its time share (by size, at most a fair part of the time left) is used; parts over 30 m2 are hall. Small separate things are kept 5 cm further away than walls | Robot runs of 22 Dec: rooms entered and left at once; a parked rover pushed 9 cm from its visible part. Walls and door posts keep the narrow margin so 70 cm doors stay passable | `docs/results/limo_rebuild_2026-12-21.md` section 8 |
| D39 | **LIMO: held curves are bumps; stuck twice -> back off; no target beyond the time left** (2026-12-22): a curve that turns under 30 % of the command for 1 s stops and backs away; two give-ups within 1 m and 60 s start the 20 s back-off along the way it came; targets and rooms further than the time left (at the speed used) are not chosen. Margins were not reduced | Robot run 134742: 15 held curves at chair bases, 14 give-ups in one room; the safety check replayed with and without the 22 Dec margin gave the same result, so smaller margins would not have freed it. Run 135921: a 15.6 m target with ~40 s left | `docs/results/limo_rebuild_2026-12-21.md` section 10 |
| D40 | **Camera map: floor does not clear a cell with an obstacle point in the same frame** (2026-12-22): `min_points` 3 stays for marking | Thin black chair arms gave 1-2 points per 5 cm cell and were erased by the floor beside them (simulation laboffice 51 touches in 3 of 4 runs, 2 in 1 after). Real depth snapshots of three runs: no doorway closed | `docs/results/limo_rebuild_2026-12-21.md` section 10 |
| D41 | **LIMO: the doorway recheck keeps lone camera marks within 0.35 m of a thin lidar post** (2026-12-31): `STAR_BASE_M` in `ros2_main.py`; marks in open floor or past a wall end are still forgotten | Robot run 142654: 81 lone marks forgotten at 727.4 s, stool base bumped at 730.3 s; the marks sat about 0.28 m from the post. A keep-away around every post (C list, 22 Dec) stays rejected: this keeps only what the camera saw | `docs/results/limo_rebuild_2026-12-21.md` section 20 |
| D42 | **LIMO: forward speed waits until the camera has looked within 20 deg of the heading** (2026-12-31): path following and straight manoeuvre drives; manoeuvre curves, turning and backing up do not wait; off when no image for 1 s (`core/limo.py` LOOK_RAD) | Simulator `tables` (repaired start): touches after fast turns round table corners onto low bars the lidar passes over, in 7 of 8 seeds. 44 runs: touch steps 292 -> 8, longest stall 29.1 -> 26.5 s, floor visited 90.7 -> 89.8 %. Holding curves too: stalls of 134 s (rejected) | `docs/results/limo_rebuild_2026-12-21.md` section 22 |

## C. Rejected or reverted (do not re-propose without new evidence)

All were replay- or live-tested. Source: `PROGRESS.md`, `RESEARCH.md`, memory `accuracy_limits_nov13`.

- KISS-ICP-style adaptive odometry gate (worse 5/5, reverted `0230af0`); looser ICP gate 0.02-0.05 m.
- Loop-closure temporal-consistency check; soft-pull correction; gate from last accepted closure; closure confirmation
  by a second match; gate slope variants.
- Camera ORB loop check (F51): no out-of-sample gain; kept off (`--loop-camera-inliers 0`).
- Degeneracy-aware closures (F55): 4/7 better, 3/7 worse; `degeneracy_ratio` defaults to 0.0 (off).
- Map-consistency check for closures (option in `core/slam.py`, off).
- F54: run 8's old gait with later fixes (69 cm at 600 s); F58: levelling scans by roll/pitch.
- 3D depth ICP front end (60 vs 40 cm); kept only as `--record-3d` for studies.
- Odometry scale 1.08 (scene 1); scene 2 odometry scale +6.5 % (51.8 cm).
- Scene 2: closures against the oldest keyframe, heading-correcting closures, gyro-creep removal, wall compass, scan
  heading correction (0.05-0.2: 65-110 cm), periodic gyro re-calibration, scan matching off.
- Detectors (YOLO etc.) for objects were dropped; the team's own model is a separate project (memory `detector_plan`).
- LIMO, 22 Dec: keeping the target inside a room unless another is 1.6 times better (as in the hall). Simulation batch
  SK: `laboffice` touches 2 in 1 run -> 29 in 3 runs; it held on to a target behind a chair whose wheels no sensor
  sees, where switching every second had turned away. Reverted.
- LIMO, 22 Dec: a keep-away of about 0.41 m from every thin post (chair wheels): would close gaps under about 0.82 m
  between chairs (estimate). Not done (KNOWN_ISSUES section 10).
- LIMO, 31 Dec: scan matcher joins neighbouring beam hits closer than 0.5 m into lines before adding a scan to its map
  (fixes the position hold along two far walls: simulator `tables` SLAM error 2.26 -> 0.05 m; robot replays of 4 runs
  end within +-1.6 cm of the old ones). 8 seeds, old -> new: `pocket` touches 81 -> 131 and a 240 s stall,
  `laboffice` runs with touches 3 -> 7, a 462 s stall, floor visited 88.6 -> 79.6 %, `labrover` touches 3 -> 15.
  Reverted (`runs/sim/JOIN8_new.txt`, `JOIN_31dec.txt`, git-ignored). A version that joins only collinear wall
  pieces is untried.

**Lesson recorded:** the front end is limited by the 60-degree sliced camera; drift is only repaired by closures.
Further accuracy needs a different front end (wider view, visual odometry), not more tuning.
