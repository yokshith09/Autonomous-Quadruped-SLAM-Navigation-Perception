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
| D35 | **Final-result definitions (owner, 2026-12-29)**. ATE: RMSE, no alignment, vs simulator truth, < 11 cm. Accuracy: map **precision > 95 % and F1 > 95 % on the walls the camera can see** (truth cells seen by the true-pose reference map), **10 cm** tolerance, scored by `truth_eval` against the real scene (not the run-time score vs the reference grid); recall reported, not a target. Coverage: **free floor that can be explored** (reachable by the robot body) mapped as free. Collisions only after a live positive test of the contact check. Final runs on a clean commit | T26 check: the true-pose reference reaches only 91.6 % (scene 1) / 82.8 % (scene 2) recall vs the full truth, so "every metric > 95 %" was impossible by definition; F1 depends strongly on tolerance (scene 1 final 63 / 79 / 89 % at 5 / 10 / 15 cm) | T24, T26, T27 |
| D36 | **Wider simulated depth view for the final round (owner, 2026-12-29)**. `--depth-fov` (default 60, the scene's Kinect) sets the depth and RGB view angle every run and scales the resolution to keep 60/128 deg per pixel (90 deg: 192 px, 120 deg: 256 px); the focal length is read from the sensor. November 60 deg results stay the baseline, labelled | Replays (8 scene 1 and 9 scene 2 recordings): ATE mean 19.9 / 21.3 cm with the current code; odometry scale 1.038, closures on unmatched steps and 3-keyframe closures did not help (scene 1 means 24.1 / 22.2 / 23.1 cm). Only 17-31 % of updates are scan-matched with 60 deg. The LIMO's lidar sees 220 deg. First 20 s check: 90 deg matched 90 % of updates vs 41.9 % at 60 deg (one sample, not an ATE result) | T24, T18 |
| D37 | **90 deg view locked for the final runs; no more SLAM tuning (owner, 2026-12-30)**. Scene 1, same code c0165cf: 4-seed replay mean 12.8 cm at 90 deg (223030: 14.15 / 10.76 / 12.55 / 13.82) vs 16.8 cm at 60 deg (231301: 18.15 / 12.15 / 16.87 / 19.93); live 14.1 vs 18.2 cm. Both above the 11 cm target; the cause (scan misfit while walking, body roll with a 0.60 m scan band) is documented, not fixed | Owner chose to finish the result runs over a scan-levelling fix (3-4 h, uncertain) | `PROGRESS.md` 12-30, `KNOWN_ISSUES.md` 3 |
| D38 | **Scene 2 runs without route points (owner, 2026-12-29)**: the profile's route and route_required are kept only as `route_v3_2026-11-15` history. Run 14 (20261114_045740, no route) crossed the building on the true path | The goal is to explore the whole floor and pass through the building, not to follow a drawn route | `config/scenes/searchrescuescene.json`, `docs/results/scene2_run14_crossing_2026-12-29.md` |
| D39 | **Scene 2 "pass through the building" dropped as a goal (owner, 2026-12-30)**. Scene 2 results are reported as floor covered, rooms entered, ATE and wall F1 only; no target point inside the building, no more scene 2 SLAM work. The true-path facts stay: run 20261115_022940 reached the inner room through the north gap and did not cross south to north; run 20261230_012455 did not enter the building interior | Its interior is mapped free from outside, so no frontier is left there; the run ended at 2400 s with 142 frontiers left; the error grew 8 -> 39 cm over 1500-2400 s while the explored share rose only 87.1 -> 91.1 % | T10 (dropped), T1, `KNOWN_ISSUES.md` K1 |

**Open question (owner, 2026-12-11): can the robot be controlled remotely?** Facts from the code: the program talks to
CoppeliaSim through the ZMQ remote API (`RemoteAPIClient()`, `main_agentic.py:192`), with the host fixed to the local
machine (connection check to `127.0.0.1:23000`, `main_agentic.py:190`). There is **no teleoperation**: no command
channel for an operator to drive the robot or send goals during a run; the only live input is the HUD key `q` to quit
(`main_agentic.py:502`), and the operator route is read once from the scene profile at start. The ZMQ API itself can
connect over a network, so running the program on another machine than the simulator, or adding a goal/teleop topic on
the bus, is possible but not implemented. Not decided yet (T28).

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
- F84 alternatives (2026-12-29, replays of 8 scene 1 + 9 scene 2 x 3 seeds): matching against the first keyframe
  instead of scan-to-scan (means 19.9 -> 23.7 / 22.0 -> 24.0 cm); holding position whenever standing, also against
  a submap (scene 2 run 115832 14.6 -> 29.2 cm: standing ICP against a submap lowers the error).
- Huber-weighted point-to-line ICP, k = 1 cm (2026-12-30, 90 deg runs 223030 / 222409, 4 seeds each): more matches
  accepted (34.7 -> 44.2 %) but mean ATE 12.8 -> 20.2 / 8.2 -> 14.3 cm; walking scans misfit the map for a reason a
  kernel does not remove (`PROGRESS.md` 2026-12-30).
- Detectors (YOLO etc.) for objects were dropped; the team's own model is a separate project (memory `detector_plan`).

**Lesson recorded:** the front end is limited by the 60-degree sliced camera; drift is only repaired by closures.
Further accuracy needs a different front end (wider view, visual odometry), not more tuning.
