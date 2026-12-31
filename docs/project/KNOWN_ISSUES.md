# Known issues, limitations and technical debt

Verified on 2026-12-11 unless marked. Each item: what, where, impact. Open work that follows from these is in `TASKS.md`.

## 1. Documentation errors (claims that do not match code or data)

| # | Wrong claim | Truth | Where the wrong claim is |
|---|---|---|---|
| K1 | Scene 2 robot "passed through the building" / "only ours passed through the building" (south entry 218 s, out of the north doorway 594 s) | True path (`runs/20261115_022940/trajectory.csv`): entered the west part from the south 185-297 s and left south; entered via the **north gap** at ~602 s, inner room (0.86, 2.70) at ~640 s, left north ~669 s. **Never crossed south to north.** Closest true approach to the east-room waypoint 0.61 m. The robot's log counted waypoints "reached" because `ROUTE_REACHED_M = 0.6` is tested on the **estimated** pose (`frontier_agent.py:71`), which was off by tens of cm | `PROGRESS.md` (11-15 entry, kept as history, corrected below it), slides `docs/report_phase2/G040_ppt_ordered.tex` (benchmark slide, TC-02, demo text), `Phase2_Report.tex` (TC-02, scene 2 column heading, "through the damaged building" row, "only one to pass", summary bullets). **README fixed** (`5edc3f9`) |
| K2 | Agent rates 10/10/10/1/5/20/2 Hz (Perception/SLAM/Mapping/Frontier/Planning/Locomotion/Supervisor) | These are declared constructor values, **not enforced**. Actual at 0.05 s/step: 20/20/20/2/4/20/2 Hz (`ARCHITECTURE.md` section 2; `agents.csv` call counts) | README 4.1, slides, report, `manifest.json` / `agents.csv` `rate_hz` column |
| K3 | "Only the Frontier agent catches its own errors; for the other agents exceptions propagate" | Perception, SLAM, Mapping, Planning, Locomotion and Frontier all wrap `step()` in `try/except` -> `handle_error()` (count + traceback, keep running). **Only Supervisor** has no wrapper; its exceptions propagate through `RunTelemetry.step` to `main()`'s `try/finally` and end the run | README 9 "Failure behaviour", 13 last bullet, 14 last bullet |
| K4 | "12 joints" | 6 joints: 2 hips + 4 legs (`core/robot.py:54-60`) | slides; figures `fig_architecture_pipeline`, `fig_system_architecture_detailed` (not in the report). Report figure `fig_system_architecture` fixed 31 Dec (PDF not rebuilt); README already says 6 |
| K5 | Return to start shown as part of the final results | Committed `c117bd5` at 2026-11-15 13:08, **after** both final runs (00:17, 02:29). Unit-tested (`test_returns_to_start_point_after_exploration`), never shown in a recorded live run | README sections 2, 4.3; slides/report where they describe the final runs |
| K6 | "Median control step 29 ms" | Per scene 33.8 / 22.5 ms; 29 ms is a rounded mean of the two (exact 28.2) | report NFR-01 (README already per scene) |
| K7 | Stale plans: `TODO_RESCUE_ROUTE.md`, `PLAN_NEXT.md`, `PLAN_BENCHMARKS.md` still list done work as open; `BEST_RESULTS_ALL_ENVIRONMENTS.md` shows the 12.0 cm table with "pending: full-length rescue run"; `PROGRESS.md` header says "Last updated 2026-11-07" | Superseded by `TASKS.md` and the 11-15 runs | those files (banners added 2026-12-11) |
| K8 | Old docs refer to `docs/FIXES.md`, `docs/OBJECTIVES.md`, `docs/RESULTS.pdf` | Files moved to `docs/project/` and `docs/results/` | `OBJECTIVES.md`, older memory notes |
| K9 | Phase II slides "Data Storage" box says "video clips tagged with crime type"; logging and cloud sync drawn like built parts | Not implemented | `G040_ppt_ordered.tex`, architecture figures |

## 2. Simulation shortcuts and sim-to-real gaps

- **Heading is set directly**, not turned by the legs: `core/robot.py:129-143` (`setObjectOrientation`, 0.06 rad/step),
  called from `locomotion_agent.py:195` (recovery) and `:338` (steering). Real turning dynamics and slip are not modelled.
  Position is never set directly.
- **Gyro is synthetic**: true yaw change + bias ±0.05 deg/s + 0.10 deg/s noise, `random.Random(0)` (`core/robot.py:78-102`).
  If the orientation read fails it returns 0 change silently.
- **Leg odometry is a lookup**, not kinematics: gait-speed curve x per-scene scale (`robot.py:26-30`; scene 2 0.701),
  hand-calibrated per floor; **no lateral term** (true lateral drift 0.07-0.31 m per run).
- **Start pose is known**: read from the simulator, SLAM starts there, an area around it is pre-seeded free
  (`main_agentic.py:218, 231, 265-272`). No global localisation.
- **Uncorrected gyro bias is the main sim-to-real risk**: 0.01 deg/s leftover -> 30 cm, 0.03 -> 100 cm
  (`docs/results/benchmarks_ablation_robustness.md`).
- On real data (TUM Pioneer) the scan matcher adds little over wheel odometry (25.9 vs 28.7 cm; worse on `slam`,
  `slam3`); it was tuned on clean simulated depth.

## 3. Accuracy and behaviour limits

- **Error grows on open floor.** Only ~26 % of scans pass the odometry gate in scene 2 (98 % of rejections are that
  gate); position then rests on leg odometry. Scene 2 ATE ~11 cm for ~17 min, 28.8 cm at 40 min. ATE < 11 cm over 40 min
  is not reachable with the current sensing (`PROGRESS.md` 11-15 analysis).
- **Wrong large loop closures** were the main failure mode before F61; the robust pose graph limits but does not
  eliminate them.
- **Map recall in rubble is bounded**: a 2D slice sees only the near side of blocks; recall > 95 % against raw truth is
  impossible (ray-cast bound 95.8 %, 89 % from reachable spots); `truth_eval` also scores against observable cells.
- **Objects are blobs**, labelled with placeholders (no recognition, F28); knowledge-graph doorways/room centres partly
  placeholder (F29).
- **Gait is slow** (~0.09 m/s; F5 gait redesign never done).
- **Not hard real time**: p95 step 140 / 160 ms vs 50 ms tick; a 30-min simulated run takes ~52 min wall clock.
- **Scene 2 route goal not met**: building not crossed (K1), 59/70 waypoints, 5 stuck events.

## 4. Reproducibility

- **Live runs are single samples.** The simulator is only sometimes repeatable (runs 19/20 matched, 29/30 diverged);
  every code change changes the route.
- **Best runs do not reproduce**: run 8 (14.7 cm, tag `run8-code`) and run 34 (11.7 cm, `best-sim-v3`; start heading now
  -1.268 vs -1.304 rad). Start pose varied between run groups for unknown reasons; check `initial_pose` in a recording
  before comparing runs.
- **Final runs were made with uncommitted changes**: `runs/20261115_001709` (commit `402227a`) and
  `runs/20261115_022940` (`cd3205e`) both record `"uncommitted_changes": true`; the exact code is not pinned.
- **Scene 2 replay is sensitive**: a 0.0006 deg/step gyro perturbation moves one replay 13.1 -> 19.1 cm. Compare
  variants on multi-seed means only.
- **Recordings are local only** (`runs/*/recording.npz` git-ignored). Copies of the best runs: `E:\project_phase1\best_results_backup`.
  Without them, replay, ablation and baseline numbers cannot be re-derived.
- `scene/SearchRescueScene (1).ttt` is **untracked**; scene 2 cannot be run from a clean clone. The profile depends on
  the file stem.

## 5. Error handling and robustness of the program

- `handle_error()` (`agents/base.py:32-37`) counts and prints; no restart, back-off or abort threshold. A persistent
  failure becomes a silent "no output" state for that agent; `agents.csv` `errors` is the only signal (0 in the final runs).
- Supervisor `step()` has no `try/except` (K3).
- `main_agentic.py` has ~15 broad `except Exception` handlers, several silent `pass` (`:48`, `:96-108`, `:507`, `:531`,
  `:563-567`). A failure in live metrics leaves stale values; report/benchmark failures only print WARN, so a run can end
  "COMPLETE" without a report.
- Connection failure prints and returns False; no retry, no non-zero exit code (`main_agentic.py:195-197`).
- The in-memory recording grows with run length (peak ~3 GB over 30 min at baseline; `OBJECTIVES.md` R11).
- CLI uses `parse_known_args`: misspelt flags are silently ignored. `--closed-loop-slam` is a no-op (always true).

## 6. Hard-coded values

- Scene 1 map window ±5.5 m, `GRID_RES 0.05` (`main_agentic.py:66-69`); port 23000; object names `/Base`, joint names.
- Room-sweep logic assumes scene 1 structure (`frontier_agent.py:309-322`).
- Gait and odometry constants tuned to one robot and floor (`core/robot.py:4-30`); re-measure after any gait change.
- `config/scenes/searchrescuescene.json` `note` field is a long change log, not configuration.

## 7. Code complexity and debt

- Very long functions: `main()` 565 lines (`main_agentic.py:157`), `FrontierAgent.select_frontier` 356
  (`frontier_agent.py:405`), `LocomotionAgent.step` 256, `ICPPoseEstimator.update` 138.
- Duplicated orientation-read-and-steer block in `locomotion_agent.py:195` and `:338`.
- Many overlapping report/figure generators in `evaluation/` (`report_figure_*`, `phase2_*`, `project_report`,
  `baseline_pdf`, `make_figures`); several are unreferenced one-offs. UNCONFIRMED which are still needed.
- `ponytail:` notes mark known ceilings: BFS wavefront on the grid (`frontier_agent.py:204`, Fast Marching if grids grow
  past ~1000x1000); harmonic-chain pose graph (`core/slam.py:545`, Gauss-Newton if loops overlap).
- `agents/*.py` start with a UTF-8 BOM (harmless; breaks naive `ast.parse`). Some source and docs contain mojibake from
  cp1252 (e.g. `Â°` in SLAM log line, `â€”` in `PROGRESS.md` headings).
- Not covered by tests: `main_agentic.py`, `core/robot.py`, locomotion recovery against the simulator.

## 8. Repository hygiene (as of 2026-12-11)

- Uncommitted: `runs/20261113_213216/truth_eval.json` modified; untracked `runs/20261114_020426/{rescaled,trunc}.npz`,
  `runs/20261114_030424/rescaled.npz` (not covered by the `recording.npz` ignore rule), `scene/SearchRescueScene (1).ttt`.
- Untracked root `ARCHITECTURE.md`, `architecture_info.json`, `archify/`: output of an architecture-diagram tool from
  2026-11-13, older than and superseded by `docs/project/ARCHITECTURE.md`; mis-encoded box characters. Not deleted.
- Aborted run folders without reports: `runs/20261115_233908`, `runs/20261115_234000`.
- `docs/images/*`, `docs/results/PROJECT_REPORT.pdf`, `RESULTS.pdf`, `DIAGNOSTIC_REPORT.pdf` are October-baseline era.
- Branch `improve/exploration` is 2 commits ahead of `origin` (README rewrite, not pushed).

## 9. Environment gotchas (Windows dev machine)

- Console is cp1252: printing non-ASCII can crash; keep console output ASCII.
- CoppeliaSim must be running with the scene loaded and **not playing**; the script starts the simulation. Long runs
  (30-40 min simulated, ~50 min wall) need the simulator to stay up (it once stopped after rescue run 18).
- Do not `taskkill` all Python processes (kills unrelated work).
- PyMuPDF Story: no `page-break-before` CSS (infinite loop); content can be dropped at a page break inside a table.

## 10. LIMO Pro (branch `limo-ros2-robot`, 2026-12-21)

- Commit `8c1c19d` drove three robot runs on 21 Dec without a reported collision, but entered no room. The corrections
  of 22 Dec (sensor mounting, rooms first) are tested in simulation and on recordings only; robot runs are pending.
- People who do not give way are still touched: 4 of 20 simulated runs, one touch each; they also walk into the robot.
- At 0.15 m/s five minutes are enough for the three rooms of the lab but not for its hall (30 % of the floor covered in
  simulation, 55 % at 0.25 m/s).
- The sensor mounting (`core/limo.py` `LIDAR_MOUNT`, `limo.json` `camera_*`) is measured, not from a data sheet. Measure
  again with `evaluation/limo_mount.py` after a sensor was moved.
- The map is remembered within a run only; every run starts with an empty map.
- Slow typing over ssh (21-22 Dec) is the Wi-Fi: ping 9-256 ms, mean 68 ms; the robot's processor was 78 % idle.
- Black things (the parked rover of run 112426, black mats) give the depth camera few or no points. Small things get
  5 cm more margin (OBJ_EXTRA); a black thing that the lidar does not see at all is still not seen.
- Room by room takes time: at 0.15 m/s five minutes are enough for one to three rooms of the lab, at 0.25 m/s for
  three. Use `--max-time 600` to explore all rooms (simulation: six rooms in 459-497 s at 0.25 m/s).
- A room is found only when the lidar has looked through its door; a closed door hides it.
- A room can be given up when the way to it is long and keeps changing. Run 154200 gave the far room up at 56 s
  while following a longer way round (fixed 22 Dec evening: the 20 s progress clock restarts when the way gets more
  than 1 m longer; at most 120 s per room). No simulated world has this case; not yet run on the robot.
- Run 161134 (d7549c0): 100 s boxed in a corner among a low box, a black rack and chair star bases (64-170 s),
  entered for leftover patches of 1-1.7 m2; then sent back there as a 1.6 m2 "room" (fixed 22 Dec evening: where
  targets are given up twice is remembered for the whole run, no room or target within 1.0 m). The hall in the lower
  left (about half the mapped floor) was not entered: rooms go first and the time was lost in the corner.
- The safety check lets the body pass 5 mm from a thing beside its path (EXEC_MARGIN, needed for 65 cm doorways). Run
  161134 slid along an open door edge at 0-1.6 cm (273.5-274.3 s) and then turned its unseen side into it.
- The depth camera gives nothing nearer than about 0.47 m (nearest depth in snapshots 0011, 0014, 0038 of run 161134:
  0.465-0.471 m): a thing just hit is not seen until the robot has backed off about 0.4 m.
- Aisles of the hall between rows of cantilever chairs were not entered in runs 151556 and 154200: the chair tube
  bases block them on the map. Whether the robot fits is not measured.
- A low box (9 cm) seen from one side only can still be grazed at its unseen far corner (simulation: 1 of 4 runs of
  the `doors` world).
- Five-star bases of office chairs and stools: the lidar sees only the centre post, the camera sees the black arms
  poorly and the wheels not at all. Robot run 134742 touched them in two rooms. With the thin-arm rule of 22 Dec night,
  simulation `laboffice` touches them in 1 of 4 runs (was 3 of 4); not yet run on the robot. A held curve or push is
  stopped after about 1 s and backed away from. The remaining simulated touch (batch RG, `laboffice_0`, 135 s) is the
  front-right corner on a wheel no sensor sees, 0.34 m beside the centre post, during a forward manoeuvre. Keeping the
  body clear of such wheels by distance alone needs about 0.41 m from every thin post (0.30 m base + 0.11 m half
  width, an estimate), which would also close gaps narrower than about 0.82 m between two chairs: not done.
  Robot run 142654 (31 Dec) bumped a stool base 3 s after the doorway recheck forgot its arm marks: fixed (D41),
  not yet run on the robot. Base radius 0.35 m is an estimate until the owner tapes a stool and a chair.
- Obstacles under about 5 cm are invisible to lidar and camera; contact is noticed by `BumpSensor` after 0.8 s.
- LIMO scan matching can hold the position while the robot drives along two long featureless walls: simulator world
  `tables` lost 1.6 m in its first 13 s (odometry moved, estimate did not) in all 4 seeds. Not seen on the robot so far
  (runs end at the start mark), not fixed: joining neighbouring hits fixed it but made chair worlds worse (DECISIONS
  section C, 31 Dec). Results section 21.
- Depth of the floor is measured too high beyond about 0.7 m on glossy tiles against a window; the camera is used to 1.1 m.
- `core/limo.py` needs numba on the robot (0.58.1 with Python 3.8 is tested).
- "Back at the start" is the robot's own estimate; measure it with a tape.
