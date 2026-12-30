# Known issues, limitations and technical debt

Verified on 2026-12-11 unless marked. Each item: what, where, impact. Open work that follows from these is in `TASKS.md`.

## 1. Documentation errors (claims that do not match code or data)

| # | Wrong claim | Truth | Where the wrong claim is |
|---|---|---|---|
| K1 | Scene 2 robot "passed through the building" / "only ours passed through the building" (south entry 218 s, out of the north doorway 594 s) | True path (`runs/20261115_022940/trajectory.csv`): entered the west part from the south 185-297 s and left south; entered via the **north gap** at ~602 s, inner room (0.86, 2.70) at ~640 s, left north ~669 s. **Never crossed south to north.** Closest true approach to the east-room waypoint 0.61 m. The robot's log counted waypoints "reached" because `ROUTE_REACHED_M = 0.6` is tested on the **estimated** pose (`frontier_agent.py:71`), which was off by tens of cm | `PROGRESS.md` (11-15 entry, kept as history, corrected below it), slides `docs/report_phase2/G040_ppt_ordered.tex` (benchmark slide, TC-02, demo text), `Phase2_Report.tex` (TC-02, scene 2 column heading, "through the damaged building" row, "only one to pass", summary bullets). **README fixed** (`5edc3f9`) |
| K2 | Agent rates 10/10/10/1/5/20/2 Hz (Perception/SLAM/Mapping/Frontier/Planning/Locomotion/Supervisor) | These are declared constructor values, **not enforced**. Actual at 0.05 s/step: 20/20/20/2/4/20/2 Hz (`ARCHITECTURE.md` section 2; `agents.csv` call counts) | README 4.1, slides, report, `manifest.json` / `agents.csv` `rate_hz` column |
| K3 | "Only the Frontier agent catches its own errors; for the other agents exceptions propagate" | Perception, SLAM, Mapping, Planning, Locomotion and Frontier all wrap `step()` in `try/except` -> `handle_error()` (count + traceback, keep running). **Only Supervisor** has no wrapper; its exceptions propagate through `RunTelemetry.step` to `main()`'s `try/finally` and end the run | README 9 "Failure behaviour", 13 last bullet, 14 last bullet |
| K4 | "12 joints" | 6 joints: 2 hips + 4 legs (`core/robot.py:54-60`) | slides and report (README already says 6) |
| K5 | Return to start shown as part of the final results | Committed `c117bd5` at 2026-11-15 13:08, **after** both final runs (00:17, 02:29). Unit-tested (`test_returns_to_start_point_after_exploration`), never shown in a recorded live run | README sections 2, 4.3; slides/report where they describe the final runs |
| K6 | "Median control step 29 ms" | Per scene 33.8 / 22.5 ms; 29 ms is a rounded mean of the two (exact 28.2) | report NFR-01 (README already per scene) |
| K7 | Stale plans: `TODO_RESCUE_ROUTE.md`, `PLAN_NEXT.md`, `PLAN_BENCHMARKS.md` still list done work as open; `BEST_RESULTS_ALL_ENVIRONMENTS.md` shows the 12.0 cm table with "pending: full-length rescue run"; `PROGRESS.md` header says "Last updated 2026-11-07" | Superseded by `TASKS.md` and the 11-15 runs | those files (banners added 2026-12-11) |
| K8 | Old docs refer to `docs/FIXES.md`, `docs/OBJECTIVES.md`, `docs/RESULTS.pdf` | Files moved to `docs/project/` and `docs/results/` | `OBJECTIVES.md`, older memory notes |
| K9 | Phase II slides "Data Storage" box says "video clips tagged with crime type"; logging and cloud sync drawn like built parts | Not implemented | `G040_ppt_ordered.tex`, architecture figures |

**Correction 2026-12-30:** K1-K6 and K9 are corrected in `README.md`, `docs/report_phase2/Phase2_Report.tex`, `G040_ppt_ordered.tex` and `Phase2_Presentation.tex` (both decks and the report build with tectonic). Still wrong: the architecture figures (`fig_system_architecture`, `fig_architecture_pipeline`, `fig_system_architecture_detailed`, .drawio and .png) say "12 joints"; `Phase2_Report.pdf` in the repo is not rebuilt and still has the old claims; figure images were not checked for old rates.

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

- **A boxed-in start depends on looking round.** The robot turns only by following a path; a frontier with no viewpoint
  away from where it stands is reached by walking towards it (F85). Verified on a saved map only, not yet live.
- **Error grows on open floor.** Only ~26 % of scans pass the odometry gate in scene 2 (98 % of rejections are that
  gate); position then rests on leg odometry. Scene 2 ATE ~11 cm for ~17 min, 28.8 cm at 40 min. ATE < 11 cm over 40 min
  is not reachable with the current sensing (`PROGRESS.md` 11-15 analysis).
- **Walking scans misfit the map** (measured 2026-12-30, scene 1, 60 and 90 deg alike): ICP residual 5 mm standing,
  8 mm turning in place, 16 mm walking; matched steps disagree with odometry by ~22-29 mm while the body truly moves
  within ~4 mm of it. The gate rejects most; the accepted tail still adds most of the error growth. A 90 deg view
  raises acceptance (24 -> 31 %) but not match accuracy. Suspected: unlevelled scan band up to 0.60 m with +-5.8 deg
  walking roll; needs a live test. Leg odometry is ~3.7 % short in scene 1 (no scene 1 scale).
- **No-odometry update was ungated** (fixed 2026-12-30, F86): an update with zero summed odometry took the free 3-DoF
  ICP with only the 0.80 m step limit and once jumped the pose 14.6 cm (run 223030, 1344 s). Zero odometry now gates
  ICP like any reading. Replay effect within noise; final result runs (3ee8edf) are from before the fix.
- **Scene 2 contacts come from map error, not from planning** (run 20261230_012455, offline check of `slam_grid.npy`
  vs `true_grid.npy`): at 490.5 s the concrete blocks sit in the SLAM map about 15 cm south-west of where they are
  (pose error then 8.6 cm); at 1892.3 s the pose error is 40 cm (-34.5, -21.0 cm) and the blocks are mapped ~0.3 m
  off. The planner keeps 3 cells (15 cm) of clearance, so a map offset of 15 cm or more lets a leg brush the real
  block. A wider margin would cut contacts but closes the narrow rubble gaps and the building passage; the real fix
  is lower drift (`KNOWN_ISSUES` 3, open-floor error growth).
- **Scene 2 does not pass through the building because it has no reason to** (run 20261230_012455, offline map
  check): the north doorway (x 0.75-1.35 at y 4.0) and the corridor and rooms behind it are mapped free on the
  robot's own map, seen through the openings from outside, so no frontier is left inside and the true path never
  goes there. The run also ended at the 2400 s limit with 142 frontiers left, so the existing patrol of never-walked
  floor (`FrontierAgent._finish`) never started, and with `return_home` on it would go home first anyway. Passing
  through needs time (a longer run, patrol before going home) or a reason to go there first; the owner removed the
  route targets (D38). Owner decision needed. A longer run is unlikely to help: explored share 87.1 / 88.5 / 90.3 /
  91.1 % at 1500 / 1800 / 2100 / 2400 s while the error grew 8 -> 35 -> 39 cm (`progress.csv`).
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

- **Collision counts before 2026-12-30 are not evidence** (`core/robot.py` contact check saw only collidable shapes: the robot's Kinect, 39 of 82 scene 1 shapes). Fixed with collections that override the flag; live positive test in `PROGRESS.md` 2026-12-30. Claims of "0 contacts" in older docs (e.g. BEST_RESULT.md run 34) are unverified.
- **Headless runs from the same start pose repeat exactly** (2026-12-30): 90 deg runs 20261229_223030 and 20261229_235714 (same code) match to 0.000000 m at all 36001 steps. A repeat is not a new sample; the spread is measured with seeded replays (D3). After a scene reload the same code and start took a different route: scene 1 run 20261230_032428 differs from 223030 by up to 9.2 m.
- **Manifests before 2026-12-30 record the commit at the end of the run** (`run_telemetry.py`, `git_info()` in the manifest write): 20261229_235714 says a6be93f, a docs commit made while it ran on 55e9bd0. Fixed: the commit is read when the run starts. Do not commit code while a live run goes on.
- **Live runs are single samples.** The simulator is only sometimes repeatable (runs 19/20 matched, 29/30 diverged);
  every code change changes the route.
- **Best runs do not reproduce**: run 8 (14.7 cm, tag `run8-code`) and run 34 (11.7 cm, `best-sim-v3`; start heading now
  -1.268 vs -1.304 rad). Start pose varied between run groups for unknown reasons; check `initial_pose` in a recording
  before comparing runs.
- **Final runs were made with uncommitted changes**: `runs/20261115_001709` (commit `402227a`) and
  `runs/20261115_022940` (`cd3205e`) both record `"uncommitted_changes": true`; the exact code is not pinned.
- **Scene 2 replay is sensitive**: a 0.0006 deg/step gyro perturbation moves one replay 13.1 -> 19.1 cm. Compare
  variants on multi-seed means only.
- **Scene 1 replay is sensitive too**: holding the position for the first 9 steps of run 001709 (the robot was still)
  moved its replay 14.8 -> 20.5 cm through later loop closures. A change that touches a recording at all can move
  its ATE by several cm; check whether it touches it before reading a difference as better or worse.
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
