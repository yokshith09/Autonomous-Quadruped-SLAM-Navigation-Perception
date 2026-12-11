# Status audit

Audit date 2026-12-11, code at commit `5edc3f9` (branch `improve/exploration`). Read-only: no application code changed.

**Evidence used:** source code (`main_agentic.py`, `agents/`, `core/`, `evaluation/`, `config/`), the test suite (run
three times on 2026-12-11), run folders (`runs/*/manifest.json`, `agents.csv`, `trajectory.csv`, `REPORT.md`), git
history and tags, and existing docs. Earlier completion claims in `PROGRESS.md`, slides, report and README were
re-checked, not trusted. Details behind many items: `ARCHITECTURE.md`, `KNOWN_ISSUES.md` (K-numbers), `DECISIONS.md`
(D-numbers).

**Scope note:** the project has no web UI, no database and no external network API. "UI" here is the optional OpenCV
HUD; the only integration is CoppeliaSim over the ZMQ remote API. Nothing that needs the simulator could be re-run during
this audit (CoppeliaSim was not running); simulator behaviour is judged from recorded runs.

**Test result:** `python -m pytest -q tests` -> 91 passed on two runs; **one run failed**
`tests/test_run_telemetry.py::test_overhead_estimate_is_small_and_scales` (wall-clock timing assertion, passed 3/3 when
re-run alone). The suite has a flaky test.

Priority: **Critical** = a delivered claim is false or a deliverable is at risk; **High** = needed for the project's
stated goals; **Medium** = quality / maintainability; **Low** = nice to have.

---

## 1. Completed (implemented and verified)

| Feature / task | Current implementation | Evidence | Remaining problems | Dependencies | Priority of remaining work |
|---|---|---|---|---|---|
| Message bus | Latest-value store + synchronous callbacks, lock, callback errors caught | `agents/bus.py:96-128`; `test_message_bus` | None found | — | Low |
| Perception: depth -> 2D scan | Pinhole back-projection, self-mask 0.22 m, scan band 0.04-0.60 m, obstacle band to 0.20 m | `core/sensors.py`, `perception_agent.py`; `test_tabletop_is_scan_structure_but_not_an_obstacle`; ~629 pts/scan in `runs/20261115_001709/agents.csv` | — | — | Low |
| Drop (floor-edge) detection | Floor ahead checked; virtual wall added to map only | `perception_agent.py:9-23`; `test_drop_ahead_is_seen_and_walled_off` | Tested in sim only | — | Low |
| SLAM front end | Point-to-line ICP vs keyframe submap, odometry gate, degeneracy filter | `core/slam.py`; 13 tests in `test_slam_accuracy.py`; ablation `docs/results/benchmarks_ablation_robustness.md` | Accuracy limits (section 3) | — | — |
| Loop closure + robust pose graph | Gated closures, cap 0.50 m, DCS solve | `core/slam.py:292-`, tests for gating/rotated keyframe; 97 closures in scene 1 final run | — | — | — |
| Gyro stand-still calibration | Bias measured during `CALIBRATE` (scene 2: 62 s) | `slam_agent.py:36-97`; `test_gyro_bias_is_measured_while_standing_still`, `test_position_is_held_while_standing_still` | — | Scene profile | — |
| Occupancy mapping, rooms, doorways | Log-odds grid 5 cm, Numba ray-cast, watershed rooms | `core/grid.py`, `mapping_agent.py`; `test_room_segmentation`, `test_compiled_raycast_matches_python`; F1 88.8 % scene 1 | — | — | — |
| Frontier exploration | Standoff viewpoints, retirement by place, doorway failure limit, nearest baseline | `frontier_agent.py`; ~25 frontier tests; floor 94.2 / 85.8 % in final runs | Function size (section 6) | — | Medium |
| Operator route with required waypoints | Ordered waypoints, path-length progress, optimistic planning, required = 300 s patience | `frontier_agent.py:71-74, 807-`; `test_operator_route_*`, `test_required_route_waypoint_is_not_skipped_as_blocked`; 59/70 waypoints in scene 2 | Reach test uses estimated pose (see section 3) | — | High |
| A* planning | 8-connected, 0.20 m clearance, 0.15 m narrow mode, smoothing, hysteresis | `core/planner.py`, `planning_agent.py`; `test_planner_*`, `test_narrow_gap_opens_only_with_the_narrow_setting`; 226 paths, 0 unreachable (scene 1) | — | — | — |
| Stall watchdog and recovery | Progress + hip-load stall detection, 70 deg turn-away, `ROBOT_STUCK` | `locomotion_agent.py`; `test_blocked_legs_are_felt...`, `test_recovery_turns_away...`, `test_detour_is_progress_not_stuck` | Still 1 / 5 stuck events in final runs (all recovered) | — | Medium |
| Tipped-robot detection | Stops legs, map ignores camera | `test_tipped_robot_stops_and_map_ignores_camera` | — | — | Low |
| Collision-free navigation (sim) | Clearance + contact memory; collisions scored by simulator contact check | `metrics.json` of both final runs: 0 collisions | Measured on one run per scene | — | — |
| Run telemetry and report | Per-run manifest, metrics, per-agent CSV, trajectory, REPORT.md | `evaluation/run_telemetry.py`, `report.py`; 9 tests; every run folder | Flaky overhead test | — | Medium |
| Ground-truth isolation | GT only for scoring; audit checks source + bus + trajectory | `evaluation/audit.py`; 4/4 checks pass on `runs/20261115_022940` (run 2026-12-11) | Start pose taken from simulator (K section 2) | — | — |
| SLAM replay | Offline re-run of a recording, matches live to 0.01 cm | `evaluation/slam_replay.py`; `PROGRESS.md` | Needs local `recording.npz` | Local recordings | — |
| Benchmarks on identical data | Odometry, BreezySLAM, Cartographer, ablation, noise, TUM Pioneer, nearest-frontier | `evaluation/{baselines,cartographer_bench,ablate,noise_stage,tum_pioneer,exploration_compare}.py`; `docs/results/benchmarks_*.md`; nearest runs `runs/20261115_*_nearest_*` | BreezySLAM/Cartographer need external installs; not in `requirements.txt` | Docker, BreezySLAM build | Low |
| Scene profiles | File name selects `config/scenes/<name>.json` | `main_agentic.py:51-63, 219-241, 300-308` | Silent fallback to defaults; scene 2 file untracked | — | High (file) |
| Phase II report, slides, README | LaTeX report + deck, README rewrite | `docs/report_phase2/`, `README.md` | Contain false claims (section 3, item "Documentation") | — | Critical |

## 2. Partially completed

| Feature / task | Current implementation | Evidence | Missing work | Dependencies | Priority |
|---|---|---|---|---|---|
| Return to start after exploration (FR-01) | `_finish()` sends robot to start pose and stops | `frontier_agent.py:332-354`, `main_agentic.py:304-305`; `test_returns_to_start_point_after_exploration` | **No live run with it**: added in `c117bd5` (2026-11-15 13:08), after both final runs (00:17, 02:29). Only 2 later run folders exist, both aborted without reports | CoppeliaSim | Critical (claimed as delivered) |
| Scene 2 operator route through the building | Route v3, required waypoints 1-4 | `config/scenes/searchrescuescene.json`; run `20261115_022940` | Building **entered, not crossed** (K1); 11 of 70 waypoints missed; 5 stuck events | CoppeliaSim, untracked scene file | High |
| Knowledge graph / supervisor | Rooms, doorways (by place), entities, timeline exported per run | `supervisor_agent.py`, `knowledge_graph.py`; `test_supervisor_doorways_by_place_with_real_rooms` | Entities are unlabelled obstacle blobs; some doorway/room data placeholder (F28, F29) | Recognition model | Medium |
| Real-time operation (NFR-01) | 20 Hz stepped loop | `agents.csv`: median step 33.8 / 22.5 ms | p95 140 / 160 ms exceeds the 50 ms tick; 30-min run takes ~52 min wall | — | Medium |
| Reproducibility | Replay exact; robot RNG seeded | `core/robot.py:78`; replay checks | Final runs made with **uncommitted changes** (`manifest.json`: `"uncommitted_changes": true`, commits `402227a`, `cd3205e`); best runs 8 and 34 not reproducible; single live run per scene | — | High |
| Measurement spec R1-R15 | Telemetry, metrics, ablation, replay | `OBJECTIVES.md` | R4 (mapping/frontier/planning contributions) and R11 (unbounded in-memory recording, ~3 GB peak at baseline) partly done | — | Low |
| Test coverage | 91 tests, no simulator needed | `tests/` | `main_agentic.py`, `core/robot.py`, simulator paths untested; one flaky timing test | — | Medium |

## 3. Completed but improper

| Feature / task | Problem | Evidence | Fix needed | Dependencies | Priority |
|---|---|---|---|---|---|
| **Documentation: building claim** | Slides and report say the robot passed through the building; true path shows it did not (K1) | `runs/20261115_022940/trajectory.csv`; `G040_ppt_ordered.tex`, `Phase2_Report.tex` | Reword or re-run (TASKS T1/T10) | Owner decision | **Critical** |
| **Documentation: agent rates** | Declared 10/10/10/1/5/20/2 Hz reported everywhere; actual 20/20/20/2/4/20/2 Hz | `main_agentic.py:353-433`; `agents.csv` call counts | Correct docs or enforce rates (T2/T13) | — | High |
| **Documentation: failure handling** | README says only Frontier catches errors; actually all but Supervisor do | `agents/*_agent.py` step bodies | Correct README (T3) | — | High |
| **Documentation: joints, return to start, 29 ms** | "12 joints" (6), return to start shown as in final results, "median 29 ms" (33.8 / 22.5) | `core/robot.py:54-60`; K4-K6 | T4-T6 | — | High |
| Route waypoint "reached" test | Tested on the **estimated** pose within 0.6 m, so drift can mark a waypoint reached that the robot never got to; this produced the false building claim | `frontier_agent.py:71`; true closest approach 0.61 m with estimate error of tens of cm | Tighter radius, or require map evidence / time in the target area; report true-path reach in `truth_eval` | — | High |
| Agent scheduling | `update_rate_hz` / `period` unused; schedule is hard-coded modulo in `main()`; telemetry reports declared rate as `rate_hz` | `agents/base.py:13`, `main_agentic.py:401, 415, 432`, `run_telemetry.py:276` | Enforce in one place or report effective rate | — | Medium |
| Error isolation | `handle_error` only logs (no restart/threshold); Supervisor not wrapped, so its exception ends the run; ~15 broad `except` in `main_agentic.py`, several silent | `agents/base.py:32-37`, `supervisor_agent.py:67`, `main_agentic.py:48, 96-108, 507, 531, 563-567` | Wrap Supervisor; surface error counts; narrow silent handlers | — | Medium |
| Locomotion turning | Heading set directly with `setObjectOrientation` (simulation shortcut F23) | `core/robot.py:129-143`, `locomotion_agent.py:195, 338` | Leg-driven turning before any hardware work | Gait work | High (for real robot) |
| Leg odometry | Lookup curve x per-scene scale; no lateral term | `core/robot.py:26-30` | Kinematic odometry or measured lateral term | — | Medium |
| CLI | `parse_known_args` silently ignores misspelt flags; `--closed-loop-slam` is a no-op | `main_agentic.py:158-181` | `parse_args`; remove no-op flag | — | Low |
| Connection failure | Prints and returns False; process exits 0 | `main_agentic.py:195-197` | Non-zero exit | — | Low |
| Flaky test | Wall-clock timing assertion fails intermittently | `test_run_telemetry.py::test_overhead_estimate_is_small_and_scales` (1 failure in 3 full runs, 2026-12-11) | Loosen or make deterministic | — | Medium |

## 4. Pending (not implemented)

| Feature / task | Evidence of absence | Dependencies | Priority |
|---|---|---|---|
| Object / scene recognition in the robot loop (FR-06, FR-07 on the robot) | No model code in repo; separate repository, not integrated | Team model, camera stream | Medium (course plan) |
| Event trigger, decision stage | No code | Recognition | Low |
| Tamper-evident logging (hashed map log, ROI clips), cloud sync | No code; slides draw them as parts (K9) | — | Low (fix slides: High) |
| Battery-aware return | No battery model | — | Low |
| Global localisation (unknown start) | Start pose read from simulator | — | Low |
| Repeated live runs with confidence intervals | One run per scene | CoppeliaSim time | High |
| Real-robot tests | Not started | Hardware, leg-driven turning | Medium |
| Fix-register items never closed: F3 part 2, F5, F7, F8, F10, F11, F13, F16-F22, F28, F29, F33 | Not recorded as done; status beyond that UNCLEAR | — | Low until triaged |

## 5. Blocked

| Task | Blocked by | Priority |
|---|---|---|
| Scene 2 re-runs (building crossing, return-to-start check) from a clean clone | `scene/SearchRescueScene (1).ttt` untracked; needs commit (owner) | High |
| Any live run | CoppeliaSim must be open with the scene loaded; owner chose "Not now" for fix runs on 2026-12-11 | High |
| Correcting slides/report building claim | Owner decision: reword vs re-run (T1) | Critical |
| Replays / baselines on the final runs from another machine | `recording.npz` git-ignored; only local + `E:\project_phase1\best_results_backup` | Medium |
| Pushing README commits | Owner approval (T8) | Medium |
| Target "ATE < 11 cm, all accuracy > 95 %, full coverage, 0 stuck" (stop-hook goal) | Scene 2: not reachable with current sensing over 40 min (`PROGRESS.md` 11-15 analysis). Scene 1: best recorded 11.7 cm / F1 95.9 % not reproducible; current code 14.8 cm / F1 88.8 %. Needs front-end change (wider view / visual odometry) per `DECISIONS.md` lesson, plus live runs | High |

---

## 6. Overlooked requirements and missing features

- **True-path verification of route goals.** `truth_eval` scores the map and ATE but not whether route waypoints were
  truly reached; the robot's own log decides. This is how the building claim went unnoticed.
- **Effective scheduling rates** are never measured as rates; `agents.csv` prints the declared value next to call counts.
- **Code pinning for results.** Runs record `uncommitted_changes: true` without saving the diff; final results cannot be
  tied to exact code.
- **Mission-end verification.** No metric records whether the robot ended at its return point.
- **Error budget.** No alarm when an agent's `error_count` grows; a silently failing agent would only show in `agents.csv`.

## 7. Duplicate, outdated or unnecessary implementations

- **Report/figure generators overlap**: `phase2_report.py`, `project_report.py`, `results_pdf.py`, `baseline_pdf.py`,
  `docx_export.py`, `make_figures.py`, `report_figures.py`, `report_figure_{system,system_detailed,flow,pipeline}.py`,
  `phase2_diagrams.py`. Several have no references outside themselves (name grep): `make_figures`, `report_figures`,
  `report_figure_flow`, `report_figure_pipeline`, `report_figure_system_detailed`, `scene_figure`. They are one-shot
  document builders, not dead code in the runtime path; whether to keep them is an owner call.
- **One-off probes**: `icp3d_probe.py`, `stall_probe.py`, `floor_calibration.py` (studies already concluded).
- **Duplicated steering block** in `locomotion_agent.py:195` and `:338`.
- **Outdated documents**: `docs/results/PROJECT_REPORT.pdf/.docx`, `RESULTS.pdf`, `DIAGNOSTIC_REPORT.pdf`, `docs/images/*`
  (October baseline); untracked root `ARCHITECTURE.md`, `architecture_info.json`, `archify/` (2026-11-13 tool output);
  old routes kept inside `searchrescuescene.json`; long change log in its `note` field.
- **Untracked run leftovers**: `runs/20261114_020426/{rescaled,trunc}.npz`, `runs/20261114_030424/rescaled.npz`; aborted
  run folders `runs/20261115_233908`, `runs/20261115_234000`.
- `--closed-loop-slam` flag (always true).

## 8. Architectural weaknesses and technical debt

- `main()` is 565 lines (loop, recording, metrics, HUD, shutdown, reporting inline); `select_frontier` 356 lines;
  `LocomotionAgent.step` 256 lines. Hard to test (no tests for `main_agentic.py`).
- Scheduling lives in `main()`, not in agents or the bus; agents' declared rates are decorative.
- Scene 1 defaults are in code (map window, room sweep), scene 2 in JSON: two configuration mechanisms.
- Simulator coupling: `core/robot.py` mixes gait, sensor models (gyro, odometry) and scoring helpers (`contact()`).
- Accuracy ceiling is architectural: 60 deg sliced depth camera; in scene 2 only ~26 % of scans match. Further tuning
  was shown not to help (`DECISIONS.md` section C).
- Known algorithmic ceilings marked in code: BFS wavefront (`frontier_agent.py:204`), harmonic-chain pose graph
  (`core/slam.py:545`).
- Encoding debt: UTF-8 BOM in `agents/*.py`; mojibake in some prints and `PROGRESS.md` headings.

## 9. Do the features work together?

| Integration | Verdict | Evidence |
|---|---|---|
| Perception -> SLAM -> Mapping -> Frontier -> Planning -> Locomotion over the bus | **Works** in both scenes | Final runs: 0 agent errors on 36 001 steps (`agents.csv`), maps F1 88.8 / 67.1 %, 0 collisions |
| Scene profile -> agents/planner/robot | Works | `[SCENE]` line, scene 2 settings visible in run behaviour (calibration, route) |
| Frontier route logic <-> SLAM accuracy | **Fragile**: route progress and "reached" use the estimate; SLAM drift (28.8 cm) corrupts route bookkeeping | K1 |
| Exploration end -> return to start | **Unverified live** | Section 2 |
| Supervisor <-> Mapping doorways | Works (by place) | Test + 11 rooms in graph (scene 1) |
| Recording -> replay -> baselines | Works | Replay exact; benchmarks produced |
| Audit / truth scoring -> REPORT.md | Works | Audit 4/4 pass on final scene 2 run |
| Docs <-> code | **Inconsistent** | Section 3 documentation rows |

## 10. Recommended next tasks, in dependency order

1. **Owner decision on the building claim** (T1): reword now, or re-run first. Everything in the slides/report depends on it.
2. **Correct the documentation** (T1-T7): building, agent rates, failure handling, 6 joints, return to start timing,
   29 ms. No code, no simulator.
3. **Commit the scene 2 file and push the README commits** (T8, T9): unblocks scene 2 runs from a clean clone.
4. **Small code-quality fixes before any new run** (owner approval needed, application code): wrap `SupervisorAgent.step`
   (T14), fix the flaky overhead test, record the git diff in the run manifest when the tree is dirty (T12), add a
   true-path waypoint-reach check to `truth_eval`.
5. **Live verification runs** (needs CoppeliaSim, ~50 min each): one run per scene on committed code, showing return to
   start (T11) and pinning final numbers.
6. **Scene 2 building crossing** (T10): tighter or evidence-based waypoint reach, then a fix-run loop.
7. **Accuracy beyond the current ceiling** (T18): wider field of view or visual odometry; only then is "ATE < 11 cm, all
   accuracy > 95 %" plausible over full runs.
8. Repeated runs with confidence intervals (T16); then sim-to-real items (T17, T19).

## Five most important next actions

1. Decide and fix the false "passed through the building" claim in slides and report (Critical).
2. Correct the other documentation errors: agent rates, failure handling, 6 joints, return-to-start timing (High).
3. Commit `scene/SearchRescueScene (1).ttt` and push the README commits (High, unblocks runs).
4. Make results traceable: committed code for every reported run, true-path waypoint check, Supervisor error wrapper,
   fix the flaky test (High).
5. Do one live run per scene on committed code that ends with return to start, and use it as the verified final result
   (High).
