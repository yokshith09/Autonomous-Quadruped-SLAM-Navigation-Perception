# Tasks

Single list of open, partial, blocked and completed work. Created 2026-12-11 from the code, run folders, git history and
the older plan files (`PLAN_NEXT.md`, `PLAN_BENCHMARKS.md`, `TODO_RESCUE_ROUTE.md`, `FIXES.md`), which are kept as
history. Update this file when a task changes state; record the dated outcome in `PROGRESS.md`.

Owner decisions needed are marked **[owner]**. Tasks that need CoppeliaSim running are marked **[sim]**; ask before
starting long runs.

## Open: documentation corrections (no code change)

| # | Task | Notes |
|---|---|---|
| T1 | **[owner]** Fix the "through the building" claims in the slides and the Phase II report | Lines listed in `KNOWN_ISSUES.md` K1. Suggested wording: "reached the building's inner room through its north gap" (ours) vs "only reached the south edge" (nearest-frontier). Alternative: re-run scene 2 (T10) |
| T2 | Correct agent rates in README, slides and report (declared vs actual) | `KNOWN_ISSUES.md` K2. Either document actual rates (20/20/20/2/4/20/2 Hz) or change the scheduler (T13) |
| T3 | Correct the failure-handling statements in README sections 9, 13, 14 | K3: every agent except Supervisor catches its own errors |
| T4 | "12 joints" -> "6 joints" in slides and report | K4: report figure done 31 Dec (owner: report only, no PDF rebuild); slides open |
| T5 | Say that return to start was added after the final runs (or re-run, T11) | K5 |
| T6 | Report NFR-01: per-scene medians instead of "29 ms" | K6 |
| T7 | Slides: remove or mark as planned "video clips tagged with crime type", logging and cloud sync | K9 |
| T8 | Push the two README commits on `improve/exploration` (`62185d3`, `5edc3f9`) | Done (found pushed 2026-12-29) |
| T9 | **[owner]** Commit `scene/SearchRescueScene (1).ttt` (scene 2 cannot be run from a clean clone); decide what to do with the untracked `runs/*/rescaled.npz`, `trunc.npz`, the modified `runs/20261113_213216/truth_eval.json`, the stale root `ARCHITECTURE.md` / `archify/` / `architecture_info.json` | Check file size before committing the scene |

## Open: experiments and engineering

| # | Task | State | Notes |
|---|---|---|---|
| T10 | **[sim][owner]** Scene 2: redo testing; real passage through the building | Open; scene 2 declared not completed (D30) | Route v3 + required waypoints exist. Consider testing waypoint reach on a tighter radius or against map evidence, since the 0.6 m reach test on the estimated pose declared waypoints reached that the true path missed |
| T11 | **[sim]** Live run that exercises return to start | Open | Feature `c117bd5` only unit-tested |
| T12 | Pin final-run code: re-run or document the uncommitted diff behind `20261115_001709` / `20261115_022940` | Open | Both manifests say `uncommitted_changes: true` |
| T13 | Enforce or remove declared agent rates (`BaseAgent.period` is unused) | Open | Changing the schedule changes behaviour; needs replay + live check |
| T14 | Add `try/except` + `handle_error` to `SupervisorAgent.step` | Open | One-line consistency fix; affects K3 wording |
| T15 | Re-decide scene 2 submap size (8 vs 16) and robust vs plain pose graph on all scene 2 recordings together | Open | Mixed evidence (`DECISIONS.md` D12, D17) |
| T16 | Repeated live runs with confidence intervals | Open | Each final number is one run |
| T17 | Replace the direct-heading shortcut with leg-driven turning | Open | Needed before any real-robot work |
| T18 | Wider field of view or visual odometry to cut open-floor drift | Open | Main accuracy limit (`KNOWN_ISSUES.md` section 3) |
| T19 | Real-robot tests | Not started | Hardware not in this repo |
| T20 | Fix flaky `test_run_telemetry.py::test_overhead_estimate_is_small_and_scales` | Open | Failed 1 of 3 full-suite runs on 2026-12-11 (wall-clock assertion); passes alone |
| T21 | Score route waypoints against the true path in `truth_eval` | Open | Robot's own 0.6 m reach test on the estimated pose produced the false building claim |
| T22 | Record whether the robot ended at its return point (metric) | Open | Needed to verify FR-01 in a run |
| T23 | **[owner]** Decide which one-off report/figure generators and probes in `evaluation/` to keep | Open | List in `STATUS_AUDIT.md` section 7 |
| T24 | **[sim]** Stop-hook target: ATE < 11 cm, all accuracy > 95 %, full coverage, 0 stuck, 0 collisions | Blocked | Owner chose "Not now" (2026-12-11). Scene 2 not reachable with current sensing; scene 1 needs T18-level change or luck. See `STATUS_AUDIT.md` section 5 |

| T25 | Scene 2: explore the whole scene without relying on the operator route (route optional, D31) | Open | Owner decision 2026-12-11 |
| T26 | Re-verify measurement tools (telemetry, `truth_eval`, audit, ATE/F1) | Open | D32 |
| T27 | Redo benchmarks after T26 and new final runs | Open | D33; old tables are history |
| T28 | **[owner]** Decide on remote control: run program on another machine, and/or add an operator goal/teleop channel | Open question | Not implemented today (`DECISIONS.md` B2) |
| T29 | Restore `runs/20261113_213216/truth_eval.json` | Open | Working copy was overwritten with a scene 2 re-score of this scene 1 run (scene truth `scene_truth_searchrescuescene.json`, 0 objects); left uncommitted on 2026-12-11. `git checkout -- runs/20261113_213216/truth_eval.json` restores it |
| T30 | Keep large replay files out of git | Done 2026-12-11 | `runs/*/rescaled.npz`, `runs/*/trunc.npz` (87-264 MB, over GitHub's 100 MB limit) added to `.gitignore` |

Robot port (branch `limo-ros2` only): tasks L1-L11 in `LIMO_ROS2_PORT.md`. Done 2026-12-11: L3-L7 (adapter, safety, lidar perception, locomotion, profile) and L10, rehearsed on a mock robot. Next: L1-L2 on the real robot (`LIMO_RUNBOOK.md` steps 1-5), then L6 live, L8, L9, L11.

LIMO robot, 21 Dec 2026: O1-O5, O7 and O8 of `HANDOFF_ANTIGRAVITY.md` are addressed in code and in simulation, O6 (people)
partly. Open: **[owner]** robot runs S1-S6 with tape measurements, then the before/after table with
`python -m evaluation.limo_results runs/<id> ...`.
22 Dec 2026: three robot runs of `8c1c19d` evaluated (no room entered), causes corrected, see
`docs/results/limo_rebuild_2026-12-21.md` sections 5-7. Open: **[owner]** robot runs of the corrected version (first
0.15 m/s, then 0.25 m/s); processor load and Wi-Fi during a run (slow ssh).
22 Dec 2026 (afternoon): robot runs 110958 / 112426 of `676b07b` evaluated (rover pushed, rooms left at once, slow ssh =
Wi-Fi); room by room, small-thing margin and live page corrected, section 8-9 of the same file. Open: **[owner]** robot
runs of this version: 0.25 m/s with `--max-time 600` (all rooms), then 0.25 m/s with 300 s; tape the end position.
22 Dec 2026 (evening): runs 134742 / 135921 of `e2a5d01` evaluated (section 10). Open: chair star bases (not solved);
**[owner]** robot run of the held-curve / back-off version.
22 Dec 2026 (night): runs 151556, 154200, 161134 evaluated (sections 11-13). Pushed, not yet on the robot: `836ea99`
(longer way round to a room), `2658ea9` (no room or target where it was boxed in). LIMO simulator (`evaluation/limo_sim.py`)
open items: L-S1 add worlds for the robot-run failures: done 29 Dec as `pocket` (results section 14), but no simulated run
reaches the "given up twice" back-off yet; L-S6 withdrawn (29 Dec: the simulated body does back off after a touch; the
stall comes from the robot's own marks around it); bump marks of a place touched twice are kept: done 29 Dec (`f322a91`); L-S7 no back-off when boxed in on the way home
(`not force_return`); L-S8 rooms behind a half-open door not entered: withdrawn 30 Dec (simulator bug: `pocket` walls lay outside the simulator grid; fixed, room 2 entered 4 of 4); L-S2 the 9 cm box grazed in `doors` (1 of 4 runs); L-S3 chair
wheels no sensor sees (`laboffice`, 2 touches in 1 of 4 runs); L-S4 the hall left unexplored when rooms take the time
(rooms-first order); L-S5 passing 5 mm beside things (EXEC_MARGIN) along door edges. **[owner]** next robot run, aisle gap
measurement, memory between runs (yes/no).
30 Dec 2026: robot run 144914 of `217a4f5` evaluated (results section 18): back at start, 72.4 m2 covered, 2 bumps,
longest stall 23 s. Open: L-S9 aisle dead end too narrow to turn in (75 s lost; the next run's log names the blocking
marks); L-S10 floor under table blocks mapped free and chosen as target 5 times (fix not chosen yet: remember a target
given up at a camera mark for the whole run, or no target on lidar-only floor among legs). **[owner]** next runs:
`--max-time 1200` (whole lab), 3 repeats with the final code, scenarios (half-open door, a person, chairs in the aisle,
tight start), one other area; tape the end distance, count touches on video.
30 Dec 2026 (evening): robot run 164915 of `303b09b` evaluated (results section 19): exploration finished by itself
at 725 s ("no uncovered floor left that can be reached"), home 0.04 m at 792 s, 98.2 m2 covered, 0 bumps, 0 near-body
scans, longest stall 18.3 s. L-S9: no back-out ran, so the new back-out direction is still untested on the robot. L-S10:
no target left unreached in the table hall this run, but no code changed for it: still open. **[owner]** next (31 Dec):
2 repeats of `303b09b` at `--max-time 900` from the same spot, one run from another start pose, scenarios (person,
chair in the aisle, half-open door); tape the end distance, count touches on video. Then the crime-detection model.

Full classified audit (completed / partial / improper / pending / blocked) and dependency order: `STATUS_AUDIT.md`.

## Not implemented (course pipeline stages outside this repo's scope so far)

Scene understanding integrated with the robot camera; event trigger; decision; tamper-evident logging (hashed map log,
region-of-interest clips); cloud sync; battery-aware return (20 % battery). Semantic frontier selection depends on the
team's recognition model. Source: `OVERVIEW.md`, memory `project_context`.

## Ideas recorded but not started (`RESEARCH.md`)

Hybrid point-to-plane/point-to-point ICP; self-similarity check for closures (MapClosures); line-to-line constraints;
room-order TSP; stagnation detection; heading-independent visual place check; gait stance-phase fix. Check
`DECISIONS.md` section C first: related ideas were rejected.

## Fix register items never closed (`FIXES.md`)

F3 part 2 (stable room labels), F5 (gait redesign), F7/F8 (RPE, wall accuracy targets), F10, F11, F13 (loop p95),
F16-F22, F23 (heading shortcut = T17), F28 (object recognition), F29 (knowledge-graph placeholders), F33 (map noise
sealing rooms). Status of each beyond "not recorded as done" is UNCLEAR; check `FIXES.md` before working on one.

## Completed (milestones; details in `PROGRESS.md`)

| Date | Done |
|---|---|
| 2026-10-11 | Ground-truth odometry leak removed; earlier numbers voided |
| 2026-10-24 | Honest baseline run `20261024_210638` (tags `baseline-code-run1`, `baseline-v1`) |
| 2026-11-02 to 11-14 | Fixes F1-F83 (exploration, SLAM, gait, contact handling, rescue scene support) |
| 2026-11-14 | Scene 1 best run 34 (`best-sim-v3`); scene 2 runs 9-19 (`rescue-best-v1`); results frozen (`final-multi-env-v1`) |
| 2026-11-14/15 | Benchmarks 3a-3g: odometry, BreezySLAM, ablation, robustness, Cartographer, TUM Pioneer, nearest-frontier |
| 2026-11-15 | Final runs: scene 1 `20261115_001709`, scene 2 `20261115_022940`; nearest-frontier runs; A/B of run 34's code; return-to-start feature; tag `final-multi-env-v2` |
| 2026-11-15/16 | Phase II report, architecture figures, slides (final order for five speakers) |
| 2026-11-18 | README rewritten; building claim corrected in README |
| 2026-12-11 | Project knowledge base (`CLAUDE.md`, this folder) |
31 Dec 2026: robot runs 142654 / 144600 of `303b09b` evaluated (results section 20). Fixed after them (not yet on the
robot): doorway recheck no longer forgets star-base arm marks near a thin post. Open: L-S10 (144600 stalled under a
table), L-S5 (1.7 cm wall graze), revisits of a cluttered passage (rooms given up "for now" chosen again), L-S9.
**[owner]** copy the code to the robot; tape widths and the stool / chair base radius; battery voltage before and after
(`ros2 topic echo /limo_status --once`); repeat runs.
31 Dec 2026 (night): look-before-driving rule (D42, results section 22), simulator only: touch steps 292 -> 8 in 44 runs.
**[owner]** robot runs of this version (it replaces `9ac6258` for the repeats).
L-S10 (31 Dec): in the repaired simulator world the robot never drives under a table (0 s in 8 seeds); the robot case
(open table among chair runners, run 144600) is not simulated: decide from the next robot runs.
