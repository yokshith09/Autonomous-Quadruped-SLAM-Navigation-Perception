# Tasks

Single list of open, partial, blocked and completed work. Created 2026-12-11 from the code, run folders, git history and
the older plan files (`PLAN_NEXT.md`, `PLAN_BENCHMARKS.md`, `TODO_RESCUE_ROUTE.md`, `FIXES.md`), which are kept as
history. Update this file when a task changes state; record the dated outcome in `PROGRESS.md`.

Owner decisions needed are marked **[owner]**. Tasks that need CoppeliaSim running are marked **[sim]**; ask before
starting long runs.

## Open: documentation corrections (no code change)

| # | Task | Notes |
|---|---|---|
| T1 | **[owner]** Fix the "through the building" claims in the slides and the Phase II report | Lines listed in `KNOWN_ISSUES.md` K1. Suggested wording: "reached the building's inner room through its north gap" (ours) vs "only reached the south edge" (nearest-frontier). Alternative: re-run scene 2 (T10). **Done 2026-12-30 in the report and both slide decks: "reached the inner room through the north gap; did not cross"; TC-02 now Partial (D39)** |
| T2 | Correct agent rates in README, slides and report (declared vs actual) | `KNOWN_ISSUES.md` K2. Either document actual rates (20/20/20/2/4/20/2 Hz) or change the scheduler (T13). **Done 2026-12-30 (README, report, slides show 20/20/20/2/4/20/2 Hz)** |
| T3 | Correct the failure-handling statements in README sections 9, 13, 14 | K3: every agent except Supervisor catches its own errors. **Done 2026-12-30 (README 9, 13, 14)** |
| T4 | "12 joints" -> "6 joints" in slides and report | K4 (offered, not yet accepted). **Done 2026-12-30 in the .tex files; the .drawio sources of `fig_system_architecture`, `fig_navigation_pipeline`, `fig_architecture_pipeline`, `fig_system_architecture_detailed` fixed too; their .png files still say 12 joints until exported again from draw.io (not installed here)** |
| T5 | Say that return to start was added after the final runs (or re-run, T11) | K5. **Done 2026-12-30 (README 2, 3; report FR-01, captions; slides)** |
| T6 | Report NFR-01: per-scene medians instead of "29 ms" | K6. **Done 2026-12-30 (report NFR-01 and summary: 33.8 / 22.5 ms)** |
| T7 | Slides: remove or mark as planned "video clips tagged with crime type", logging and cloud sync | K9. **Done 2026-12-30 (logging, cloud sync, clips marked "(planned)")** |
| T8 | Push the two README commits on `improve/exploration` (`62185d3`, `5edc3f9`) | Done (found pushed 2026-12-29) |
| T9 | **[owner]** Commit `scene/SearchRescueScene (1).ttt` (scene 2 cannot be run from a clean clone); decide what to do with the untracked `runs/*/rescaled.npz`, `trunc.npz`, the modified `runs/20261113_213216/truth_eval.json`, the stale root `ARCHITECTURE.md` / `archify/` / `architecture_info.json` | Done 2026-12-30: the scene was already committed (`3462a74`, 1.5 MB); the root `ARCHITECTURE.md` / `archify/` / `architecture_info.json` are committed with a "superseded" note (`6a0f15e`); `*.npz` ignored (T30); `truth_eval.json` restored (T29) |

## Open: experiments and engineering

| # | Task | State | Notes |
|---|---|---|---|
| T10 | **[sim][owner]** Scene 2: redo testing; real passage through the building | Dropped by the owner 2026-12-30 (D39) | Route v3 + required waypoints exist. Consider testing waypoint reach on a tighter radius or against map evidence, since the 0.6 m reach test on the estimated pose declared waypoints reached that the true path missed |
| T11 | **[sim]** Live run that exercises return to start | Open | Feature `c117bd5` only unit-tested |
| T12 | Pin final-run code: re-run or document the uncommitted diff behind `20261115_001709` / `20261115_022940` | Open | Both manifests say `uncommitted_changes: true` |
| T13 | Enforce or remove declared agent rates (`BaseAgent.period` is unused) | Open | Changing the schedule changes behaviour; needs replay + live check |
| T14 | Add `try/except` + `handle_error` to `SupervisorAgent.step` | Open | One-line consistency fix; affects K3 wording |
| T15 | Re-decide scene 2 submap size (8 vs 16) and robust vs plain pose graph on all scene 2 recordings together | Open | Mixed evidence (`DECISIONS.md` D12, D17) |
| T16 | Repeated live runs with confidence intervals | Open | Each final number is one run |
| T17 | Replace the direct-heading shortcut with leg-driven turning | Open | Needed before any real-robot work |
| T18 | Wider field of view or visual odometry to cut open-floor drift | Partial | 90 deg view tried (`--depth-fov 90`): acceptance up, per-match error unchanged, ATE as at 60 deg (`PROGRESS.md` 2026-12-30). Next: scan band / levelling, live test |
| T19 | Real-robot tests | Not started | Hardware not in this repo |
| T20 | Fix flaky `test_run_telemetry.py::test_overhead_estimate_is_small_and_scales` | Open | Failed 1 of 3 full-suite runs on 2026-12-11 (wall-clock assertion); passes alone |
| T21 | Score route waypoints against the true path in `truth_eval` | Open | Robot's own 0.6 m reach test on the estimated pose produced the false building claim |
| T22 | Record whether the robot ended at its return point (metric) | Open | Needed to verify FR-01 in a run |
| T23 | **[owner]** Decide which one-off report/figure generators and probes in `evaluation/` to keep | Open | List in `STATUS_AUDIT.md` section 7 |
| T24 | **[sim]** Stop-hook target: ATE < 11 cm, all accuracy > 95 %, full coverage, 0 stuck, 0 collisions | Blocked | Owner chose "Not now" (2026-12-11). Scene 2 not reachable with current sensing; scene 1 needs T18-level change or luck. See `STATUS_AUDIT.md` section 5 |

| T25 | Scene 2: explore the whole scene without relying on the operator route (route optional, D31) | Done 2026-12-30 (no crossing) | Route off (D38). Run 20261230_012455: floor 95.1 %, 13 of 15 rooms, but did not pass through the building (T10) |
| T26 | Re-verify measurement tools (telemetry, `truth_eval`, audit, ATE/F1) | Open | D32 |
| T27 | Redo benchmarks after T26 and new final runs | Done 2026-12-30 | `docs/results/FINAL_RESULTS_2026-12-30.md`; TUM rerun after F86 (`5376648`): 23.0 cm average (scene 2 settings) / 24.3 cm (scene 1 settings), in README 11.4 and `paper_comparisons_2026-12-30.md`. The 26.15 / 40.8 cm noted earlier had no saved source and are withdrawn |
| T28 | **[owner]** Decide on remote control: run program on another machine, and/or add an operator goal/teleop channel | Open question | Not implemented today (`DECISIONS.md` B2) |
| T29 | Restore `runs/20261113_213216/truth_eval.json` | Done 2026-12-30 | Restored in the main checkout with `git checkout --` (scene 1 truth again); the scene 2 re-score was kept outside the repo |
| T30 | Keep large replay files out of git | Done 2026-12-11 | `runs/*/rescaled.npz`, `runs/*/trunc.npz` (87-264 MB, over GitHub's 100 MB limit) added to `.gitignore` |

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
