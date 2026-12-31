# Progress tracker

What is done and what is not, updated after every step. Fix details and evidence live in `FIXES.md`; the rules live in
`IMPROVEMENT_PROTOCOL.md`. Branch for all work: `improve/exploration`. `main` changes only with the owner's approval.

_Last updated: 2026-12-11. The sections below are a dated history and are kept as written; where a later entry
corrects an earlier one, the correction is at the end. Open work: `TASKS.md`. Known errors in older claims:
`KNOWN_ISSUES.md` section 1._

## Current state (2026-12-11)
- Code: seven-agent navigation stack, final form on branch `improve/exploration` (last code change `c117bd5`, return to
  start, 2026-11-15). 91 tests pass.
- Final results: scene 1 `runs/20261115_001709`, scene 2 `runs/20261115_022940` (tag `final-multi-env-v2`); all planned
  benchmarks done. Phase II report and slides written; README rewritten 2026-11-18.
- No simulator work since 2026-11-15. Open items: documentation corrections (building claim, agent rates, failure
  handling, joint count), scene 2 building crossing, a live run with return to start.

_The "Goal" table and "Plan" below are from 2026-11-07 (scene 1 era)._

## Goal
The robot explores **every room** of an unknown building on its own (no map, no prior knowledge), **remembers** what it has
covered and **never goes back** to an area or frontier it has already seen, builds an **accurate map**, knows **where it
is** with small error, and **detects the objects** in each room.

| Goal part | Measured by | Baseline | Target | Fixes |
|---|---|---|---|---|
| All rooms explored, mission ends by itself | Rooms visited / mission complete | 6 of 8, timeout | 8 of 8, MISSION_COMPLETE | F1, F2, F33, F3, F4 |
| No revisits | Path walked after coverage plateau; room entries per room | 46 %; 2.25 | < 10 %; about 1 | F1, F2, F3, F6 |
| Remembers covered areas | Retired frontiers never re-chosen; room labels stable | not tracked | 0 re-chosen | F2, F3 |
| Localization | ATE; RPE | 31 cm; 7.4 % | <= 15 cm; <= 3 % | F16, F7, F9 |
| Mapping | Wall accuracy; precision vs the real scene | 10.6 cm; 73.9 % | <= 5 cm; >= 85 % | F8, F33 |
| Object detection | Precision of detected objects | 21 % | >= 80 % | F28, F29 |
| Runs in real time | Real-time factor | 0.32 | >= 1 | F12, F13, F14 |

## Plan (one step at a time: diagnose, fix, verify against the baseline, record here)
1. Profile (F12) and live-verify F1, F2. Done; F3 part 1 added after the first live check.
2. **Localization first** (run 2 showed pose drift, not frontier logic, now stops exploration): F16 then F7, F9:
   which SLAM part adds the error, why 73 % of scan matches are rejected; cut ATE and RPE. Then F8 walls.
3. F33 (map noise seals rooms), F3 part 2 (stable room labels): all 8 rooms reachable, each entered once.
4. F13, F14, F5: stalls and speed.
5. F28, F29: object detection from the colour image; real knowledge graph.

## Done
| Date | What | Where / evidence |
|---|---|---|
| 2026-10-24 | Baseline run measured (1800 s, 6 of 8 rooms) | `runs/20261024_210638/`, tag `baseline-code-run1` |
| 2026-10-25 | Results, diagnostic, comparison and project report (PDF, Word) | `docs/results/` |
| 2026-11-01 | Repo cleanup, README, baseline tags, `compare_runs` tool, progress curve per run | tags `baseline-v1`, `baseline-code-run1` |
| 2026-11-01 | Tool attribution lines removed from all commit messages (history rewrite, force-pushed) | 0 trailers on every branch; GitHub API contributors = owner only; sidebar confirmed clean by the owner 2026-11-03 |
| 2026-11-02 | Diagnosis of result 1 (mission never completes) and 2 (wasted exploration) | `FIXES.md` F1, F2, F33 |
| 2026-11-02 | **F1, F2 implemented** (observable-frontier check; retirement by frontier cell, never cleared) | commit `1b37f3f`; offline: old code repeats one target 298/300 times, new code completes in 3 decisions; 2 new tests fail on old code, pass on new |
| 2026-11-07 | **Profiling (F12)**: ray-casting about 40 % of loop time, simulator calls about 30 %, SLAM 10 %, headless HUD 9 % | run `20261107_003107`; `FIXES.md` F12 |
| 2026-11-07 | **F14 part 1**: ray-casting 1.33x faster, map bit-identical; HUD frontiers only on HUD frames | commits `3f38a34`, `638ea9b` |
| 2026-11-07 | **First live check of F1, F2**: failed. Livelock from 660 s: active room alternated 4 / 6 twenty times, one target picked 19 times (stopped at 930 s) | run `20261107_004151`, `runs/live_f1f2.log` |
| 2026-11-07 | **F3 part 1 implemented**: an unfinished room is never abandoned on a label change | new test fails on old code, passes on new |
| 2026-11-07 | **Live run 2 (F1, F2, F3 part 1)**: exploration behaviour fixed (path after coverage plateau 46 % -> 8 %, each room entered once, no repeated targets, mission ends by itself at 1011 s; real-time factor 0.32 -> 0.51). **But** ATE 31 -> 73 cm on this route; the smeared map sealed the rest, so the completion is false (4 rooms cleared, 77 frontiers unreachable, map F1 77.7 % -> 59.7 %) | run `20261107_011529`, `compare_runs` against the baseline |

| 2026-11-07 | **F34**: target kept until reached / cleared / unreachable / stalled (was swapped every 9 s, about 0.8 m) | commit `626bd35`, 2 tests |
| 2026-11-07 | **F35**: `grid_to_world` returns cell centre (22 % of cells landed one cell off) | commit `504d636`, test |
| 2026-11-07 | **A* audit**: optimal (matches Dijkstra on the run-2 map); skips stale entries, 1.4x faster. Blue line off the robot = path drawn in SLAM coordinates, offset by the pose error | commit `c3c1dcf` |
| 2026-11-07 | **numba** ray-casting kernel: 0.17 vs 49.8 ms per update, bit-identical | commit `654650c`, test |
| 2026-11-07 | **F36 localization**: scan-to-submap + drift-bounded loop gate. Replay ATE run 2 72.9 -> 21.8 cm, baseline route 31.0 -> 23.3 cm | commit `d939b26`, 2 recordings |
| 2026-11-07 | **Live run 3 (F1-F3, F34-F36)**: 11 room labels cleared by 1260 s, ATE 32 cm at 1200 s; then heading collapse (22 deg), stopped at 1500 s | run `20261107_112958` |
| 2026-11-07 | **F37**: closures correct position only; ICP fallback bug fixed. Replay ATE 24.8 / 22.0 / 17.8 cm on three routes, heading <= 0.8 deg | commit `bb46462` |
| 2026-11-07 | **Live run 4 (F1-F3, F34-F37): mission completed by itself at 1872 s; all 7 real rooms explored (98-100 % of each room's floor seen, true path entered every room)**. vs baseline: ATE 31.0 -> 26.9 cm, RPE 7.4 -> 4.6 %, final drift 0.24 -> 0.09 %, map F1 77.7 -> 82.8 %, map accuracy 10.6 -> 7.4 cm, real-time factor 0.32 -> 0.47; 20 metrics better, 8 worse | run `20261107_125826`, `docs/results/comparison_run4.md` |
| 2026-11-07 | **Real room count**: 7 enclosed regions from the scene walls (`evaluation/room_coverage.py`); the robot's own labels reached 13 IDs. Correction: the baseline also saw 87-100 % of every real room; its '6 of 8 rooms' was a label count | `runs/*/room_coverage.json` |
| 2026-11-07 | **Live run 5 (adds F38-F40, compiled wavefront)**: completed by itself at 2186 s; all 7 real rooms explored (88-100 % of floor). vs baseline: **ATE 31.0 -> 15.3 cm**, largest error 63 -> 38 cm, final drift 0.24 -> 0.02 %, **map accuracy 10.6 -> 5.5 cm, map F1 77.7 -> 90.0 %**, precision 73.9 -> 89.5 %, frontier selection 155 -> 39 ms, real-time factor 0.32 -> 0.53; 23 metrics better, 6 worse. Still open: 47 % of walking after the coverage plateau (doorway tour, F41 fixes) | run `20261107_150823`, `docs/results/comparison_run5.md` |
| 2026-11-07 | Rejected after replay: soft-pull SLAM correction (worse on 3 of 4 routes) | not committed |
| 2026-11-07 | **Live run 6 (adds F41 doorway skip)**: all 7 real rooms 99-100 % seen, everything explored at **1604 s** (run 5: 2186 s). vs baseline: walking after coverage plateau 46 -> 29 %, ATE 31.0 -> 16.1 cm, largest error 63 -> 33 cm, map accuracy 10.6 -> 5.5 cm, precision 73.9 -> 91.6 %, real-time factor 0.32 -> 0.64, peak memory -13 %; **29 better, 3 worse** | run `20261107_161737`, `docs/results/comparison_run6.md` |
| 2026-11-07 | **Live run 7 (50 min mission, adds F42 pure-pursuit steering)**: all 7 real rooms; everything explored at 1736 s, then **idle** (found the F43 bug; stopped at 2100 s). vs baseline: **ATE 14.6 cm (target <= 15 met)**, **map accuracy 4.1 cm (target <= 5 met)**, map F1 91.7 %, real-time factor 0.59; steering turn reversals 12.7 -> 6.9 /min, yaw wobble 10.0 -> 7.9 deg/s; 28 better, 3 worse (largest error 69 cm) | run `20261107_170841`, `docs/results/comparison_run7.md` |
| 2026-11-07 | **F43 patrol after exploration** instead of idling | commit `2a9988b` |
| 2026-11-07 | **Live run 8: first full 50 min mission (adds F43 patrol)**: all 7 real rooms (98.6-100 % floor), everything explored at 1736 s, then 62 patrol targets with no idle time; patrol re-opened frontiers and exploration resumed by itself. vs baseline: **ATE 14.7 cm, map accuracy 4.4 cm, map precision 95.4 %, F1 93.4 %**, stuck events 4 -> 2, real-time factor 0.55; 25 better, 4 worse. Worse by design of the 50 min rule: path after coverage plateau 61 % (patrol walking counts as waste; metric needs redefining); peak memory 4.4 GB (recording buffer over 50 min, F15) | run `20261107_180907`, `docs/results/comparison_run8.md` |
| 2026-11-07 | **F44 doorway turning cost** (no turning round for a slightly nearer doorway behind) | commit `ff74539`, live check in next run |
| 2026-11-12 | Measurement: wasted walking counted only while exploring (run 8: 61 -> 33 %); recording streamed to disk (F15); replay uses recorded odometry; robot parts no longer scored as wall | commits `3532a2f`, `7181ecb`, `f02ea6a`, `b3e2f7e` |
| 2026-11-12 | Live runs 9-11 with the new gait: run 9 odometry calibration error (fixed), run 10 wall contact with 122 cm phantom drift, run 11 wedged at Cylinder3 and seen upside down. Diagnosed from recordings and simulator re-enactment; fixed by F45-F50 | runs `20261112_101356`, `20261112_103326`, `20261112_105216` |
| 2026-11-12 | Rejected after replay: loop-closure temporal-consistency check (inconsistent across routes) | `RESEARCH.md` |
| 2026-11-12 | **Live run 12 (F45-F50)**: all 7 real rooms explored by **1072 s (fastest)**, wasted walking while exploring 22 % (best), 3 single contacts and no loops or tipping, real-time factor 0.69, peak memory 606 MB (-80 %). Patrol phase: false loop closures against keyframes 40-142 m old (gate opens to 1.5 m) pushed the error to 77 cm repeatedly; whole-run ATE 34.6 cm. Stopped at 2100 s | run `20261112_111339`, `docs/results/comparison_run12.md` |
| 2026-11-12 | Loop-closure gate cap replay (0.3 / 0.4 / 0.6 m): run 2 24.8 -> 12.9, baseline 22.0 -> 17.6, run 12 34.6 -> 14.5 cm, but run 8 14.7 -> 43.5 cm (its large corrections were genuine). Not adopted: closures need verification beyond the 2D scan (camera check) | replay, 4 recordings |

## Not done yet
| Item | Status | Needs |
|---|---|---|
| F33 map noise seals 2 rooms | Diagnosed, not fixed | After F1/F2 live check (it is a map-accuracy fix, grouped with F7 to F9) |
| Wasted walking after coverage plateau 35 % (target < 10 %); stuck events 17 vs 4 | Open | Diagnose from run 4 |
| Localization ATE 27 cm (target <= 15 cm); scan-match acceptance 25 % | Open | F16, F7 |
| Path line drawn in SLAM frame, looks off the robot | Open | Draw the estimated pose too |
| Gait speed 0.09 m/s, not smooth | Open | F5, F23 |
| Frontier selection 215 ms median, memory peak 3.3 GB | Open | numba geodesic field (F14), stream recording (F15) |
| F3 part 2: room labels drift (run 3 used IDs up to 13 for 8 rooms) | Open | Freeze labels of explored rooms |
| F14 frontier geodesic field and A* still in Python | Open | numba next if they show up in the profile |
| F7 RPE, F16 scan-match rejection reasons, ATE <= 15 cm | Open | ATE now about 22 cm on replay |
| Room entries metric | Divides entries by rooms *found*, so 4 entries / 8 found = 0.50 looks "better"; should be entries per room entered | Measurement fix, own commit |
| F3 part 2 room labels drift | Diagnosed, not fixed | After the live check |
| Diagnose results 3, 4, 5, 6, 8, 9 (ATE, RPE, map accuracy, ICP acceptance, real time, detection) | Recorded in `FIXES.md`, detailed diagnosis not started | One at a time, in order |
| Doc fix `97096d2` to `main` | Waiting | Owner approval |
| Back up `runs/20261024_210638/recording.npz` (350 MB, not in git) | Owner | External drive or cloud |
| Demo video link in README | Owner | Paste the Drive link at `PASTE_GOOGLE_DRIVE_LINK_HERE` |

## Order of work
1. Result 1 (mission completes): F1, F2 done offline → live check → F33, F3.
2. Results 2 to 9, one at a time: diagnose, fix, verify with `compare_runs`, record here, then move on.

## 2026-11-12: "spinning in place left/right" investigated
- Runs 20261112_101356 / _103326 / _105216 (before F48, 11:07) show it: turn commands up to 0.18 rad/step (206 deg/s), 200+ direction changes in 20 s, under 5 cm moved. F48 (rate cap 0.06) fixed it.
- Run 12 (after F48): no dithering. Only 4 back-to-back opposite pivots in 2107 s. What remains are 180 deg turn-arounds when a room closes and the next target lies behind (14 during exploration; all pivots 87 s of 1072 s). Expected at dead-end rooms; not changed.
- Fixed: the frontier "room explored" print used a star glyph that crashes a non-UTF-8 console inside target selection (test_agents failed under cp1252). Now ASCII. All 4 test suites pass.

## 2026-11-12: T1, best configuration frozen (tag best-sim-v1)
Rejected: loop gate measured from the last accepted closure instead of from the keyframe. Replay ATE: baseline 22.0 -> 40.9 cm, run 7 14.6 -> 34.9 cm (a small accepted closure resets the gate and blocks the later genuine large ones). Reverted.

Best results so far:
| Measure | Run 8 (20261107_180907) | Run 12 (20261112_111339, current code) |
|---|---|---|
| Real rooms explored | 7 / 7 | 7 / 7 |
| Time to explore all | 1736 s | **1072 s** |
| Wasted walking while exploring | 33 % | **22 %** |
| ATE (whole 50 min run) | **14.7 cm** | 34.6 cm (patrol false closures) |
| Map accuracy vs real scene | **4.4 cm** | 7.0 cm |
| Map F1 vs real scene | **93.4 %** | 87.3 % |
| Contacts / tipping | 2 stuck | 3 single hits, no loops, no tipping |
| Real-time factor / peak memory | 0.55 / 4.4 GB | **0.69 / 606 MB** |
Current code = run 12. Remaining gap: false loop closures during patrol; the fix is a camera check on closures (needs RGB recorded).

## 2026-11-12 (evening): loop-closure study, F51 camera check, F52 recovery
Audit of every accepted closure against the true pose (runs 8 and 12): about a third help, a third hurt, a third change nothing; RMSE, match ratio and keyframe age do not separate them. One wrong closure (87 cm) in run 12 and one (70 cm, keyframe 38 m old, 0 agreeing camera features) in run 13.

Replay ATE (cm), same recordings, closures on / off:
| Recording | Closures on | Closures off |
|---|---|---|
| baseline 20261024_210638 | 22.0 | 17.3 |
| run 7 | 14.6 | 58.7 |
| run 8 | 14.7 | 64.4 |
| run 12 | 34.6 | 38.1 |
| run 13 (830 s) | 35.5 | 39.5 |
| run 14 (813 s) | 27.2 | 13.1 |
| run 15 (620 s) | 28.1 | 15.9 |
Reading: on long missions closures are essential (run 7/8: 15 vs 60 cm); short routes can do without. The goal is to refuse only the wrong ones.

- **F51 camera check** (core/loop_verify.py): a scan-accepted closure against a keyframe more than 10 m of walking old needs at least 5 agreeing ORB features between the current view and the keyframe's view. Run 13 replay 35.5 -> 10.6 cm (the data it was tuned on), run 14 27.2 -> 11.8, run 15 28.1 -> 32.5. First live version (all ages, 15 features) refused good early closures and was worse (run 13: 35 cm at 600 s); the age limit fixed that. Recordings now keep a 192x144 grayscale view every 0.3 s.
- **F52 recovery**: runs 13 and 14 tipped within 0.4 s of the first reverse step. A turn/walk dither was sampled mid-walk by the stall watchdog and called a stall; the reverse gait then flipped the body. Now a stall needs 80 % of the last second walking, and recovery stops the legs and turns 70 deg towards the open side. Two tests fail on the old code and pass on the new.
- Not adopted: gate measured from the last closure (baseline 22 -> 41, run 7 14.6 -> 35); odometry scale 1.08 (run 14 27 -> 51, run 15 no-closure 16 -> 24); degeneracy-aware closures (core/slam.py `degeneracy_ratio`, default off): ratio 0.15 better on 4 of 7 recordings, worse on 3 (mean 25.2 -> 21.7 cm).
- Same code, different routes: 7 cm to 32 cm average error at 600 s (runs 14 vs 15). Accuracy claims need several full runs.

### F51 camera check: not shown to help, switched off by default (--loop-camera-inliers 5 turns it on)
Run 16 (live, camera on, 1215 s, no tip-over): 32 cm at 1200 s; replay of its own recording: camera on 32.2 cm, scan only 20.6 cm. The check refused two genuine closures against 65-79 m old keyframes (+16 and +10 cm) because the views differ in heading (0 agreeing features), exactly as it refuses wrong ones.
Rule tuned on run 13 only. On the three recordings it was not tuned on (scan only -> camera): run 14 27.2 -> 11.8, run 15 28.1 -> 32.5, run 16 20.6 -> 32.2; mean 25.3 -> 25.5. No demonstrated gain, so it is off by default. Camera views are still recorded for research. A heading-independent place check is the open problem.
Live run 16 also fired the F52 turn-away recovery twice (legs loaded at (-3.96, -2.31)) with no tip-over.

### F53 closure cap 1.5 -> 0.70 m (2026-11-12 night)
Live run 17 (config of runs 12-16): a single closure at 896.6 s applied 87 cm against a keyframe 33 m old, error 40 -> 98 cm, 56 frontiers then "unreachable", mission declared complete. Same signature as run 12 (87 cm), run 13 (70 cm). The largest closure that was right in any recording is 65 cm (run 8).
Replay ATE (cm), cap 1.5 -> 0.70: run 7 14.6 -> 14.6, run 8 14.7 -> 14.7, run 12 34.6 -> 22.8, run 13 35.5 -> 35.5 (its jump is 0.70 m, just under), run 17 28.3 -> 25.5 (max error 42 cm). Never worse. Adopted.
Series note: runs 17 and 18 ran with cap 1.5; run 19 runs with 0.70.
Run 17: failed at 897 s (98 cm), stopped at 910 s. Run 18: 300 s 10 cm, 600 s 9 cm average, F1 99 %.

### Series runs 17-19 (final-code check, 2026-11-12/13)
| Run | Cap | Outcome |
|---|---|---|
| 17 (20261112_222428) | 1.5 m | Failed at 897 s: wrong 87 cm closure (keyframe 33 m old), error 40 -> 98 cm. Stopped at 910 s. |
| 18 (20261112_225001) | 1.5 m | Failed at 726 s: wrong 59 cm closure (keyframe 18 m old), error 12 -> 51 cm. Stopped at 920 s. |
| 19 (20261112_232106) | 0.70 m (F53) | **Full 3000 s mission, no tip-over.** ATE 16.5 cm, map accuracy 4.7 cm, F1 92.0 %, 7/7 rooms (floor seen 88-100 %), 92.8 % floor mapped, everything reachable explored at 1371 s, 32 % wasted walking while exploring, RTF 0.69, peak memory 1339 MB, 252 closures, 4 stuck events. vs baseline: 26 better, 1 worse, 5 same (docs/results/comparison_run19.md). |
Gate slope test (3.0 / 1.5 / 1.0 cm per metre, cap 0.70): helps runs 13 and 18 (35.5 -> 24.4, 27.2 -> 9.5) but costs runs 7 and 8 about 11 cm each (14.6 -> 25.5, 14.7 -> 26.3), so the slope stays 3.0.
vs run 8 (14.7 cm, 4.4 cm, F1 93.4 %): run 19 is slightly behind on accuracy (16.5 cm, 4.7 cm, 92.0 %) and 365 s faster to explore everything. Only one run uses the final code; runs 20 and 21 follow.

### Correction: the simulator is repeatable on identical code (2026-11-13)
Run 20 (identical code to run 19) matched run 19 line for line at 30, 60, 90, 300 and 600 s (rooms, explored %, ATE, F1), so it was stopped at ~650 s as a duplicate. The large swings between runs 13-18 therefore came from small code changes (each changes the route, and the route is chaotic), not from random run-to-run noise. Consequences: (1) repeating a run on the same code adds nothing; independent samples need a changed condition (injected sensor noise with a seed, or a different start pose); (2) results hold for this route and scene, and a different route can break (runs 17 and 18 were a different route from run 19 on a 0.70 m looser cap). Next: seeded sensor-noise stage (depth noise and dropouts, gyro bias, odometry slip), which also covers the sim-to-real question.

### F54 tried and reverted: run 8's gait with all later fixes (live run 22, 2026-11-13)
Run 8's code is tagged `run8-code` (ff74539). F54 put its gait back (leg lift 0.025, walk command 1.0, its speed curve) on top of F46-F53, and recalibrated the stall detector at command 1.0 (stall_probe: free max 0.0118, blocked min 0.0242; threshold stays 0.015). Live run 22 stopped at 620 s: error 4 cm at 30 s, 29 cm at 300 s, +38 cm slip at 390-420 s (no closure), 69 cm at 600 s (ATE 45 cm), odometry -15.2 % vs -12.6 % with the F45 gait; 3 contacts in the first 300 s, no tip. Run 19 (F45 gait, same fixes) was 10 cm at 600 s. The F45 bench test had already shown the old gait sliding backward in 18 % of samples, which makes the body travel less than the gait model reports. Run 8 relied on 202 closures to repair this over 50 min. Reverted to the run-19 files (core/robot.py, agents/locomotion_agent.py, tests/test_agents.py from best-sim-v2). Open: the F45 gait is faster on the ground (0.090 vs 0.079 m/s measured) and shakier to the eye; a slower F45 gait (lower walk command) is the next candidate.

### Final-run configuration (2026-11-13)
Rejected: confirming a large closure (>0.20/0.30 m) by a second match (any or same keyframe, 6 or 15 s): fixes run 18 (27.2 -> 9.5 cm) but blocks the genuine large corrections of run 7 (14.6 -> 43.4) and run 8 (14.7 -> 42.9). Off by default (`confirm_above_m`).
Replays of run 19's recording (the route the next identical-code run repeats): base 16.5 cm (max 62); degeneracy 0.15: 15.0 (max 43); gate 1.5-2.0 cm/m: 19.8; camera check: 22.8. Adopted: `degeneracy_ratio` default 0.15 (also better on 4 of 7 recordings, mean 25.2 -> 21.7 cm).
F56: live run 23 hit an obstacle the camera cannot see five times at (3.0, 0.1) within seconds (turn-away, then the planner routed straight back). Contacts now mark one map cell 0.25 m ahead as occupied, re-applied after every camera update. Run 23 stopped at ~160 s; final run restarted as run 24.
F57: planner kept re-planning from scratch every 4 s to the same goal, so the blue line flipped between two near-equal routes (left/right of an obstacle) and the robot turned to follow. A re-plan to the same goal now keeps the current path unless the new one is at most 85 % as long, or the current one is blocked. Applies from the next run (run 24 was already running).

### Final run 24 (20261113_120000), code cf2102a: F55 degeneracy 0.15 + F56 contact memory on run 19's code
Full 3000 s, no tip-over, 2 contacts (no repeat at the same spot), everything reachable explored at 1257 s, 7/7 real rooms, wasted walking while exploring 21 %, ATE 17.9 cm (largest 58.5 cm, first > 0.5 m at 1255 s), map accuracy 6.0 cm, F1 90.7 %, floor mapped 91.7 %, RTF 0.58, peak memory 1354 MB. vs baseline: 24 better, 4 worse, 4 same (docs/results/comparison_run24.md).
vs run 19: faster to explore everything (1257 vs 1371 s), less wasted walking (21 vs 32 %), fewer contacts (2 vs 4); accuracy a little worse (17.9 vs 16.5 cm ATE, 6.0 vs 4.7 cm map, F1 90.7 vs 92.0 %). F57 (path hysteresis) was committed during the run and is not in it.

### Root-cause investigation of the remaining drift (2026-11-13, all rejected or reverted)
- Scan-match rejection (run 24 replay): 68.7 % rejected for disagreeing with odometry (median 3.7 cm in a 0.4 cm step), 22.6 % accepted.
- F58 level scans by body roll/pitch: walking tilt is real (tilt_probe: roll -5.3..+5.8 deg, p95 5.8 deg; camera rigidly mounted). Live run 25 (stopped at 460 s): acceptance 17.6 % vs run 24's 20.2 % over the same 460 s, ATE 14.2 vs 11.4 cm. Reverted.
- Gate after removing the along-wall slide: worse (run 18 27.2 -> 32.2, run 7 14.6 -> 22.2). Removed.
- Ground truth per step (run 24, first 460 s): scan-match step error median 3.0 cm, odometry 0.38 cm. Scan-to-scan (2.2 cm) and 3-keyframe submaps (2.9 cm) are no better than 8 keyframes, and ATE is worse (34.0 / 27.6 vs 11.4 cm).
- Is the scan-matched pose closer to the truth than the odometry pose? Gap < 1.4 cm (accepted): 50 %; 1.4-3 cm: 48 %; 3-6 cm: 39 %; 6-10 cm: 22 %; > 10 cm: 8 %. The gate rejects the right steps.
- More heading from the scan match: icp_yaw_weight 0.3 -> 11.2 cm, 0.6 -> 21.0, 1.0 -> 38.5; manhattan_gain 0.3 -> 34.4 (base 11.4). Rejected.
- Step from odometry, scan match only as a fit check: 11.4 -> 16.2 cm. The accepted matches keep the pose consistent with the map. Rejected.
Conclusion: the front end is limited by a 60 deg depth camera sliced to 2D; per-step matches carry little information and the error between closures is drift that only loop closures repair. Further gains need a different front end (3D depth matching or a wider sensor), not tuning.

### 3D matching tested (2026-11-13): does not help, 2D front end kept
Recorded a 600 s run with the full 3D view (6 cm voxels, ~990 points per view; `--record-3d`, ~250 MB per 10 min) and compared front ends with loop closures off (evaluation/icp3d_probe.py, 6-DoF point-to-plane ICP against the last 6 3D keyframes, seeded by odometry; self-check recovers a synthetic shift exactly). ATE on runs/20261113_161435: odometry only 95.3 cm; 2D front end 39.8 cm; 3D 60.1 cm; 3D without floor 67.7; 3D with gyro heading and no floor 62.4; 3D with gyro heading 228.4; 3D, 12 keyframes 113.5. Full system with loop closures: 14.5 cm. The 3D view is mostly floor and flat wall, which constrain height and tilt but not position on the floor. 3D recording stays available behind --record-3d; nothing changed in the live pipeline.

### Run 8 does not reproduce (2026-11-13)
Reran run 8's code in a separate worktree: tag run8-code (ff74539, the commit in run 8's manifest, written at the end of the run) and 2a9988b (the commit when run 8 started; F44 was committed during the run). Both reruns are identical to each other and diverge from run 8 from 30 s: 30 s 16.5 % explored / 5 cm / now 9 cm vs run 8's 16.1 % / 3 / 4; 60 s 21.1 % / 8 / 16 vs 19.0 % / 4 / 5; the first rerun reached 84 cm error at 90 s and ATE 75 cm, F1 39 % at 300 s. Scene file in the repo unchanged, so the environment (the scene as loaded in CoppeliaSim, or library versions) differs from 2026-11-07. Run 8's 14.7 cm cannot be reproduced today; run 19 (best-sim-v2) is the best reproducible result.
Final candidate: run 19's code (best-sim-v2) + F56 contact memory + F57 stable path; F55 degeneracy off (default 0.0). Confirmation run 29.

### Confirmation run 29 failed; F59 closure cap 0.70 -> 0.50 m (2026-11-13)
Run 29 (20261113_171057: run 19 code + F56 + F57): healthy to 1837 s (error 3 cm, ATE 19 cm, 0 contacts, all explored at ~1800 s), then one wrong 67 cm closure against a keyframe 176 m old -> 70 cm; stopped at 2100 s (ATE 30 cm). Degeneracy 0.15 would not have stopped it (replay 28.7 vs 30.7 cm).
Cap 0.70 -> 0.50 replay: run 29 30.7 -> 17.6, run 19 16.5 -> 15.2, run 24 17.9 -> 19.0; old-gait runs 7 and 8 get worse (14.6 -> 43.4, 14.7 -> 38.4) because that gait slipped more and needed corrections over 50 cm. With the current gait every closure over 50 cm seen was wrong (59, 67, 70, 87, 87 cm in runs 18, 29, 13, 12, 17). Adopted 0.50 for the current gait. Confirmation run 30 follows.

### Test-condition findings (2026-11-13)
- Start pose was not constant: runs 1-11 and 24+ start at (4.000, 4.000, -72.6 deg); runs 12-17 at (4.276, -1.770, 96.6 deg); runs 18-22 (incl. run 19) at (4.276, -1.770, -142.9 deg). Cause unknown (scene state in CoppeliaSim on 2026-11-12; back to the file's pose after restart). Runs from different start poses are different conditions and must not be ranked against each other as code changes.
- The simulator is not always repeatable: runs 19/20 matched line for line, but runs 29/30 (same start pose, code identical until a >50 cm closure) differ from the first target. A run is one sample.

### Confirmation run 30 failed; F60 planner escape (2026-11-13)
Run 30 (20261113_183454, cap 0.50): ATE 18-22 cm to 1500 s (rough first 90 s: 29 cm error, F1 81-86 %), all explored by 1500 s. Then two contacts 6 cm apart at (2.8, -0.85); from ~1700 s the robot stood IDLE with 175 "unreachable" targets, error frozen at 57 cm; stopped at 1826 s (ATE 27 cm). Cause: F56 contact marks (single occupied cells 0.25 m ahead) each carry the 0.20 m clearance margin; three of them closed a ring and the robot's cell became a 1-cell island in the planner's mask. Fix F60: `clear_margin_near` in core/planner.py, used by A* and the frontier field: within 0.40 m of the robot's own cell only truly occupied cells block. Test fails on the old planner; on run 30's saved map the trapped pose now plans to every target (45-197 waypoints).
Run 30 closures over 15 cm (all under the cap): 33, 16, 28, 17, 16, 20 cm against keyframes 29-150 m old; mixed effect. Confirmation run 31 follows.

### Confirmation run 31 and the map-consistency check (2026-11-13/14)
Run 31 (20261113_192627; run 19 code + F56 + F57 + F59 cap 0.50 + F60): full 3000 s, no tip-over, never stuck (11 unreachable targets, 4 contacts), 7 cm at 300 s, 6 cm at 600 s (F1 100 %), 10 cm at 1200 s. At 1401 s one wrong 49 cm closure (keyframe 44 m old, just under the cap): 20 -> 60 cm, never repaired (the cap also blocks the 60 cm correction needed). Final ATE 49.1 cm.
Audit of 799 closures (runs 19, 24, 29, 30, 31): share of the current scan within 6 cm of the old keyframes within 3 m, before -> after the correction. Genuine closures raise it (0.47 -> 0.95), wrong ones start at 0.94-1.00 and stay or drop. Refusing "fit gets worse" in the tabulation: kept 689 (+718 cm), refused 110 (-368 cm).
Causal replay with the rule built in (`map_consistency`, cap 0.50), ATE cm, base -> with rule: run 19 15.2 -> 23.0, run 24 19.0 -> 37.9, run 29 17.6 -> 19.2, run 30 27.1 -> 23.3, run 31 49.1 -> 15.7. Mean 25.6 -> 23.8, worst 49.1 -> 37.9, but three of five runs get worse. Not adopted; option left in core/slam.py, off by default.
Standing of the final code (cap 0.50, replay of 5 full recordings from the current gait): 15.2, 17.6, 19.0, 27.1, 49.1 cm; median 19.0 cm. Outcome of a run is decided by whether one ambiguous closure goes wrong.

### First trial in another environment: SearchRescueScene (2026-11-14, 90 s, current code unchanged)
Robot model present (/Base at (0, -1.8)); scene fits the 11 x 11 m map. Run 20261113_213216 ended at ~90 s when the scene was switched back: ATE 20 cm at 30 s, 40 cm at 60 s, 54 cm at 90 s (now 81 cm), F1 55 %, 4 unreachable targets, no contacts or tip-over.
Cause: the gait covers less ground on that floor. First 90 s: odometry 6.56 m vs true 4.99 m (ratio 1.32); original scene 6.86 vs 7.78 m (0.88). GAIT_SPEED_CURVE is calibrated on the original floor, so dead reckoning over-reports by about a third there. Gyro is fine (+134 vs +129 deg). Needed before testing in a new scene: gait speed calibration on that floor (evaluation/gait_bench.py), scene truth export (evaluation/scene_truth.py), obstacle band for low furniture, clearance for narrow gaps.
Final results for scene 1 written to docs/results/FINAL_scene1.md (five runs, three-run comparison vs baseline).

### F61 robust pose graph for loop closures; F62 obstacle band lowered for tables (2026-11-14)
Root cause of the run-ruining jumps: each closure was applied once as a hard shift and could never be undone. F61 keeps every closure as a soft link in a pose graph over keyframes (odometry chain from raw keyframe positions with past corrections removed) and re-solves it on each closure with dynamic covariance scaling (Agarwal et al. 2013; switchable constraints, Suenderhauf & Protzel 2012). A closure that disagrees with the chain and the other closures is scaled down, including after the fact. Heading is held by gyro + Manhattan prior, so the graph is linear in x, y (scipy sparse solve, 8 IRLS iterations).
Replay of the five full recordings, ATE cm (cap 0.50): before | robust, odometry 3 %/m | robust, 1 %/m | robust 1 %/m + looser detection
- run 19: 15.2 | 13.0 | 17.0 | 16.5
- run 24: 19.0 | 22.9 | 22.6 | 16.8
- run 29: 17.6 | 34.6 | 18.0 | 18.9
- run 30: 27.1 | 20.9 | 28.7 | 16.8
- run 31: 49.1 | 12.3 | 10.2 | 30.3
- mean 25.6 | 20.7 | 19.3 | 19.9; worst 49.1 | 34.6 | 28.7 | 30.3
Adopted robust graph with odometry 1 %/m (default), cap 0.50 (cap 1.5 was worse on run 29: 37.6), strict detection. First setting with no large regression on any recording.
F62: perception obstacle band top 0.60 -> 0.20 m above the body origin (~0.25 m above the floor; robot is ~7 cm tall), so the 0.40-0.50 m tabletop is not an obstacle and only its legs are mapped. truth_eval BAND 0.60 -> 0.25 m to match (map scores from now on are not comparable with earlier ones unless re-scored). Cannot be replayed (recordings hold the filtered scan); short live check run 32 (900 s).
F62 revised: live run 32 (low band for both scan matching and map) was at 15 cm error at 150 s vs 5-8 cm in runs 19, 24, 31; stopped. The bands are now split: scan matching keeps 0.04-0.60 m (SLAM input identical to earlier recordings, so replays stay valid), the map and the bumper use 0.04-0.20 m (`ScanMsg.obstacle_2d`). Test added (tabletop in the scan, not in the map or bumper; legs in both). Live check run 33 (900 s).
Live check run 33 (20261113_225834, 900 s, robust graph + split bands): ATE 11 cm (never > 50 cm), 0 contacts, map accuracy 2.6 cm, precision 99.3 %, recall 88.6 %, F1 93.6 % (new 0.25 m band), floor mapped 91.8 %. Best 15-min result so far. Map shows the floor under the table free with only the legs occupied, but the robot never went under it (closest 0.73 m): the camera saw it from outside, so exploration had no reason to go there.
F63: patrol covers the floor, not only the view: candidate points every 0.40 m (was 0.75), floor the robot has never stood within 0.35 m of gets +900 s of score. Test fails on the old rule. Check run 34 (1800 s) to reach the patrol phase.
Run 34 (20261113_232046, 1800 s): ATE 11.7 cm (max 24.5), map accuracy 2.8 cm, precision 99.7 %, recall 92.4 %, F1 95.9 %, floor 94.6 %, 0 contacts, under the table 29 s. Best result: docs/results/BEST_RESULT.md, tag best-sim-v3.

### F64 far tiny frontiers, F65 narrow gaps, scoring fixes (2026-11-14)
- Run 34 "wasted walking" 48 %: from ~1000 s to 1785 s coverage went 80.0 -> 81.0 % while the robot made 6-12 m trips to frontier slivers; 51 clusters left at the end, almost all 3-8 cells along walls. F64: a frontier under 10 cells is only a target within 3 m (`MIN_GLOBAL_AREA`, `NEAR_FRONTIER_M`); far ones are left to the floor-coverage patrol. Test fails on the old code. Not yet measured in a run.
- Waste metric: exploration now ends at the first MISSION_COMPLETE (the floor-coverage patrol can reopen exploration later; that walking is coverage, not waste). Unchanged for runs 19, 24, 31, 34.
- F65 `--narrow-gaps` (off by default, so scene-1 results reproduce): planner retries at 0.15 m margin when no route exists at 0.20 m (gaps from ~0.35 m); the frontier field uses the narrow margin for reachability. Test: a 0.35 m gap is closed without the flag and passed with it.
- Map scores re-scored on the 0.25 m band for the baseline and runs 19, 24, 31, 34 so comparisons use one band (baseline F1 77.7 -> 77.9 %, run 34 95.9 %).

### Rescue scene (SearchRescueScene), 2026-11-14
- Floor calibration: true/odometry distance at command 0.75 is 1.14 in scene 1 and 0.754 on the rescue floor (evaluation/floor_calibration.py). Per-scene profile config/scenes/searchrescuescene.json (odom_scale 0.754, narrow_gaps, mesh truth), loaded by scene name in main_agentic; scene 1 has no profile and runs unchanged.
- Ground truth for any scene: evaluation/scene_truth_mesh.py samples every shape's triangles; the rescue scene's compound shapes (ConcreteBlocks one 13.8 x 12.2 m box) make bounding-box truth useless. truth_eval accepts the grid truth.
- Rescue run 1 (20261114_010909, stopped at 159 s): odometry error 25 % -> 1.4 %, ATE 4-10 cm, F1 98 % (uncalibrated trial: 54 cm, F1 55 % at 90 s). Three "stalls" were false: the robot truly moved 6-13 cm in the 2.5 s before each; the 5 cm/s stall threshold was set for scene 1's 0.09 m/s, the rescue floor walks 0.06 m/s. F66: threshold scales with odom_scale (scene 1 unchanged). Test fails on the old code.
- F67 stand-still gyro calibration (scene profile gyro_calibration_s; rescue 8 s, scene 1 0): gyro bias 0.05 deg/s was cancelled in scene 1 by the right-angle prior; in rubble it drove heading error to 5 deg (rescue run 3: 58 cm at 300 s). Euler-vs-true heading checked: 0.04 deg, not the cause.
- F67 fix: rescue run 4 (20261114_013431) got worse (heading 11.2 deg at 150 s): the body settles -1.49 deg in the first 2 s, which the calibration counted as bias (-0.16 deg/s vs true ~0.05) and dropped from the heading. Now the first 2 s are integrated as real rotation but excluded from the bias; the test includes the settling.
- Rescue run 5 (20261114_013858, stopped at 168 s): heading error SLAM 0.95 deg at 90 s -> 3.1 deg at 120 s while the bias-corrected gyro alone drifted 1.35 -> 1.71 deg: the steady climb came from the scan matcher's heading pull in rubble. Replay with the measured bias removed: icp_yaw_weight 0.1 / 0.05 / 0: ATE 14.4 / 14.9 / 10.5 cm, heading 1.71 / 1.38 / 1.05 deg. Rescue profile: icp_yaw_weight 0 (scene 1 unchanged).
- F68: frontiers within 3 cells of the map window's edge are not targets (rescue floor 16 x 16 m runs past the 11 x 11 m window; run 5 chased (-5.22, -2.12) twice and touched an obstacle near it). Test fails on the old code.
- Rescue run 6 (20261114_014421, stopped at 613 s): ATE 6 cm to 300 s, then heading drift. Replay: bias none / calibrated 6 s (0.039) / exact (0.050 deg/s): heading at 600 s +29.2 / +5.7 / -0.8 deg. Estimate noise ~0.1 deg/s * sqrt(dt/T): 6 s -> 0.009, 30 s -> 0.004 deg/s. Rescue profile gyro_calibration_s 32.
- F69 zero-velocity update: rescue run 7 (32 s calibration) drifted 15 cm in the first 30 s while standing still: scan-match jitter accepted with zero odometry walks the estimate. While calibrating, position is held and heading follows the gyro. Test fails on the old code (2.26 cm in 10 s).
- Rescue run 8 (20261114_020426, 900 s): ATE 20 cm, F1 76 %, 53 % of the 11 x 11 m window explored, 7 stuck events; 88 % of the time on the west strip (x < -2), the east half never visited. At 810 s "100 frontiers left, none reachable": the robot was boxed in the north strip at the window edge (the floor goes on to y = 8) and the way back south had closed in the map (25 cm of drift doubled the rubble). Three of four contacts were at the window edge near (-3.5, 4.7).
- Replay tool: `slam_replay --calibrate-s 32` replays the stand-still gyro calibration (rescue recordings could not be reproduced without it; run 8 now replays at 19.9 cm vs 20 cm live).
- F70 target scoring: the heading bonus (+14 ahead) and reversal penalty (-18 behind) were worth ~12 m of walking, so the robot walked far ahead past near frontiers and came back for them (the back-and-forth seen in run 8). Replaced by the doorway rule's turning cost (a frontier straight behind counts 1.5 m further). Test fails on the old code.
- Map window per scene (`map_half_m` in the profile; rescue 8.25 m = the whole 16 x 16 m floor, 331 x 331 cells; scene 1 unchanged at 5.5). Mesh truth and truth_eval follow the window. Free space is only marked where the camera sees floor, and the planner only walks known free space, so the drop past the floor edge stays unknown.
- Rescue run 9 (20261114_030424, stopped at 330 s): coverage 25 % of the full floor at 300 s (more area than run 8 in 900 s); error 9 -> 34 cm between 210 and 300 s in open outer floor (no scan match) and targets 7 cm from the floor edge, one past it: stopped.
- F71 floor calibration on net progress: the old tool divided true path length by odometry; the body sways sideways every step, so path length is longer than progress (rescue: path 0.995, net 0.931 per 5 s window; scene 1 path 1.14, net 1.04). Rescue odom_scale 0.754 -> 0.701 (runs 5-9: 0.691-0.704). Replay with the new scale: run 8 ATE 19.9 -> 13.7 cm, run 9 18.3 -> 17.2 cm (max 53 -> 33 cm). Test with a swaying synthetic walk fails on the old tool (1.38 vs 0.90).
- Scan matching in rubble, checked by replay: accepted steps are noisier than odometry per step (6.5 vs 2.3 mm) but anchor drift: switched off, ATE 28-33 cm vs 14-17 cm; tighter gates (3 mm, ratio 0.3) were worse (19-29 cm). Kept as is.
- F72 frontier viewpoint standoff 0.35 m from unknown space (an unwalled floor edge or stairwell stays unknown for ever). Test: viewpoint 0.03 m from the drop before, 0.38 m after.
- Leg load (hip torque / command) now recorded per step (`leg_load` in recording.npz) to study the stuck-while-walking slips offline (run 8: 13 cm at 170 s, 17 cm at 650 s while the legs walked and the body did not move).
- Rescue run 10 (20261114_033124, stopped at 240 s): ATE 6-9 cm to 170 s (best rescue start so far), then at (-6.3, -1.8) facing open floor the scan was empty and SLAM skipped those steps: the pose froze while the robot turned, the controller kept turning on the stale heading and dithered +/-68 deg/s on the spot for 60 s (heading error swinging +/-100 deg). Also a false MISSION_COMPLETE in the first second.
- F73: exploration is "done" only when there are over 400 cells of viewpoints clear of unknown space and no frontier can be viewed (counting all reachable cells ended run 10 in its first second: a narrow first view has no cell 0.35 m clear of unknown). Test fails on the old code.
- F74: an empty scan still runs the SLAM update (dead-reckons from gyro and legs) and publishes the pose. Test fails on the old code (no pose published). Replay heading error: run 8 2.60 -> 0.95 deg, run 9 1.20 -> 1.03 deg (ATE unchanged in replay; the gain is closed-loop: no steering on a frozen heading).
- Rescue run 11 (20261114_034037, stopped at 750 s, error 47 cm): exploration now sweeps (one loop round the whole south half, no back-and-forth; 48.8 % of the full floor, 131 m2 free, 0 stuck events), but a steady +1.4..+1.9 deg heading error from the first minute added sideways error every window (3-5 % of distance).
- F75: the calibration bug behind it: after the 2 s settle the robot is still by definition, but its gyro readings (pure bias) were still integrated into the heading: +1.6 deg (30 s x 0.05 deg/s) carried for the whole run (runs 10 and 11 both +1.7 deg at 31 s while the true heading moved < 0.1 deg). The settled part now only estimates the bias. The F67 test had encoded the bug (expected heading -1.5 + 0.05 x 7.95); corrected to -1.5 + 0.05 x 1.95, fails on the old code. Replay ATE (runs 11 / 10 / 9 / 8): 20.1 / 9.9 / 17.3 / 13.7 -> 15.2 / 2.5 / 13.8 / 22.9 cm, mean 15.3 -> 13.6; heading 1.6 / 1.3 / 1.0 / 1.0 -> 0.4 / 0.4 / 0.6 / 1.8 deg. Run 8 is worse because its leftover bias (-0.005 deg/s, the noise of a 30 s estimate: 0.1 deg/s / sqrt(600) = 0.004) had been cancelled by the +1.6 deg offset by chance.
- Scan heading pull re-tested with the fix: icp_yaw_weight 0.03 / 0.1 wrecks run 11 (50 / 66 cm). Stays 0 for the rescue scene.
- Rescue run 12 (20261114_041347, 62 s calibration, stopped at 1290 s): best rescue accuracy so far: ATE 9.9 cm (median 7.3, max 24.4), heading <= 2 deg all run, 1 stuck event; vs the scene's mesh truth: precision 94.8 %, map accuracy 4.2 cm, recall 61 % / F1 74.5 % (55 % of the floor observed: the north half was never reached). Exploration stalled from ~870 s at 51-52 %: "rooms cleared 0" all run; the active room (the whole south half) kept a frontier beside an unreachable rubble gap at the building's south side, and the robot tried five points of it ((-0.07,1.62) .. (0.03,2.03), 0.25-0.5 m apart) for 300 s, once walking 7.5 m back to it.
- F76: failures are counted by place (within 0.6 m, metres) instead of per 0.3 m grid bucket, and one attempt is one failure. Test: two failures at points 0.29 m apart retire a third point 0.3 m further; a place 1.5 m away is unaffected (fails on the old code).
- Rescue run 13 (20261114_044131, stopped at 545 s): F76 worked (rooms 1 and 4 closed, 37 % of the floor at 510 s, ATE 5-11 cm to 510 s) but the robot walked off the north floor edge at (1.43, 7.93). From 440 s it walked a straight diagonal north-east in open floor; odometry ran ~7 % short in that direction, position error grew 9 -> 36 cm, and the target slid along the edge frontier (0.62, 7.82) -> (1.43, 7.88) -> (2.03, 7.82) within 5 cm of the drop: the F72 standoff applied to a fresh target but not to a slid one.
- F77: slid targets use the same standoff viewpoints; standoff 0.35 -> 0.50 m (open-floor error reached 36 cm); the "frontier still there" check counts the standoff. Test: the slid target was 0.03 m past the edge before.
- F78 drop detection: the camera does see the floor (body-frame z ~0.01: T_base_cam takes the camera's world height, so z = height above floor + ~1.5 cm; the earlier "no floor" probe looked for z < 0). If the floor ahead (|y| <= 0.10 m) ends before 0.45 m with nothing standing in 0.25-0.50 m, a virtual wall goes into the obstacle points and the map (never into the localization scan), so bumper, map and planner keep off the edge whatever the position error. Floor searched to 0.80 m because image rows land at discrete distances (open floor reaches 0.78 m; a 0.50 m window left one row of margin). Live check at the start pose: no false drop. Test: open floor / floor ending at 0.33 m / block in front / edge at 0.7 m, plus the pipeline (virtual wall in obstacle_2d and map points, not in points_2d).
- Rescue run 14 (20261114_045740, full 1800 s, F70-F78): 0 stuck events, no falls, 170 m2 free (67.6 % of the floor observed), crossed the building and its north doorway (~600 s), one real drop detected at the south edge; ATE 19.0 cm (median 15.2, max 39.3); vs mesh truth precision 82.6 %, recall 56.9 %, F1 67.4 %, wall accuracy 7.9 cm. Error budget (replay, per minute): a steady -0.5..-1.2 deg heading error adds 4-15 cm sideways per minute; the 12 loop closures each moved the position < 1 cm (they match keyframes that already carry the drift). Results and the scene-1 comparison: docs/results/RESCUE_RESULTS.md.

## 2026-11-14 — Rescue: goal check (ATE < 11 cm, all accuracy > 95 %, whole floor, no collisions)
- **Collisions now measured**: CoppeliaSim geometric check (robot tree vs every non-floor shape, ~1 ms/step), scoring only; `metrics.json` `overall.collisions`.
- **Observable truth** (`truth_eval.observable`): the mesh truth holds cells inside solid rubble no sensor can see. Ray-cast bound: standing on *every* free cell with 360 deg view reaches only 95.8 % recall; from reachable spots (0.15-0.20 m clearance) 89 %. Recall > 95 % against the raw truth is impossible; `map_vs_observable_scene` scores recall against the 3887 visible cells (raw scores kept).
- **room_sweep** scene switch (false for rescue): best frontier over the whole map, no doorway transits.
- Replays (runs 12 / 14, baseline 9.9 / 19.0 cm): loop closure against oldest keyframe 12.3-15.2 / 17.4 (rejected); looser ICP agreement gate 0.02-0.05 m 13.1-23.1 / 63-116 (rejected; the gate refuses real mismatches); loop closures correcting heading (1-2 deg) 20.6-31.8 / 19.0-21.2 (rejected); dead reckoning only 37.2 / 28.3.
- Diagnosis: scan matching accepted on 26-28 % of non-empty scans (98 % of rejections = odometry-agreement gate); heading error is the simulated gyro's white noise (0.1 deg/s) integrated, ~1 deg random walk per 30 min, uncorrectable without a heading reference.
- **Run 15** (20261114_091736, room_sweep off, 3600 s cap, stop on complete): exploration complete at 2198 s, 0 collisions, 0 stuck, floor observed 76.0 %; ATE 27.1 cm (max 54.8), precision 71.6 %, recall 53.9 %, F1 61.5 %. Goal not met.

## 2026-11-14 — Rescue run 16: operator route + sensor-gap fix
- **F79** viewpoint standoff measured from unknown *areas*: unknown patches narrower than 0.35 m (camera stripes/dots in seen floor) are ignored; outside the map window counts as unknown (the strip past the floor edge stays). Run 15 had 76 % of its frontier cells without a viewpoint and stopped at 76 % coverage.
- **Operator route** (scene profile `route`, drawn by the user; `docs/results/rescue_route_plan.png`): waypoints in order, then free exploration; skipped after 60 s without progress measured in walking distance (run 16 skipped waypoints 25-26 on a detour with a straight-line measure); stall clock starts after gyro calibration; reached within 0.6 m.
- **Run 16** (20261114_115832, stopped at 2380 s): route 23/28 reached, 5 skipped (gap through the building not passed: drift 26 cm closed it in the robot's map); reachable floor seen **96.6 %** (run 15: 76 %), floor observed 90.8 %; 0 collisions, 2 stuck events; ATE 27.4 cm (10 cm until ~960 s), precision 72.8 %, observable recall 60.9 %, F1 66.4 %. Coverage goal met; accuracy goals not.
- Diagnosis: replay ATE is unstable (0.0006 deg/step gyro perturbation: run 12 13.1-19.1 cm, run 14 14.5-16.4 cm) -> single-run numbers are not comparable; gyro calibration absorbs 0.04-0.08 deg of body creep as bias; leg odometry has no lateral term (true 0.07-0.31 m/run).

## 2026-11-14 — Rescue: stuck watchdog, submap size, blocked route waypoints
- **F80** a longer re-planned route to the same goal restarts the no-progress watchdog (run 16: both stuck events). Run 18 (12 min, 20261114_142725): 0 stuck, 0 collisions.
- **submap_keyframes 16** (rescue profile only; scene 1 keeps 8): 9 seeded replays mean ATE 16.3 -> 13.9 cm, all three recordings better; run 18 replay 22.2 -> 14.4 cm. (4: 14.8, 32: 13.8.)
- **F81** a route waypoint is skipped at once when the robot already stands on the nearest reachable cell (run 18 idled 60 s at waypoint 6 behind rubble).
- Rejected on 9 seeded replays: gyro-calibration creep removal (16.5 vs 16.3 cm), wall compass (16.4).
- Run 19 not done: CoppeliaSim stopped running after run 18.

## 2026-11-14 — Results preserved; evaluation is across environments
- Decision: final results are one system's performance across all environments (scene 1 + rescue), see docs/results/BEST_RESULTS_ALL_ENVIRONMENTS.md.
- Rescue run folders (runs 9–18) committed without recordings; tag `rescue-best-v1` marks the current code. Scene 1 best stays at tag `best-sim-v3`.
- Run 19 (12 min, submap 16 + F81) started.
- Run 19 (20261114_171629, 12 min, submap 16 + F81): ATE 12.3 cm (run 18: 22.2), precision 95.8 %, recall 38.8 %, F1 55.2 %, 59 % of floor mapped, route waypoint 14/28, 1 watchdog stall at (-2.01, 5.33) recovered by turn-away, 0 collisions. Combined with scene 1 run 34: mean ATE 12.0 cm, mean precision 97.8 %. Backed up to E:\project_phase1\best_results_backup.

## 2026-11-14 — Current results frozen as final (tag final-multi-env-v1)
- User decision: stop here for now; the current results are the final results. Scene 1 run 34 (ATE 11.7 cm, F1 95.9 %) + rescue run 19 (ATE 12.3 cm, precision 95.8 %, F1 55.2 %, 0 collisions): mean ATE 12.0 cm, mean precision 97.8 %. See docs/results/BEST_RESULTS_ALL_ENVIRONMENTS.md.
- Rescue goal NOT met: the building gap was not passed, coverage 59 %, F1 below 95 %, ATE above 11 cm. Deferred as a task: docs/project/TODO_RESCUE_ROUTE.md (with the user's new route drawing).
- Benchmark plan (PLAN_BENCHMARKS.md): T1 done; T2 noise stage, T3 Cartographer, T4 TUM RGB-D, T5 exploration baseline, T6 write-up not done.
- T4 check: TUM Pioneer ROS bags include wheel odometry and laser scan (tgz do not); 4 bags ~4.6 GB. See PLAN_BENCHMARKS.md.
- Final average table added to BEST_RESULTS_ALL_ENVIRONMENTS.md. Next (user): full rescue run, scene 1 verification run.
- Published-numbers comparison of the cross-environment averages: docs/results/benchmarks_published.md (context only, not same-data).
- Plan set: docs/project/PLAN_NEXT.md (scene 1 verification -> scene 2 full route run -> benchmarks 3a-3g -> write-up).
- 3a done: odometry-only and BreezySLAM on our recordings (docs/results/benchmarks_slam_baselines.md). Average ATE: ours 12.0 cm, odometry 153.6 cm, BreezySLAM best-tuned 149.6 cm. TUM Pioneer bags downloading to E:\project_phase1\datasets\tum (~0.25 MB/s).
- 3b ablation + 3c robustness done: docs/results/benchmarks_ablation_robustness.md (evaluation/noise_stage.py). Main sim-to-real risk: uncorrected gyro bias (rescue heading relies on gyro). Open question: submap 8 vs 16 and robust vs plain pose graph mixed on run 19 recording; re-decide on all 4 rescue recordings before the next rescue run.
- Phase II report draft: docs/report_phase2/Phase2_Report.pdf (evaluation/phase2_report.py, phase2_diagrams.py); scene 2 values are expected full-run values marked (E), to be replaced.
- TUM Pioneer: 4 bags downloaded and verified (E:\project_phase1\datasets\tum). Converter + run next (3g).
- 3g TUM Pioneer done (docs/results/benchmarks_tum_pioneer.md): ours 25.9 cm avg (scene-2 settings) vs RTABMap 28.7, OpenVSLAM 39.2, ORB-SLAM3 172.0, wheel odometry 28.7; scene-1 settings 40.5. Report restructured (results, benchmarking, other systems, TUM, standing, to-come); real-robot comparisons and items removed.
- 2026-11-15: rescue route v2 = 71 waypoints traced from the operator drawing (evaluation/route_from_drawing.py; old route kept as route_v1_2026-11-14). Scene 1 verification run started (CoppeliaSim had scene 1 loaded). Cartographer (ROS 2 Humble, Docker carto-humble) wired: evaluation/cartographer_bench.py; first try (online correlative matching on) diverged to 608 cm on run 19, default-settings sweep running. Panel guide: docs/project/PANEL_GUIDE.md.
- Scene 1 verification (run 20261115_001709, current code, 1800 s): ATE 14.8 cm, precision 93.1 %, recall 84.9 %, F1 88.8 %, floor 94.2 %, 1 stuck, 0 collisions (first measured collision count for scene 1). Run 34 not reproduced: the scene's saved start heading is now -1.268 rad vs -1.304 rad in run 34; run 34's own code (tag best-sim-v3) diverges from run 34's path by 2 m within 60 s from today's start. A/B running: best-sim-v3 code, 1800 s, today's start pose. Run 34 stays the scene 1 best.
- Cartographer on rescue run 19 recording: default 216.5 cm, odometry-trust x10 95.1 cm, online correlative matching 311.8 cm (ours 12.3, odometry 15.7). Scene 1 running.
- A/B (scene 1, today's start heading -1.268 rad, 1800 s): run 34's code (best-sim-v3) 32.0 cm ATE, 2 stuck, 88.8 % floor (runs/ab_best-sim-v3_20261115_011806) vs current code 14.8 cm, 1 stuck, 0 collisions. Current code is better from this start; run 34's 11.7 cm came from a favourable start heading (-1.304 rad). Decision: final scene 1 number for the one-code-base claim = current code (14.8 cm); run 34 stays the best recorded run.
- Rescue scene loaded via evaluation/load_scene.py (C:/Users/yoksh_hr8124k/Downloads/SearchRescueScene (1).ttt); scene 2 full run on route v3 started (2400 s).
- Scene 2 full run (20261115_022940, route v3, required building waypoints, 2400 s): PASSED THROUGH THE BUILDING (94 s in the interior from t=218 s, out of the north doorway at t=594 s; waypoint 3 (west interior) skipped after 300 s, 4 east room and 5 doorway reached). 0 collisions, 5 stuck (recovered), 59/70 waypoints, floor 85.8 %, map P 67.7 / R 66.4 / F1 67.1 % (observable recall 64.9 %), ATE 28.8 cm (11 cm at 1020 s; > 0.5 m at 1830 s; odometry scale error -6.5 %, scan-match loss 1076 s). Fixes during the runs: F82 (unseen waypoint not skipped), F83/F83b (optimistic route plan, path-length progress), required waypoints (owner's rule), narrow clearance only within 2 m (one run touched the vehicle at (2.9, 0.8)).
- Nearest-frontier baseline, scene 2 (runs/20261115_032432_nearest_scene2, 2400 s): floor 72.4 % (ours 85.8), map recall 44.7 % (66.4), F1 52.1 % (67.1), ATE 36.2 cm (28.8), stuck 7 (5), collisions 0 (0); never entered the building (ours did). evaluation/exploration_compare.py, docs/results/explore_compare_scene2.png. Replay checks on the scene 2 full-run recording: submap 8 37.2 cm vs 16 28.8 cm (keep 16); odometry scale +6.5 % 51.8 cm; scan heading correction 0.05/0.1/0.2: 65/69/110 cm (keep off) - remaining error is ~2 deg gyro heading drift.
- Nearest-frontier baseline, scene 1 (runs/20261115_041713_nearest_scene1, 1800 s): floor 84.9 % (ours 94.2), stuck 18 (1), ATE 17.5 cm (14.8), map F1 89.1 % (88.8), collisions 0. Average over both scenes: floor 90.0 vs 78.7 %, stuck 3 vs 12.5 per run, ATE 21.8 vs 26.9 cm. Report Table 9 + Figure 3; panel guide 9.4. All planned benchmarks done (3a-3g).
- Scene 2 error analysis (2026-11-15, recording of 20261115_022940): true gyro bias drifts 0.048 -> 0.050 -> 0.057 deg/s over 40 min (start calibration measured 0.048 correctly); heading error grows ~1.2 deg / 10 min. Replays: re-estimating the bias every 6 min from 30 s of data 38.6 cm; oracle per-segment bias (heading error 2.0 -> 0.8 deg) 43.3 cm vs 28.8 cm as recorded. Decision: no periodic gyro re-calibration - heading is not the limiting error; translation (leg odometry on open stretches, 26 % scan-match acceptance) is. ATE < 11 cm over 40 min in the rubble field is not reachable with the current sensing; it holds for ~17 min.

## 2026-11-15 to 2026-11-18 - Return to start, Phase II report, slides, README
- `c117bd5` (2026-11-15 13:08): after exploration the robot walks to its start point (or the profile's `return_point`)
  and stops; unit test `test_returns_to_start_point_after_exploration`. Recorded after both final runs, so no final run
  shows it.
- Phase II report (`docs/report_phase2/Phase2_Report.tex/.pdf`), architecture figures (`evaluation/report_figure_*.py`,
  `drawio_kit.py`, `pipeline_icons.py`) and slides (`G040_ppt_ordered.tex`, final page order for five speakers).
- 2026-11-18: README rewritten for the final system (`62185d3`), building claim corrected (`5edc3f9`). Not pushed.

## 2026-12-11 - Correction: the scene 2 robot did not pass through the building
- The 2026-11-15 entry above says "PASSED THROUGH THE BUILDING (... from t=218 s, out of the north doorway at t=594 s)".
  The true path in `runs/20261115_022940/trajectory.csv` does not support this: west part entered from the south at
  ~185 s and left south at ~297 s; north gap entered at ~602 s, inner room (0.86, 2.70) at ~640 s, left north ~669 s.
  No south-to-north crossing; closest true approach to the east-room waypoint 0.61 m. The robot counted waypoints as
  reached on its estimated pose (0.6 m radius). The nearest-frontier run reached only the south edge (206-263 s).
  Details: `KNOWN_ISSUES.md` K1.

## 2026-12-11 - Project knowledge base
- Added `CLAUDE.md`, `docs/project/OVERVIEW.md`, `ARCHITECTURE.md`, `DECISIONS.md`, `TASKS.md`, `KNOWN_ISSUES.md`,
  verified against the code, run folders and git history. Banners added to the stale plan files.
- Found while verifying: declared agent rates are not enforced (actual 20/20/20/2/4/20/2 Hz); every agent except the
  Supervisor catches its own errors; both final runs were recorded with uncommitted changes. See `KNOWN_ISSUES.md`.

## 2026-12-11 - Status audit
- `docs/project/STATUS_AUDIT.md`: every feature classified as completed / partial / completed-but-improper / pending /
  blocked, with evidence. Verified: 91 tests pass, but `test_overhead_estimate_is_small_and_scales` failed once in three
  full runs (flaky timing test); ground-truth audit 4/4 on the final scene 2 run; 0 agent errors in both final runs.
- Not verified live (simulator not running): return to start (only unit-tested), scene 2 building crossing (not achieved).
- Fix runs toward the target ATE < 11 cm / all accuracy > 95 % / 0 stuck: not started, owner chose "Not now".
- New tasks T20-T24 in `TASKS.md`.
## 2026-12-11 - Owner decisions recorded
- Scene 2 is not completed (building not passed; TC-02 reported wrongly). Operator route is reference only, optional.
  Measurement tools to be re-verified; benchmarks need a redo. Open question: remote control (not implemented).
  Recorded as D30-D34 in `DECISIONS.md`, tasks T25-T30 in `TASKS.md`.
- Committed the knowledge base, audit and scene 2 file. Not committed: the large replay `.npz` files (now ignored)
  and the accidental scene 2 re-score of `runs/20261113_213216/truth_eval.json` (T29).
## 2026-12-11 - Branch limo-ros2: plan for the AgileX LIMO Pro (ROS 2 Foxy)
- New branch `limo-ros2` from `improve/exploration` (`6a0f15e`). Plan in `LIMO_ROS2_PORT.md`, pins in `requirements-foxy.txt`.
- Verified: robot has a Jetson Orin Nano, Ubuntu 20.04, 360 deg YDLIDAR T-mini Pro (`/scan`), Dabai depth camera, IMU
  (`/imu`), wheel odometry (`/odom`), `/cmd_vel`. `rclpy` needs Python 3.8. Our runtime code parses as 3.8; all pinned
  dependencies have 3.8 ARM64 wheels; 89/91 tests pass on 3.8 (2 Python-fallback equivalence tests fail; compiled
  kernels identical to 3.12). PC WSL Foxy: rclpy OK, missing pip/scipy/OpenCV/Numba/cv_bridge.
- No robot code yet.
## 2026-12-11 - limo-ros2: robot adapter implemented and rehearsed
- New: `core/limo.py`, `agents/lidar_perception_agent.py`, `ros2_main.py`, `config/scenes/limo.json`,
  `evaluation/limo_mock.py`, `tests/test_limo.py`, `docs/project/LIMO_RUNBOOK.md`. Small shared changes:
  `robot.orientation()` in locomotion, `ray_sample_rate` in mapping, float32 Python fallbacks (grid, wavefront).
- Tests 99 passed on Python 3.12 and 3.8. Three mock missions over real ROS 2 Foxy (WSL): returned to start, 0
  collisions, 0 agent errors, ATE 3.2 / 3.9 / 6.8 cm. Fixed during rehearsal: Manhattan prior off for the LIMO (17 deg
  heading error), clearance 0.30 m and a front-bumper stop (box-corner graze). Simulator runs were not repeated; the
  shared changes keep the simulator path identical (all simulator tests pass).
- Ready for the robot: next is LIMO_RUNBOOK.md steps 1-5 on the real LIMO.

## 2026-12-11 (evening) - first runs on the real LIMO Pro, fixes

- Owner ran the robot (runs/limo_20261211_155543 .. _164529, copied from the robot): sensors OK (/scan 10 Hz 247 beams
  -110..110 deg, /odom 50 Hz, /imu 100 Hz); 2 runs without driving, 3 autonomous runs (0.15 m/s, stopped by Ctrl+C
  after 38-108 s); obstacles seen and avoided, re-planning works, 0 agent errors, safety stops 17-38 per run. Run
  _164529 has only manifest.json (process ended without saving; cause not known, likely the ssh session closed).
- Problems reported by the owner and found in the logs, and what was changed:
  - Same unreachable frontier re-picked ~60 times in 20 s, robot idle (run _155543): the boxed-in fallback in
    frontier_agent.py ignored retired frontiers. It now skips them.
  - Return to start never finished (run _161534 stopped 0.41-0.46 m away; check was 0.40 m): LIMO return radius 0.50 m.
  - No live map, no camera picture: new web page core/live_view.py, http://<robot-ip>:8080 (map, status, camera).
  - "explored %" rising while stopped: it is the share of the 16 x 16 m window; terminal now prints mapped m2.
  - "chair" detections were size-only obstacle blobs: labelled "obstacle" on the LIMO and not printed.
  - 10 s still at start: gyro calibration, now 5 s and announced.
  - Results lost when the process is killed: SIGHUP/SIGTERM now stop and save like Ctrl+C.
  - map.png now draws the travelled path and the plan.
- Verified: tests 100 passed (Python 3.12); mock mission over ROS 2 Foxy in WSL (runs/mock_limo_20261211_174717):
  returned to start, 0 agent errors, 0 unreachable repeats, web page served map and status (camera 404, mock has none).
  Not yet verified on the real robot.

## 2026-12-12 - depth camera for low obstacles, return on time, readable map and terminal (no robot access)

- Owner: robot hit a chair the lidar did not see; wants camera in the map, live map on PC and robot screen, visited
  places, only measured terminal output, reliable return, a use case. Full write-up: `docs/project/LIMO_STATUS.md`.
- Built: `core/depth.py` (depth image -> obstacles 4-40 cm above the floor, floor-plane fit measures camera height and
  tilt at start, camera layer lidar cannot erase; bumper stop and avoidance use it); return home on time (time kept back
  for the trip, reachable goal near the start, retrace along breadcrumbs); map for people (`core/live_view.render_map`,
  legend, sources by colour, visited floor, true-size robot, scale bar); terminal shows measured values with sources,
  agent chatter to `agent_log.txt`; photos every 1 m with map pose; mock robot now has the real 220 deg lidar field,
  a depth and colour camera and a 0.18 m box below the lidar plane.
- Verified (mock over ROS 2 Foxy in WSL): camera off 4 collisions with the box (`runs/mock_limo_20261212_000800_no_camera`);
  camera on 0 collisions (`_000330_camera_v1`, `_001103_camera`), returned to start; floor fit 0.152 m / 10.3 deg vs
  true 0.15 m / 10 deg. Tests 103 passed. Real robot: not tested (list in LIMO_STATUS.md section 5).
- Simulator path: the return goal is now a reachable cell within the return radius (was the exact point); other shared
  changes are switches that default to the old behaviour.


## 2026-12-16 - robot froze on its own path: keep moving (footprint clearing, recovery ladder, safe turns)

- Real robot, driving run `runs/limo_20261216_144914` (camera on) and a camera-off run: after ~50 s every target and
  the start were "unreachable"; the robot turned on the spot or stood still. No contact.
- Cause (measured on the saved map): 76 obstacle cells inside the strip the robot's body had driven over; with the
  0.30 m margin the robot could reach 1.7 m2 of 41 m2 seen free. Lidar-only cells give the same result, so not the
  camera. Source of the false cells not proven (likely pose drift and people behind the blind 140 deg rear); no raw
  recording existed.
- Built (ideas from Nav2: footprint clearing, clear-costmap/spin recovery; graded inflation):
  - floor the body drove over stays passable for the planner and the frontier reachability (`planner.PASSABLE`);
  - `core/recovery.py`: no 0.25 m progress for 10 s -> forget lidar marks within 1 m in front (camera layer and rear
    marks kept) and failed targets -> spin once -> return home; then starts again;
  - margin 0.30 m, 0.25 m when no route (`narrow_clearance_m`);
  - turn on the spot refused while the map (incl. behind) has anything inside the 0.21 m corner-sweep circle: edges
    clear first (`core/limo.sweep_escape`); recovery spin goes through the same checks;
  - `--record` saves /scan /odom /imu /cmd_vel /tf with ros2 bag; summary has longest_stall_s, recoveries,
    turns_edged_clear; mock robot: `--clutter` (2 chairs, walking person), contact now uses the true 322 x 220 mm body
    (the old 0.195 m circle counted legs beside the robot as hits).
- Verified: replay `python -m evaluation.limo_stuck_check runs/limo_20261216_144914`: path home NONE as saved, FOUND
  2.1 m after recovery clear. Tests 105 passed. Mock with clutter (WSL, Foxy), final code: 3 runs, 0 contacts
  (`runs/limo_20261216_154914`, `_155126`, `_155523`); 1 of 3 back at start, 2 ran out of time 2.5-3.1 m away while
  returning; driven 17-20 m. Before the turn check one run had 35 contacts (all turning on the spot by a chair leg).
  Old code (68be711) on the same mock: 0 contacts but quit after 23 s having driven 2.6 m.
- Not verified on the real robot yet.

## 2026-12-16 (later) - robot run with d52fddc froze in front of a wall: directional turn check

- Real robot run `runs/limo_20261216_160340` (`--record`, 180 s): explored, started home, stopped 0.8 m from the start
  at t=84 s with a wall front-left (owner confirmed). Forward refused by the bumper (correct, ~800 stops); every turn
  refused because the wall was inside the 0.21 m corner-sweep circle, although turning right moves the body away.
- Fixes: `core/limo.turn_clear` checks the next 30 deg of a turn in its own direction and turns the other way if only
  one side is blocked; when the bumper stops forward motion and nothing asks for a turn, the robot turns away from the
  obstacle; lidar map marks are used for turn checks only in the blind rear (in view, the live scan decides; stale
  marks 0.20 m ahead from a passing person boxed the mock in for 119 s); no reversing at all (both remaining mock
  touches were reversing into the walking person); a second Ctrl+C no longer aborts the program.
- Verified: tests 107 passed. Mock with chairs and walking person, before removing reversing: 3 runs, all returned to
  start, longest stall 7-9 s, touches 1/1/0 all while reversing (`runs/limo_20261216_1625*`.. see summaries).
  Not yet verified on the real robot.

## 2026-12-17 - batch 1 of the research plan: use the whole mission time (P1, P2, P4, P10)

- Research first (no code): `docs/research/01-05`; problems P1-P10 from the 16 Dec robot data.
- Built (code written by the Antigravity CLI from a spec, reviewed by Claude + a Claude reviewer agent, tests run by
  Claude): frontier wavefront no longer cuts corners A* refuses (`no_corner_cut`); boxed-in fallback picks only
  reachable frontiers; with `keep_exploring` the robot does not end at home when "nothing reachable": it forgives
  failed targets (at most every 15 s, "Second chance n") and patrols until the time budget sends it home; the recovery
  "return" rung is a temporary back-off (1 m or 20 s); [RETURN]/[RECOVERY]/[CAMERA] lines also in agent_log.txt;
  RECOVERY_SPIN state in trajectory.csv. Both switches are on only in the LIMO profile; the simulator path is unchanged.
  Mock robot: `--start x,y,yaw_deg`.
- Verified: tests 112 passed. Saved robot maps: cells the frontier field calls reachable but A* refuses 4 -> 0
  (164921) and 3 -> 0 (164553), 0 -> 0 elsewhere. Mock, 180 s, before -> after (same starts):
  wall 0.30 m: 78 s, 11.8 m driven, visited 7.4 m2 -> 153 s, 22.7 m, 13.1 m2, home;
  wall 0.25 m: 65 s, 9.4 m, 6.1 m2 -> 180 s, 20.8 m, 8.4 m2, NOT home (stuck 40 s on the way back);
  open: 69 s, 10.4 m, 8.0 m2 -> 148 s, 21.1 m, 8.7 m2, home; clutter (after only): 151 s, 22.2 m, home, 1 touch
  (mock person walked into the stopped robot). Before: all ended "none reachable" at 65-78 s.
- Open: getting home reliably after a long run (wall 0.25 m case), batches 2-4. Not tested on the robot yet.

## 2026-12-17 (later) - batch 2: escape when pinned, camera marks that expire only when re-viewed

- Robot run `runs/limo_20261217_131439` (batch 1 code, start 0.41 m from a wall): drove 3.3 m in 143 s, pinned with
  something 0.13-0.15 m at its left and ahead; every turn and forward refused, reversing disabled; touched a chair;
  map: pocket closed by camera-layer marks that never expire.
- Built (Antigravity wrote the code from specs batch2/2b/2c; two Claude review rounds found 6 issues, all fixed):
  safe reverse when pinned (only along floor the robot drove over with no lidar/camera mark, 0.05 m/s, max 0.30 m per
  escape, 1.0 m per 60 s, re-armed only by 0.30 m real forward travel or a 45 deg net turn); camera marks expire only
  after the camera kept looking at the place for 30 s without seeing it (marks out of view are kept); recovery
  "clear" forgets stale camera marks ahead but never within 0.30 m; near targets that just failed are skipped; at
  most 3 second chances per 60 s. Mock: `--trap`, `--trap-drive-in`; parallel mock script (separate ROS domains).
- Verified: tests 124 passed. Mock 180 s, final code: open / wall 0.30 / wall 0.25: 0 touches, all home, 21-24 m
  driven, longest stall 6-9 s. Batch 2a (time-only camera expiry) had 20 touches with the low box in the open run;
  fixed by the re-view rule. Clutter with a walking person: 2 touches while driving, not home (open: moving people).
  Trap: the reverse escape was not exercised in the mock (robot pinned only where the floor behind was never seen, so
  it correctly did not reverse). Not tested on the robot.

## 2026-12-17 (batch 3): robot run limo_20261217_142717 and three fixes
- Run 142717 (f38907c, 180 s): no touches, 9.8 m driven, home by its own estimate; back-and-forth U-turns. Camera
  snapshots show the cause: the robot was in a ~1 m aisle between a desk row and a chair row, and the only exit was
  where a person stood. The orange camera marks are real legs and chair bases (lidar-only map would open 16.6 m2 at
  15 cm clearance, but that floor is under the desks), so the clearance was NOT shrunk.
- An outside review (Antigravity, on 1d25cfd) was checked against the code: 3 points valid, 2 already fixed in batch 2,
  1 minor (skipped).
- Fixes: (1) the recovery spin now feeds gyro/odometry to SLAM (`LocomotionAgent.publish_odometry_only`); (2) a recovery
  back-off when stuck within 0.5 m of the start now drives to a driven breadcrumb 1-3 m away (in run 142717 it was
  cancelled at once); (3) zero-velocity update: SLAM holds the position when wheels and gyro report no motion (LIMO only,
  `SLAMAgent.zupt`, off in the simulator).
- Tests 128 pass. Mock 180 s: open 0 touches, home, 23.3 m; drive-in trap 0 touches, home, 23.3 m (batch 2: 9.5 m, not
  home); start inside the closed trap 0 touches, 0 m (no way out, as designed); clutter 5 touches, the first at v = 0
  (the walking person; moving people still open).

## 2026-12-17 (batch 4): pinned beside a table end (robot run limo_20261217_145055)
- Run 145055 (ee2783a, open space): explored well for 96 s (12.1 m, 9.0 m2 visited, no touches), then sent v=0, w=0 for
  80 s beside a table end on its left (camera mark 0.14 m at +94 deg; owner: nothing in front, behind or right).
  Both turns were rightly refused (a corner would hit the table), but forward edging was refused too: blocked_ahead's
  box is the body width + 4 cm, so a table edge running BESIDE the body counted as ahead. Reverse was refused by the
  same wide strip.
- Fix: `clear_straight_ahead` (body width + 1 cm) for the slow pinned forward escape only; normal driving keeps 4 cm.
- Tests 131 pass. Mock 180 s: open 0 touches, home, 23.0 m; drive-in trap 0, home, 22.1 m; clutter 3 (walking person).
- Open: loop p95 251 ms in run 145055 (budget 50 ms).

## 2026-12-17 (batch 5): doorways, return reserve, loop timing (robot runs 150508, 151148, 151544, 152808, 153538)
- Owner measured the doorways: 65, 75, 95 cm. On run 151544's map the walls at the doors are doubled (lidar line plus a
  camera line 5-15 cm beside it), so doors look ~30 cm narrower; no frontier beyond them was reachable at 0.20-0.30 m.
- Fixes: depth frames are skipped while the measured yaw rate exceeds 0.35 rad/s (`turning_too_fast`, count in
  summary camera.skipped_turning); narrow fallback margin 0.25 -> 0.20 m (0.15 m opened the doors on the saved map
  but drove into a chair leg in the clutter mock: 12 touches); return reserve 15 s + 1.25 x distance / speed cap
  (was 20 s + distance / 0.6 cap: 59 s kept for a 3.5 m trip that took 25 s); per-agent p95 time in summary.json.
- Tests 134 pass. Mock 180 s: open 0 touches, home, 23.7 m; drive-in trap 0, home, 24.4 m; clutter 0 touches, 24.2 m.
- Run 153538 had no depth frames at all ("camera none", a stuck camera node held the device: uvc_open res-6) and hit
  a chair; check `ros2 topic hz /camera/depth/image_raw` before each run.
- Seen on the robot, next: target switching across the map (10-13 m targets alternating with 1 m ones) makes it turn
  360 deg and back in free space.

## 2026-12-17 (batch 6): keep going forward
- Run 153538 alternated targets 10-13 m away (behind) with 1-2 m ones (ahead); a target straight behind cost only
  1.5 m against a novelty bonus worth up to 14 points, so the robot turned round again and again in free space.
- Fix (LIMO profile only; simulator defaults unchanged): `turn_cost_m` 4.0 (a target straight behind counts 4 m
  further) and a far-target penalty (each metre beyond `far_target_m` 4.0 counts double).
- Tests 137 pass. Mock 180 s: open 0 touches, home, 25.4 m, 12.2 m2 visited; drive-in trap 0, home, 23.8 m;
  clutter 0 touches, home, 26.2 m, 16.1 m2 visited, longest stall 6.5 s (best mock results so far).

## 2026-12-17 (batch 7): look-and-go escape, noisy floor fits (robot run limo_20261217_155602)
- Run 155602 (5b016d6): ~40 s rocking left-right at (-1.7, -0.3) with the camera marking something 0.14-0.18 m on the
  left while the right was open; the far target's route went left, so every recovery re-picked it. Floor fit was
  0.222 m / +2.1 deg / rms 10 mm (good fits 0.177-0.193 m, rms 2-5 mm).
- Fixes: LOOK_AND_GO (owner's car-driver rule): after 5 s without 0.25 m of progress, measure free distance every 15
  deg over -110..+110 (live lidar + camera points), turn to the open direction (>= 0.8 m) nearest the goal, drive
  straight up to 0.8 m at 0.10 m/s through the bumper checks, then drop the old target and replan; if none is open,
  turn 90 deg to the more open side and look again. Floor fits with rms > 6 mm are rejected.
- Tests 140 pass. Mock 180 s: open 0 touches, home, 19.8 m, 5 escapes (most moved 0.8 m); drive-in trap 0, home,
  19.4 m; closed trap 0 touches, 0 m (no way out); clutter 3 touches, all on the walking person's path at x ~2.8
  (earlier batches 0-6 there, timing-dependent), not home. Driven distance in open/trap-in dropped from ~24-25 m to
  ~19-20 m: escapes take time; to be judged on the robot.

## 2026-12-18 (O1): graded costmap and cleaner depth projection for 65-95 cm doorways
- Problem O1: on saved 17 Dec robot maps (`limo_reach`), doorways closed at 20 cm (`151544` 4/1583, `152808` 24/2782,
  `154803` 0/5663). Even with `--no-camera`, `151544` (15/2297 at 20 cm -> 753/2297 at 15 cm) and `152808` (32/3755 ->
  1900/3755) needed 15 cm lethal clearance; meanwhile camera smears (54% > 10 cm from lidar) closed `151544`/`152808`/
  `154803` even at 15 cm because `DepthInput.step` projected with current pose and checked 20 Hz yaw diffs on a 10 Hz
  SLAM pose (letting lagged turn frames leak in when `last_cmd[1]` dropped).
- Fixes (LIMO profile only; simulator defaults unchanged):
  - Shared graded costmap (`core/planner.py`, `agents/frontier_agent.py`, `agents/planning_agent.py`, `config/scenes/limo.json`):
    lethal radius `0.15 m` (3 cells, > 0.11 m half-width + 4 cm) with linear soft cost out to `0.30 m` edge clearance
    (`SOFT_CLEARANCE_M = 0.35 m` center-to-center, `SOFT_COST_WEIGHT = 4.0`), shared by A*, `smooth_path` (no shortcutting
    into the soft zone unless the A* segment is already there), and a compiled Numba Dijkstra kernel (`_dijkstra_kernel`)
    in `FrontierAgent`; `MappingAgent.min_door_dist = 4` on LIMO.
  - Timestamped depth pose + lidar suppression (`core/limo.py`, `core/depth.py`, `ros2_main.py`): interpolate pose and
    check turn rate (> 0.35 rad/s) at each depth frame's `header.stamp` from a 20 Hz pose buffer; drop camera obstacle
    hits within `0.10 m` of existing lidar walls (`filter_near_lidar`); `camera_max_range_m = 1.8`.
  - Added `--doors` scenario (0.75 m and 0.65 m gaps across 3 rooms) to `evaluation/limo_mock.py`.
- Verified:
  - Saved maps (`GRADED_COST=True`, no camera smear): `151544` 27/60 frontiers (17.4 m2), `152808` 48/82 (23.8 m2),
    `154803` 34/128 (33.3 m2), `155602` 65/144 (47.8 m2).
  - Tests: 142 passed (Python 3.12); Python 3.8 `py_compile` clean.
  - Mock 300 s (`scripts/limo_mock_par.sh`, before `599dae3` -> after O1):
    - `open`: 0 -> 0 touches, 286.6 -> 281.9 s (home), 38.94 -> 37.87 m, safety stops 53 -> 5, longest stall 10.1 -> 13.7 s.
    - `wall` (`--start 0.25,1.0,0`): 0 -> 0 touches, not home -> home (286.9 s), 29.59 -> 38.12 m, visited 11.6 -> 18.9 m2.
    - `trapin`: 0 -> 0 touches, 294.6 s home -> 300 s (returning), 39.44 -> 37.10 m.
    - `clut` (3 runs after vs 1 before): 33 -> 0 / 42 / 0 touches (all 42 in `clut2` at `x=2.86, y=1.82` on the walking
      person's path while `v=0`, 0 chair-leg touches in all 3 runs); `clut1` returned home in 298.9 s (visited 13.8 m2).
    - `doors` (new, 2 runs): 0 / 0 touches, 30.9 / 27.1 m2 mapped, 31.48 / 34.58 m driven, passed both 0.75 m and 0.65 m
      doors to `x = 6.19 / 6.50 m` (Room 3), ran out of 300 s while returning (O3).
- Not yet tested on the real robot (next: S4 room-to-room doorway check).

### 18 Dec - Batch O5 (loop speed) + LOOK_AND_GO / Recovery stall loop
- Real-robot runs on `6c723b9` (Batch O1):
  - `runs/limo_20261218_153006` (300.0 s): passed the 65 cm doorway into Room 4 and back out, mapping `73.4 m2` free
    (`13.4 m2` visited, `18.36 m` driven, `safety_stops: 169`, `escapes: 9`, `recoveries: []`, `longest_stall_s: 20.3`,
    `returned_to_start: false`), but hit `loop_ms_p95: 306.9` (`FrontierAgent: 422.3 ms`, `PlanningAgent: 216.4 ms`, `1578`
    overruns) causing forward-brake stutter, and stalled ~100 s next to a desk bar (`0007.jpg`) while `LOOK_AND_GO`
    reset and masked `Recovery.step()`.
  - `runs/limo_20261218_155309` (300.1 s, also `6c723b9`): `8.57 m` driven, `34.2 m2` free, `6.4 m2` visited,
    `loop_ms_p95: 122.5` (`FrontierAgent: 273.7 ms`, `PlanningAgent: 53.2 ms`), `448` stops, `14` escapes, `recoveries: []`;
    stalled ~90 s beside a parked rover (`0006.jpg`) while `turn_clear` flipped `-0.60`/`+0.60`, then pinned in the doorway
    (`0008.jpg`, `0.19 m at +48 deg`) beside a person's legs.
- Pass condition: speed up frontier detection / geodesic queries and A* (`detect_frontiers` < 25 ms and `a_star_search`
  < 10 ms on saved `153006` map; reduce `FrontierAgent` / `PlanningAgent` ms in 300 s mocks with `0` collisions on
  `open`/`wall`/`trapin`/`doors`), abort unmoving `LOOK_AND_GO` escapes after 2.5 s without resetting `Recovery`, and
  keep all pytest and Python 3.8 checks green without changing the simulator.
- Changes:
  - `core/grid.py` (`detect_frontiers`): slice per-component bounding boxes via `cv2.connectedComponentsWithStats` instead
    of scanning the full `321x321` grid per cluster.
  - `agents/frontier_agent.py`: inline integer Bresenham with `min_need` early-exit in `_visible_unknown`, and vectorized
    `_query_geodesic_dist` via `np.nonzero(np.isfinite(...))` with negative-index clamp.
  - `core/planner.py` (`GRADED_COST=True` only) & `ros2_main.py`: compiled binary-heap A* `_astar_kernel` via Numba
    `@njit(cache=True)` plus `planner.warmup()` before setting `t0` so step-0 JIT never eats the 5 s calibration window.
  - `agents/planning_agent.py`: `_is_path_blocked` uses `grid.is_occupied` (not `radius_cells=3`) within `0.40 m` when
    `GRADED_COST=True`, stopping repeated start-cell replans.
  - `ros2_main.py`: `FrontierAgent` runs on `step % 20 == 0` (1 Hz); `step_escape()` switches to straight drive after 2.0 s
    of blocked turn if ahead is clear, aborts after 2.5 s with `< 0.03 m` / `< 0.05 rad` progress, keeps `stall["anchor"]`
    unless `moved >= 0.25 m`, un-gates `Recovery.step()` from `escape is None`, and clears `escape` when `spin` fires.
  - `tests/test_limo.py`: added `test_compiled_astar_and_vectorized_frontier_helpers` and
    `test_step_escape_aborts_when_pinned_and_recovers_straight`.
- Saved `153006` map benchmark (laptop, after final edit): `detect_frontiers` `8.88 ms` median (`21.8 ms` max),
  `a_star_search` reachable `4.80 ms` median (`5.74 ms` max), unreachable `4.76 ms` median (`5.47 ms` max).
- Checks after final edit: Python 3.8 `py_compile` clean; `python -m pytest -q tests`: `144 passed`. 300 s WSL 5-way
  parallel mock suite (`scripts/limo_mock_par.sh`):
  - `open`: `0` collisions, `287.3 s` (returned to start), `33.8 m`, `24.5 m2` free, `11.2 m2` visited, `0` stops,
    `9.7 s` stall, `loop_ms_p95: 95.9` (`FrontierAgent: 48.6 ms`, `PlanningAgent: 13.0 ms`).
  - `wall`: `0` collisions, `286.2 s` (returned to start), `36.47 m`, `24.7 m2` free, `17.1 m2` visited, `0` stops,
    `10.8 s` stall, `loop_ms_p95: 114.8` (`FrontierAgent: 40.8 ms`, `PlanningAgent: 66.7 ms`).
  - `trapin`: `0` collisions, `287.7 s` (returned to start), `40.06 m`, `24.2 m2` free, `21.9 m2` visited, `0` stops,
    `10.6 s` stall, `loop_ms_p95: 111.6` (`FrontierAgent: 50.3 ms`, `PlanningAgent: 15.7 ms`).
  - `clut`: `22` collisions (all at `(2.98, 1.78..1.81)` / `(2.76, 1.75)` pinned next to depth obstacle/corridor while
    recovering), `300.0 s`, `21.69 m`, `24.2 m2` free, `14.1 m2` visited, `25` stops, `111.2 s` stall,
    `loop_ms_p95: 69.6` (`FrontierAgent: 42.8 ms`, `PlanningAgent: 14.3 ms`).
  - `doors`: `0` collisions, `300.1 s`, `30.65 m`, `27.8 m2` free, `17.5 m2` visited, `41` stops, `32.8 s` stall,
    `max_x: 6.40 m` (Room 3), `loop_ms_p95: 97.2` (`FrontierAgent: 41.0 ms`, `PlanningAgent: 14.2 ms`).
- Next: robot re-test at the same start spot (with corridor/doorway clear) to confirm `loop_ms_p95 < 80 ms` and `Recovery`
  acting instead of 100 s `LOOK_AND_GO` stalls; then check `turn_clear` left-right flip latch if rocking still occurs.

### 18 Dec - O1 depth floor-fit tolerance (real-robot doorway & aisle seal)
- Real-robot runs on `c3b6ab9`:
  - `runs/limo_20261218_162335`: `loop_ms_p95: 48.3 ms` (`FrontierAgent: 22.0 ms`, `PlanningAgent: 10.8 ms`), `294.1 s`
    (`returned_to_start: true`, dist `0.428 m`), `25.45 m`, `55.5 m2` free, `4.7 m2` visited, `recoveries: 4x clear`,
    `longest_stall_s: 17.4`, `0` touches — but looped in a hallway ring without entering any of the 3 rooms because
    `floor_fit` was rejected (`0.218 m, +1.9 deg, rms 0.0091 m`) and fallback `pitch=0.0` painted `402` orange cells across
    every doorway (`limo_reach` @ 15 cm: `21/3538` / `3.1 m2` vs `645/3723` / `26.3 m2` `--no-camera`; `498/3723` even @ 30 cm).
  - `runs/limo_20261218_163000`: `loop_ms_p95: 39.3 ms`, `9.49 m`, `63.8 m2` free, `6.7 m2` visited, `11` recoveries,
    `longest_stall_s: 155.2` (pinned `t=81..233` at `(-2.06, +1.05)` with a `cam=True` cell at `bx=-0.01, by=+0.14`
    plus `lidar 0.18 m at +53 deg` blocking both `turn_clear` sides; `floor_fit` rejected `0.236 m, +4.1 deg, rms 0.0093 m`,
    `562` orange cells; `limo_reach` @ 15 cm: `1147/4090` vs `2000/4251` `--no-camera`).
  - `runs/limo_20261218_163527`: `loop_ms_p95: 52.6 ms`, `300.0 s`, `30.02 m`, `78.4 m2` free, `15.9 m2` visited,
    `3` recoveries (`2x clear`, `spin`), `longest_stall_s: 27.8`; touched a low black table/chair bar (`0029.jpg`) returning
    at `t=276..300 s`, and took mid-aisle U-turns after `floor_fit` rejection (`0.226 m, +2.8 deg, rms 0.0092 m`) painted
    `1,644` orange cells (`limo_reach` @ 20 cm: `0/2986` vs `923/3386` `--no-camera`).
- Pass condition: accept real Dabai tilted glossy-tile floor fits (`0.201..0.236 m, +0.8..+4.1 deg, rms 9.1..10.0 mm`) while
  still rejecting impossible mounts (`0.288 m, +9.4 deg`) and excessive non-planar noise (`> 11 mm RMS`), keeping all
  unit tests green and 300 s mocks safe.
- Changes:
  - `core/depth.py` (`fit_floor`): updated defaults `max_height_err=0.06`, `max_rms=0.011` (up from `0.04` / `0.006` set in
    `d6a0ccd`, which rejected all 5 Dec 18 robot floor calibrations).
  - `tests/test_limo.py`: replaced `test_fit_floor_rejects_noisy_plane_with_rms` with
    `test_fit_floor_accepts_dabai_tile_noise_and_rejects_excessive_rms`.
- Checks after final edit: Python 3.8 `py_compile` clean; `python -m pytest -q tests`: `144 passed`. 300 s WSL 5-way
  parallel mock suite (`scripts/limo_mock_par.sh`):
  - `open`: `0` collisions, `290.7 s` (returned to start), `36.15 m`, `23.6 m2` free, `19.2 m2` visited, `36` stops,
    `12.0 s` stall, `loop_ms_p95: 100.5`.
  - `wall`: `2` collisions (`(2.53, 1.43)` / `(2.61, 1.47)` grazing the low box corner), `284.6 s` (returned to start),
    `37.02 m`, `24.5 m2` free, `20.4 m2` visited, `1` stop, `9.5 s` stall, `loop_ms_p95: 100.1`.
  - `trapin`: `0` collisions, `286.7 s` (returned to start), `36.01 m`, `23.8 m2` free, `16.8 m2` visited, `0` stops,
    `13.7 s` stall, `loop_ms_p95: 107.4`.
  - `clut`: `2` collisions (`(2.67, 2.65)` and `(2.85, 2.90)` at `v=0.00`), `288.0 s` (returned to start), `36.22 m`,
    `23.6 m2` free, `19.2 m2` visited, `33` stops, `13.1 s` stall, `loop_ms_p95: 141.9`.
  - `doors`: `0` collisions, `286.7 s` (returned to start), `32.53 m`, `25.6 m2` free, `14.7 m2` visited, `8` stops,
    `13.6 s` stall, `max_x: 3.62 m` (Room 2), `loop_ms_p95: 102.6`.
- Next: robot re-test (check `[CAMERA] floor plane fitted:` prints instead of `REJECTED`, verify entering rooms & no orange
  floor sealing). After robot data, address pinned `r=0.14 m` close-range trap / rear-backup (`163000`) + O2/O4.

## 2026-12-21 - LIMO: motion, SLAM, camera and exploration rebuilt after the freeze of run 111233

- Goal: owner's takeover request: explore every room autonomously without touching anything, no freezing, no repeated
  areas, end at the start. Evidence and tables: `docs/results/limo_rebuild_2026-12-21.md`.
- Root causes, from the raw bag of `runs/limo_20261221_111233` and 22 other recordings: escape rules that undid each other
  (turn direction swapped every 0.45 s); a planner and a safety check that disagreed; a wrong floor plane accepted since
  `1e58a0c`; ICP accepting 12-48 % of scans; people never cleared from the lidar map; "seen" taken for "covered".
- Added: `core/local_motion.py` (safety check, manoeuvre planner, bump detection), `core/scan_map.py`,
  `agents/coverage_agent.py`, `evaluation/limo_sim.py` + `evaluation/worlds/lab.npz`, `evaluation/limo_results.py`,
  `tests/test_limo_motion.py`. Removed from `core/limo.py` / `ros2_main.py`: turn-away, edging, capped reverse,
  look-and-go. 17 tests of those rules (one of them required the wrong floor plane) are replaced by 13 tests of the outcome.
- New behaviour of `ros2_main.py`: does not start without depth images (`--allow-no-camera` overrides); saves raw depth
  frames with the snapshots; compiles everything before driving.
- Simulator path (`main_agentic.py`) unchanged: every new behaviour is off by default.
- Checks: 140 tests pass; simulation without people 70/70 runs without a touch (normal and hard mode); ROS 2 Foxy /
  Python 3.8 rehearsal: 0 collisions in open, doors, trapin, 6 in clutter (at the walking person).
- Correction of a mistake found on the way: the first comparison of coverage radii was invalid (the wide pass ended at
  t = 0); fixed and repeated.
- **Not verified on the robot yet.**
- Next: robot runs S1-S6 (`HANDOFF_ANTIGRAVITY.md` section 7), then the results table.

## 2026-12-22 - LIMO: why the rooms were not entered; sensor mounting, rooms first, curves

- Robot runs of `8c1c19d` on 21 Dec: `limo_20261221_143620`, `_144912`, `_150122`. No reported collision, back at the start
  (13 cm by tape in the second run), no freeze. No room entered; brake - turn - drive.
- Causes, from the recordings: lidar taken as centred (it is 0.12 m ahead, turned -10.5 deg; camera +3 deg); the
  hidden-floor rule closed all three doors; floor seen from the door counted as covered; map window too small.
- Changed: `evaluation/limo_mount.py` (new, measures the mounting), `core/limo.py`, `core/depth.py`, `core/grid.py`,
  `core/local_motion.py` (curves, waiting for moving people), `agents/coverage_agent.py` (rooms first, no long trips for
  small patches, start point within 5 cm), `core/live_view.py` (one clear layout), `ros2_main.py`, `limo.json`.
- Correction: the chair leg of run 111233 was 16 cm ahead of the bumper, not 4 cm (wrong lidar position).
- Correction: simulated wheels stood still while a person gave way; people runs repeated after the fix.
- Checks: 147 tests pass; hard-mode simulation: 70 runs without people, 0 with a touch, every room entered, all within
  0.3 m of the start; 20 runs with people, 4 with one touch; ROS 2 Foxy rehearsal: see the results document.
- **The corrected version has not run on the robot yet.**
- Next: robot runs at 0.15 and 0.25 m/s, then the results table.

## 2026-12-22 (afternoon) - LIMO: robot runs of 676b07b; room by room; small things kept further away

- Robot runs `limo_20261222_110958` (0.15 m/s, clean, 2 rooms) and `_112426` (0.25 m/s, 3 rooms, pushed a parked rover).
- Causes from the bags: the rover was black (depth camera saw its top only) and the margin was 3 cm (1.2 cm turning on
  the spot); rooms were entered and left at once by design; three manoeuvres in one aisle; 66 s of manoeuvres at
  0.12 m/s made the robot look slow. Slow typing = Wi-Fi (ping 9-256 ms), robot processor 78 % idle.
- Changed: `core/limo.py` (small things +5 cm), `core/planner.py` (+1 cell for small map blobs), `ros2_main.py` (camera-only
  things +5 cm, scan matcher window = map window, third manoeuvre in one place gives the target up, time left for the
  coverage agent), `agents/coverage_agent.py` (room by room with a time share, hall over 30 m2), `core/live_view.py` (map
  and camera side by side), `evaluation/limo_sim.py` (rover with unseen wheels, `labrover`, `rooms6`, per-room coverage).
- Found in simulation: the scan matcher had its own 10 m window (robot lost 9.5 m from the start); fixed.
- Checks: 148 tests; simulation and rehearsal in `docs/results/limo_rebuild_2026-12-21.md` section 9.
- **This version has not run on the robot yet.** Next: robot runs at 0.25 m/s with `--max-time 600`.

## 2026-12-22 (evening) - LIMO: robot runs of e2a5d01; held curves; stuck twice -> back off; time-aware targets

- Robot runs `limo_20261222_134742` (600 s, back at the start, chair bases touched in two rooms, 14 give-ups in one room)
  and `_135921` (300 s, back at the start, nothing within 10 cm, third room skipped).
- Causes from bags and depth snapshots: office-chair and stool star bases below the lidar and black for the camera held
  15 curves; the margins of 22 Dec did not decide the stuck room (replay with and without: same); after give-ups the next
  target led out the same way; a 15.6 m target was chosen with about 40 s left.
- Changed: `core/local_motion.py` (held curve = bump), `ros2_main.py` (two give-ups in one place -> back off the way it came),
  `agents/coverage_agent.py` (give-up blocks 1.5 m; no target or room beyond the time left), `core/live_view.py` (page reloads
  on a new run), `evaluation/limo_sim.py` (office chair, `laboffice`).
- Checks: 150 tests; held-curve replay on 25 robot bags; simulation table in the results file section 10. Office-chair
  touches are not solved (same in both versions). **Not run on the robot yet.**

## 2026-12-22 (night) - LIMO: chair arms kept in the camera map

- Cause of the office-chair touches found in simulation: thin arms gave fewer depth points per cell than `min_points` and
  the floor beside them cleared the cell. Floor points no longer clear a cell with an obstacle point in the same frame.
- Simulator: black wheels give no depth (was: floor seen through them).
- Checks: 151 tests; real depth snapshots of 3 robot runs (no doorway closed); simulation 11 worlds x 4 runs: office
  chairs 2 touches in 1 run (was 51 in 3), other worlds 0 except the known 9 cm box. **Not run on the robot yet.**

## 2026-12-22 (late) - LIMO: robot run 151556 of 460a112; back out after a bump; clean exit

- Run `limo_20261222_151556` (600 s): 5 rooms, 71.3 m2 covered (run 134742: 4 rooms, 47.3 m2), safety stops 263 (1151),
  no "three manoeuvres" give-ups (22), 5 bumps stopped; two touches, each 1-3 s after a bump, while driving on forward.
- 5903915: after a bump, back 10 cm straight first. 389e907: live page server stopped before ROS shuts down (exit abort).
- Results file section 11. Open: aisles in the hall not entered (one of four); robot run of 2dd2e9a + 5903915 + 389e907.

## 2026-12-22 (evening, 16:00) - LIMO: robot run 154200 of 2dd2e9a

- No scan point within 3 cm of the body in the whole run (first such run of the three 600 s runs); 4 rooms (2 as hall),
  64.5 m2 covered, back at the start. One 46 s boxed-in stall among stool legs after a bump followed by a forward
  manoeuvre (corrected in 5903915, not yet on the robot). Results file section 12.

### 2026-12-22 17:00 - keep the target while the time left shrinks

- Run 154200, 501-513 s: at the aisle entrance the robot got 5 new targets in 11 s. Each target was dropped a few
  seconds after it was chosen because the time-left rule (`coverage_agent.py`, added in 460a112) also applied to the
  target already being driven to.
- Fix: the time rule no longer drops the current target; only new candidates are checked. The return-home rule is
  separate and unchanged. Test `test_the_target_is_kept_while_the_time_left_shrinks`; 152 tests pass. Not yet run on
  the robot.

### 2026-12-22 18:00 - follow a longer way round to a room

- Run 154200, 39-56 s: 3 m from the far room (-1.1, -6.4) the map closed the short way (east side). The planner found
  a longer way round (25 -> 61 waypoints), which first leads back north. The "no progress in 20 s" rule counted only
  getting closer than the best distance so far, so it gave the room up at 56 s. Run 151556 reached the same room
  through the corridor at x = -0.6.
- Fix (`coverage_agent.py`): when the way gets more than 1 m longer (`ROOM_DETOUR_M`) the 20 s clock starts again;
  one room goal gets at most 120 s (`ROOM_GOAL_MAX_S`), so a way that keeps changing cannot hold it for ever. Test
  `test_a_longer_way_round_to_a_room_is_followed_but_not_for_ever` fails without the reset; without the cap the room
  is kept for ever. 153 tests pass.
- Simulation (8 worlds x 4 runs, 0.25 m/s): batch TK (d7549c0, keep the current target) and RG (this fix) give the same
  table as BK: touches doors 10 in 1 run, laboffice 2 in 1 run, all others 0; 32/32 back home. RG output is identical
  to TK: no simulated world has the longer-way-round case. Robot run pending.

### 2026-12-22 18:30 - robot run 161134 (d7549c0) analysed; boxed-in places remembered

- Run 161134, 582 s, back at the start (own estimate 0.03 m), 44.1 m2 covered of 127.8 m2 mapped, 8 bumps, longest
  stall 95.7 s, clean exit (389e907 confirmed on the robot). Details and time losses: results section 13.
- Fix: the place where targets are given up twice is remembered for the run; no room or target within 1.0 m. The
  corner where it was boxed in for 100 s had been chosen again as a 1.6 m2 room (134 s, 312-359 s).
- Tried and reverted: keeping the target inside a room (simulation `laboffice` touches 2 -> 29). DECISIONS section C.
- 154 tests pass; simulation batch SB identical to RG. Not yet on the robot.

### 2026-12-29 - LIMO simulator: world `pocket` (task L-S1)

- Added `pocket` to `evaluation/limo_sim.py`: modelled on run 161134 (corner with office chairs and a low box; second
  room behind a 0.80 m doorway with a door open 80 deg and a door stop no sensor sees). Results: section 14 of
  `docs/results/limo_rebuild_2026-12-21.md`. 8 runs (door at 70 and 80 deg): room 2 entered in 1; one run touched an
  unseen chair wheel while turning on the spot on its way home.
- Found: on the way home the "given up twice" back-off is off (`not force_return` in `ros2_main.py`). Not changed: the
  simulator cannot show whether a back-off would help (an overlapping body cannot move there).
- 154 tests pass. No change to the robot code.

- 29 Dec, LIMO (branch `wip/limo-bump-marks`): full simulator batch for `f322a91`: 8 worlds identical to the baseline,
  `pocket` seed 0 touches 57 to 29, stall unchanged (181.5 s). Tried a retrace escape (drive the own path backwards);
  no improvement, reverted. Tables: section 15 of `docs/results/limo_rebuild_2026-12-21.md`. 155 tests pass.

### 2026-12-29 - correction and merge

- Correction of the 29 Dec entry "an overlapping body cannot move there": the simulated body backs off 2-4 cm after each
  touch (trajectory of `pocket` seed 0); it stays because camera, map and bump marks surround it.
- `wip/limo-bump-marks` (f322a91 + 9b577c5) merged into `limo-ros2-robot`: 8-world batch identical to SB, `pocket` seed 0
  touches 57 -> 29. Retrace escape rejected (results section 15).

### 2026-12-30 - LIMO simulator: `pocket` walls were outside the simulator grid (L-S8 withdrawn)

- Traced why room 2 of `pocket` was never entered: the robot reached the doorway, but the cells behind it were never
  passed by a lidar ray (log-odds 0.0). The simulator grid is +-8 m and the world's walls reach x = 10 m; `World.box`
  cut them off silently, so rays into room 2 returned nothing.
- Fix in `evaluation/limo_sim.py` only (test first, 156 tests pass): boxes outside the grid raise; `pocket` uses a
  +-10.5 m grid. Rerun (4 seeds, `--hard --speed 0.25 --max-time 300`): room 2 entered and home 4 of 4, max stall
  11.7-17.3 s (was 181.5 s on seed 0); touches 9 / 0 / 18 / 0 on unseen chair wheels (L-S3). Robot code unchanged.
  Results: section 16 of `docs/results/limo_rebuild_2026-12-21.md`.
- Same day, `lab`, `labchairs`, `laboffice` at 600 s (4 seeds each, `--hard --speed 0.25`, robot code 79526cf): every
  room entered in all 12 runs, home 12 of 12, visited 86-93 % of the floor, max stall 7.0-16.6 s; touches only in
  `laboffice` seed 0 (18, office-chair wheels at (4.8, -2.8) and (3.8, 5.6), L-S3). The 16-17 of 20 rooms in section
  15 of the results file are 300 s runs. Source `runs/sim/RM_lab/` (git-ignored).

## 2026-12-30 (evening, LIMO): robot run 144914 evaluated; aisle and table findings

- Robot run `limo_20261230_144914` of `217a4f5` (600 s, 0.25 m/s): back at the start (0.04 m, own estimate), 98.4 m driven,
  72.4 m2 covered (161134: 44.1), 2 bumps (8), longest stall 23.0 s (95.7). `docs/results/limo_rebuild_2026-12-21.md` 18.
- Aisle dead end 301-386 s and the floor under the table blocks analysed (same section). A back-out change was tested in
  the new simulator worlds `aisle` / `aisle_in`, made `aisle_in` worse in 2 of 4 seeds and was reverted.
- Kept (no change in behaviour, simulator results identical): a failed manoeuvre logs the marks within 15 cm of the body
  by source; agent lines in `agent_log.txt` use the mission clock (they were 10 s ahead); worlds `aisle`, `aisle_in`.
- Table floor (L-S10): an offline check on run 144914 could not tell targets under the tables from open-floor targets
  fairly, since only the final map was saved. Runs now save `maps/<t>.npz` every 60 s (map + camera marks, about 10 KB
  each in simulation), so the next robot run can show what the robot knew when it chose each target. No behaviour change.
- Aisle back-out (L-S9): backing out now leads to the last place where the robot had room to turn (not always 0.9 m
  straight back). Simulation: 9 worlds identical, `aisle_in` seed 0 stall 44.8 -> 22.4 s, one `aisle` run brushes the same
  chair arm longer (0.0 -> 0.1 s). Results section 18. Needs the next robot run to confirm.
- Table floor (L-S10): new simulator world `tables` reproduces it (24 of 110 targets under the tables). A rule using
  "floor the camera never saw near a long camera-marked frame" had no effect (the camera sees over low frames) and was
  reverted. Still open; the map snapshots of the next robot run are the next evidence.


## 2026-12-30 (night, LIMO): robot run 164915 evaluated

- Robot run `limo_20261230_164915` of `303b09b` (900 s cap, 0.25 m/s): the coverage agent found no reachable uncovered
  floor at 725 s and drove home (0.04 m, own estimate, 792 s). 136.4 m driven, 98.2 m2 covered of 130.8 m2 mapped free
  (144914: 72.4), 4 rooms, 0 bumps (2), 0 recovery back-offs (4), longest stall 18.3 s (23.0), no lidar point within 3 cm
  of the body in 7936 scans (44 in 144914, same method), 0 agent errors. Results section 19.
- Aisle visited twice without a bump; no back-out ran (L-S9 back-out still unconfirmed on the robot). No table-hall
  target left unreached; L-S10 has no fix and stays open.
- Run copied to `E:\project_phase1\best_results_backup\limo_20261230_164915`.
- Next (owner, 31 Dec): repeat robot runs and scenarios, then the crime-detection model (after the open tasks).


## 2026-12-31 (LIMO): robot runs 142654 and 144600 evaluated; star-base marks kept

- Two robot runs of `303b09b` (900 s, 0.25 m/s): 142654 (same start) 3 bumps, 92.1 m2 covered, 6 rooms; 144600 (start
  turned 180 deg, chair in front) 0 bumps, 107.8 m2, 4 rooms. Both home by their own estimate (owner: at the start mark).
  Results section 20. Board confirmed: NVIDIA Orin Nano Developer Kit, 6 cores, 7.3 GiB.
- Cause of two bumps: the doorway recheck forgot the lone camera marks of stool and chair base arms. Fix in
  `ros2_main.py` `forget_specks` (keep lone marks within 0.35 m of a thin lidar post); acceptance test first; 158 tests
  pass; simulator 40 runs unchanged against sections 17-18. Status line label for the back-off corrected.
- Aisle stops were a real table foot rail; the 144600 stall was under a table (L-S10, still open).
- Runs copied to `E:\project_phase1\best_results_backup`. Not yet on the robot: copy the code, then repeat runs.

## 2026-12-31 (evening, LIMO): first robot run of the star-base fix

- `limo_20261231_162245` (`9ac6258`, 900 s cap): finished by itself at 792 s, home at 828 s, 108.1 m2 covered, 6 rooms,
  0 touches (owner), 0 near-body scans, longest stall 13.8 s, 132 safety stops (622 in 142654), 18 % re-driven. One
  bump line at 430 s without a seen touch. Battery 11.4 -> 11.1 V. Results section 21. Backed up.
- Next (owner): 2 repeats of this code, 1 scenario run (person walking past, half-open door), 1 run in another area.

## 2026-12-31 (night, LIMO, no robot): tables-world SLAM hold traced; a matcher fix tried and rejected

- Paper notes: table of the three 900 s runs of 31 Dec (`improve/exploration` `7be3c4a`). Figure
  `docs/results/limo_before_after_2026-12-31.png` (142654 vs 162245).
- Simulator world `tables` ends 1.6-2.3 m off in all seeds: in the first 13 s the scan matcher held the position while
  odometry moved 1.6 m (walls 4 m to the side stored as rows of dots). Reproduced offline with exact odometry.
- Fix tried: join neighbouring hits under 0.5 m before inserting a scan. `tables` 0.05 m, robot replays unchanged, but 8
  seeds of the chair worlds got worse (touches, stalls up to 462 s, laboffice visited 88.6 -> 79.6 %). Reverted;
  recorded in DECISIONS section C and KNOWN_ISSUES. Code unchanged since `9ac6258`.

## 2026-12-31 (late night, LIMO, no robot): look before driving after a turn

- Simulator world `tables` start moved to a corner (SLAM error 1.6-2.3 m -> 0.02-0.05 m). With a correct map it still
  touched a table's low frame in 7 of 8 seeds, each time just after a fast turn while following the path (camera skips
  frames while turning, lidar passes over the bar).
- New rule (D42): forward speed waits until the camera has looked within 20 deg of the heading; path following and
  straight manoeuvre drives only. 44 simulator runs: touch steps 292 -> 8, longest stall 26.5 s, visited -0.9 points.
  Two other versions tried (all moves: 134 s stalls; path following only: 134 touch steps). Tests first; 160 pass.
- Not on the robot yet: the next robot runs should use this commit.
