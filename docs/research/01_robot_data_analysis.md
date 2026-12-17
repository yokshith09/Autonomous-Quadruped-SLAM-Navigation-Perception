# 01 - LIMO real-robot data analysis (16 Dec 2026 runs)

Research only. No code or config was changed. All numbers come from `summary.json`, `trajectory.csv`, `agent_log.txt`,
`occupancy_log_odds.npy`, `camera_layer_log_odds.npy`, `bag/metadata.yaml` of the run folders, or from small
analysis scripts run on those files. Throwaway scripts: `...\scratchpad\analysis\s*.py` (not part of the repo).
There is no ground truth, except the owner's eyeball for run 163003. Where I say "estimate", it is not measured truth.

## (a) Summary

The robot does not stop early because of the time budget. In the 6 runs on the latest code (6b7cab1) the time budget ended
exploration in only 2 runs (164048, 165055); there it left 14-32 s unused. The other runs ended much earlier:
one ("none reachable") at 96 s, and three at 57-74 s with 59-68 % of the 180 s unused. Those three are the "start beside a
wall" runs. In them the map around the start is closed by obstacle marks, the frontier agent sends the robot at targets
that are unreachable by construction, all targets get blacklisted, and then "no candidate left" or the recovery "return"
rung sends it "home". The robot is still near the start, so "Back at the return point" fires at once. This is the main
cause of "it finishes very early and does not explore". Other measured faults: the frontier agent and the A* planner
disagree on what is reachable (diagonal corner cutting, proven on the final maps); the recovery spin often does not
rotate (0.00-1.88 rad of 6.3 rad asked in 3 of 4 runs); SLAM heading loses the turn during a recovery spin (up to
107 degrees different from wheel odometry); and the position estimate is wrong by about 0.5-1 m when it says "home".
Loop time is also too slow in open places (median step 52-56 ms against a 50 ms budget).

Code versions (manifest.json): 143246 = 5aabae7; 143528 = 2bbaad3; 144616, 144914, 145448 = 68be711; 160340 = d52fddc;
163003, 164048, 164553, 164745, 164921, 165055 = 6b7cab1 **with uncommitted changes** (unknown content; repo HEAD
9413511 differs from 6b7cab1 only in `core/depth.py`, `ros2_main.py` (7 lines), mock and a test). File:line below are from HEAD.
Mock runs (151116...162946, 170735) are excluded. Run 170020 is not in the data (only the results doc).

| Run | Code | Mode | max_time | Cap m/s | Record | Recovery ladder in code |
|---|---|---|---|---|---|---|
| 143246 | 5aabae7 | **no-drive** | 60 | 0.20 | no | no |
| 143528 | 2bbaad3 | **no-drive** | 120 | 0.20 | no | no |
| 144616 | 68be711 | **no-drive** | 120 | 0.20 | no | no |
| 144914 | 68be711 | drive | 180 | 0.15 | no | no |
| 145448 | 68be711 | drive (backup folder only) | 120 | 0.15 | no | no |
| 160340 | d52fddc | drive | 180 | 0.15 | yes | yes |
| 163003, 164048, 165055 | 6b7cab1+ | drive, open place | 180 | 0.15 | yes | yes |
| 164553, 164745, 164921 | 6b7cab1+ | drive, **start beside wall** | 180 | 0.15 | yes | yes |

## (b) Findings per question

### Q1. Time budget: how exploration ended

Return rule: `ros2_main.py:545-549`: `need = 20 + dist_home / (0.6 * MAX_V)`; return starts when `t > max_time - need`.
With cap 0.15 this is 20 s + 11.1 s per metre of estimated distance. Frontier agent finishes on `force_return`
(`frontier_agent.py:453`), on "no candidate" (`:622-627`, `:639`, `:787`), and says home when its own estimate is within
0.50 m of (0,0) (`:349-351`, radius set in `ros2_main.py:135`).

| Run | max_t | Ended at | Exploration ended at | Why exploration ended | Return phase | Unused | Unused % |
|---|---|---|---|---|---|---|---|
| 163003 | 180 | 111.3 | 96.2 | "99 frontier(s) left, none reachable" (not time) | 15.1 s | 68.7 s | 38 % |
| 164048 | 180 | 166.1 | 123.6 | time budget [RETURN], est 3.28 m away, reserve 56.4 s | 42.5 s | 13.9 s | 8 % |
| 165055 | 180 | 147.7 | 125.9 | time budget [RETURN], est 3.09 m away, reserve 54.1 s | 21.8 s | 32.3 s | 18 % |
| 164553 | 180 | 57.3 | 49.7 | recovery rung "return" (clear 20.6, spin 30.7, return 49.7) | 7.6 s | 122.7 s | 68 % |
| 164745 | 180 | 68.0 | 68.0 | "No candidate left" after ~60 unreachable targets; est 0.27 m from start so "Back at return point" in same step | 0 | 112.0 s | 62 % |
| 164921 | 180 | 73.5 | 73.0 | recovery rung "return" (clear 22.4, clear 43.8, spin 53.9, return 73.0) | 0.5 s | 106.5 s | 59 % |

Mean unused over these 6 runs = 456.1 s of 1080 s = **42 %**. Only 164048 used more than 90 % of the time.
Older code (no recovery ladder, not comparable):

| Run | max_t | Ended | What happened |
|---|---|---|---|
| 144914 | 180 | 169.0, Ctrl+C | "No candidate left" at 50.2, 66.7, 84.3, 114.9 (exploration resumed each time); [RETURN] at 142.7 in "retrace" mode; return target unreachable 114 times; robot idle from ~140 s, 1.56 m from start; never home |
| 145448 | 120 | 91.0, Ctrl+C | [RETURN] at 46.9 with est 4.8 m from start (reserve 73 s); return target (0,0) "unreachable" 37 times, 1.2 s apart; robot IDLE 41 s (50-91 s) at 5.2 m from start |
| 160340 | 180 | 180.0 | first "86 frontier(s) left, none reachable" at 63.7 s; robot did not move for 97 s (see Q2); recovery "return" at 120.0; [RETURN] at 151.2; ended "while returning", est 0.75 m from start |

No-drive runs (robot not moving, so only the budget rule acts): 143246 ended 39.9 of 60 s (20.1 s unused, 34 %);
143528 97.6 of 120 s (22.4 s, 19 %); 144616 97.1 of 120 s (22.9 s, 19 %). All three: "Exploration time used up" at
max_time - 20 s. So the fixed 20 s reserve alone costs 11 % of a 180 s run, 17-33 % of a 60-120 s run.

Return reserve vs real return: 164048 reserved 56.4 s, used 42.3 s (avg 0.088 m/s); 165055 reserved 54.1 s, used 21.7 s
(0.126 m/s). The 0.6 x cap rule is slightly safe in one run and very safe in the other.

Does the map stop growing before the end? Time when mapped free area reached 99 % of its final value (from `[MAPPING]`
log lines):

| Run | 99 % of final free area at | Run length | Final free m2 | Driven m |
|---|---|---|---|---|
| 163003 | 70.9 s | 111.3 s | 62.9 | 11.57 |
| 164048 | 120.2 s | 166.1 s | 83.7 | 18.69 |
| 165055 | 33.8 s | 147.7 s | 29.5 | 18.19 |
| 164553 / 164745 / 164921 | 12.4 / 18.6 / 27.7 s | 57.3 / 68.0 / 73.5 s | 23.2 / 44.8 / 41.7 | 1.99 / 3.15 / 2.07 |

In 165055 the robot drove about 18 m but mapped free area stopped growing at 34 s of 148 s. Driving is not the same as
exploring.

Owner's complaint, verdict: "return-to-start dominates" is only partly true. Return phase is 0-42 s. What dominates is
early ending from blockage (3 of 6 runs) and the "none reachable" rule (1 of 6). Time budget is the main reason in 2 of 6.

### Q2. Movement vs standing

Seconds per locomotion state (sum of row time deltas; `trajectory.csv`). "Stationary" = odometry moved < 0.05 m over the
next 5 s. "In-place rotation" = rows where wheel odometry moved < 0.03 m but turned > 0.1 rad in 1 s.

| Run | WALK | TURN | IDLE | AVOID | RECOVER_TURN | Run s | Stationary s (%) | Total rotation (odom rad) | In-place s / rad | Longest stall s |
|---|---|---|---|---|---|---|---|---|---|---|
| 144914 | 63.2 | 38.2 | 61.4 | 0.8 | 0 | 169.0 | 50.1 (30 %) | 37.6 | 29.8 / 22.5 | n/a |
| 145448 | 40.8 | 2.8 | 41.3 | 0 | 0.8 | 90.8 | 37.3 (41 %) | 4.4 | 2.8 / 1.4 | n/a |
| 160340 | 62.8 | 16.2 | 0 | 67.3 | 28.6 | 180.0 | 94.7 (53 %) | 13.4 | 10.2 / 6.6 | 99.0 |
| 163003 | 80.5 | 22.0 | 0 | 1.7 | 1.9 | 111.3 | 6.2 (6 %) | 23.5 | 16.2 / 9.7 | 12.0 |
| 164048 | 125.3 | 30.0 | 0 | 4.7 | 0.9 | 166.1 | 4.4 (3 %) | 29.0 | 21.0 / 12.2 | 9.7 |
| 165055 | 121.9 | 19.8 | 0 | 1.0 | 0 | 147.7 | 1.2 (1 %) | 19.7 | 13.0 / 9.5 | 9.3 |
| 164553 | 21.7 | 17.5 | 12.8 | 0.3 | 0 | 57.3 | 29.6 (52 %) | 17.3 | 22.9 / 12.1 | 46.2 |
| 164745 | 20.6 | 4.9 | 35.4 | 2.0 | 0 | 68.0 | 32.7 (48 %) | 8.9 | 9.9 / 6.6 | 38.8 |
| 164921 | 13.4 | 5.9 | 45.2 | 3.0 | 0.9 | 73.5 | 43.1 (59 %) | 15.3 | 19.0 / 11.8 | 22.0 |

(CALIBRATE 4.5-5 s in every run is left out.) Open-place runs stand still only 1-6 % of the time. Wall-start runs stand still
48-59 %, mostly **IDLE** (no waypoints), not rotating.

Findings on "keeps rotating in a single place until time is over":
- In none of the 6b7cab1 runs did the robot rotate in place until the end. Standing there is IDLE.
- The state column is misleading: during a recovery spin the label stays IDLE/WALK, because `ros2_main.py:566-567` calls
  `turn_in_place` directly and skips `locomotion.step`. (164745 bin 40-50 s: label IDLE, yaw change 3.0 rad.)
- Recovery spin (commanded 0.7 rad/s x 9 s = 6.3 rad) delivered, by wheel odometry net yaw change in the 9 s window:
  164553 5.72 rad; 164745 0.76 rad; 164921 1.88 rad; 160340 **0.00 rad** (3 spins). So the spin often does not turn.
  `turns_edged_clear` (turn replaced by edging) = 1688 in 160340, 120 in 164745, 74 in 164553, 35 in 164921, 0 in 165055.
  Turn-on-spot is vetoed by `turn_clear` in `core/limo.py:176-190` (suspected cause of the weak spins).
- 160340: from ~83 s to 180 s odometry path is 0.00 m and yaw change 0.0 rad, while the state was AVOID / RECOVER_TURN and
  889 safety stops were counted. Both the walk and the turn commands had no effect for ~97 s. Cause not proven
  (robot blocked at a wall, or commands vetoed). Commit 05d359b claims a fix; not verified on a robot.
- 144914 (older code): IDLE 61 s and 22.5 rad of in-place rotation; closest to the owner's description of turning on the
  spot. The "turned on the spot for 80 s" story of run 170020 is only in the results doc (camera floor fit 0.288 m / +9.4 deg).

### Q3. "unreachable" events

Parsed `agent_log.txt`. "GeoDist infm" = the target the frontier agent printed has no walking route in its own field.

| Run | PLANNER unreachable | Frontier targets with GeoDist infm | Unreachable right after an infm target | Unreachable after a FINITE GeoDist | Unreachable on return/retrace target (no GeoDist line) | Median gap s |
|---|---|---|---|---|---|---|
| 143246 / 143528 / 144616 | 0 / 1 / 0 | 0 | 0 | 0 | 0 / 1 / 0 | - |
| 144914 | 139 | 25 | 25 | 0 | 114 | 0.58 |
| 145448 | 37 | 0 | 0 | 0 | 37 | 1.18 |
| 160340 | 3 | 0 | 0 | 1 | 2 | - |
| 163003 | 1 | 0 | 0 | 0 | 1 | - |
| 164048 / 165055 | 0 / 0 | 0 | 0 | 0 | 0 | - |
| 164553 | 27 | 27 | 27 | 0 | 0 | 0.61 |
| 164745 | 60 | 56 | 55 | **4** | 1 | 0.64 |
| 164921 | 62 | 61 | 61 | **1** | 0 | 0.61 |

Open-place runs have almost no "unreachable". Wall-start runs have 27-62 at about one per 0.6 s, i.e. every frontier step.
First events are at t = 0.3 s in 164553 and 164921 (target (0.78,-0.22), GeoDist infm).

Finite-then-unreachable cases: 164745 t=37.84, 38.49, 39.79, 40.42 target (-0.27,-0.47) GeoDist 0.48 m; 164921 t=61.49
target (1.08,-0.02) GeoDist 0.65 m; 160340 t=100.5 target (0.47,-0.22) GeoDist 0.77 m.

**Why the two can disagree** (code):
1. **Targets unreachable by construction.** When no reachable observable frontier exists but the robot has under
   400 viewpoint cells (< 1 m2), `frontier_agent.py:622` is false, so `:630-636` ("Fallback if robot is temporarily boxed
   in") takes the closest *raw* frontier by straight-line distance. Its GeoDist prints as infm (`:702`, `:783`). A* then
   fails. 55 of 56 infm targets in 164745 and 61 of 61 in 164921 ended this way. Each failure is only struck twice per place
   (`:155-165`, `on_mission_event :285-305`), so the loop runs until every frontier place is retired (~50 s).
2. **Diagonal corner cutting.** The frontier field (`_wavefront_kernel` `frontier_agent.py:22-41`, Python twin
   `:255-266`) lets a move go diagonally between two blocked cells. A* forbids it (`core/planner.py:134-137`, "Prevent
   diagonal corner clipping"). In a one-cell diagonal gap the field is finite and A* fails.
   **Proof on the final maps** (not the live map at 37 s): I rebuilt the field and ran the planner's own routine
   (`find_nearest_free` + `a_star_search` at 6 then 5 cells, as in `planning_agent.py:95-111`) for 150 random cells with a
   finite field. 164745: 2 of 150 fail; 164921: 6 of 144 fail; the 6 other maps: 0 fail. For all 8 failing cells the field
   route needs a diagonal corner cut (forbidden version of the field cannot reach them). The 4 cases at (-0.27,-0.47) are of
   this kind (0.5-0.6 m from the robot in a 0.6 m2 pocket); at t=37 s the live map was different, so this is
   strongly suggested, not directly shown.
3. **Same clearance, different order.** Field uses 0.25 m only (`frontier_agent.py:211`, profile `narrow_clearance_m`
   0.25 with `narrow_gaps` true). A* tries 0.30 m first, then 0.25 m (`planning_agent.py:107-113`). Pass two equals the field,
   so this alone does not explain a failure. `PASSABLE` and `clear_margin_near` are shared (`planner.py:74-75`,
   `frontier_agent.py:213-215`), so those are not the difference.
4. **Goal and start snapping** differ: A* first moves start/goal with `find_nearest_free` (BFS, through unknown cells)
   then to the nearest non-inflated free cell (`planner.py:83-118`); the field does not move the goal. Possible cause, not
   shown in these data (in the 8 failing cells the snapped goal equals the target).
5. **Return and retrace targets.** `_finish` (`frontier_agent.py:336-401`) never blacklists the home or breadcrumb
   target and never changes it after PATH_UNREACHABLE (which only strikes frontiers). 145448: (0,0) refused 37 times;
   144914: breadcrumb (1.47,0.38) refused 114 times, robot idle. On the final maps the same query succeeds in A*
   (checked for 145448 and 144914), so the live cause is **not reproduced**: map at that time was different.

### Q4. Start beside a wall (164553, 164745, 164921)

Method: final `occupancy_log_odds.npy` (321x321, 0.05 m, origin -8,-8; occupied > 1.0, free <= -0.5), dilate occupied with an
ellipse of the margin, open a 0.40 m circle at the start like `clear_margin_near`, connected component of the start
(snapped like the planner), area in m2 and frontier cells within 0.3 m of the component. Also "driven floor open"
(estimated path, 0.10 m disc) and "lidar-only" (camera-layer cells removed). **Caveat:** this is the map at the end of
the run, not at the time of failure. 163003, which did drive 11.6 m, also shows a closed start in its final map
(0.6 m2 at 0.30 m). So the final map alone cannot prove the live closure; the log (infm from t=0.3 s in 164553, 164921;
from t=28 s in 164745) shows it was closed live too.

| Run | Wall (owner) | Reach m2 at 0.30 / 0.25 / 0.20 / 0.15 m (full map) | Same with driven floor open at 0.30 / 0.20 | Lidar-only map at 0.30 / 0.25 / 0.20 m | Frontier cells within reach at 0.30 |
|---|---|---|---|---|---|
| 164553 | 0.41 m right | 0.2 / 0.3 / 0.4 / 0.5 | 0.4 / 0.5 | 0.4 / 0.4 / 0.6 | 20 |
| 164745 | 0.39 m left | 0.3 / 0.3 / 0.4 / 0.5 | 0.5 / 0.6 | 0.5 / **6.7** / **43.8** | 16 |
| 164921 | 0.41 m left | 0.3 / 0.3 / 0.3 / 0.3 | 0.4 / 0.4 | 0.4 / 0.4 / 0.4 | 14 |
| 164048 (open, comparison) | - | 28.9 / 33.5 / 53.2 / 61.0 | 36.0 / 54.2 | 29.6 / 34.2 / 54.0 | 541 |

Same map: total frontier cells 2342 / 3941 / 3993 (164553 / 164745 / 164921), i.e. a lot of floor is visible but not reachable.
`map.png` of 164553 and 164921 shows a large free floor 1 m away, and the robot sitting in a pocket ringed by red (lidar)
and orange (depth camera) marks. Cells occupied within 0.25 m of the start: 50 of 121 (164553), 30 (164745), 40 (164921);
in 164553 the start cell itself has log-odds +2.0 (occupied).

Conclusion: **the clearance margin is not what closes the passage in 164553 and 164921**: the pocket stays 0.3-0.6 m2 even
at 0.15 m, with the driven floor open, and with camera cells removed (obstacle marks from the lidar itself ring the start).
In 164745 the camera layer plus a margin >= 0.25 m closes it: lidar-only at 0.20 m opens 43.8 m2. The 0.39-0.41 m wall
distance by itself is above the 0.30 m margin (proven by arithmetic only; the closing marks are not wall points at 0.4 m).
Why the marks sit so close to the start is not found (suspected: depth-camera false obstacles near a wall, lidar self hits
or a heading error during the recovery spin, see Q5/P6).

### Q5. Drift: SLAM estimate vs wheel odometry

Odometry put in the start frame with the first row. No ground truth; "end distance from start" for odometry is dead reckoning
and drifts too.

| Run | Driven m (odom) | Est vs odom end diff m (max) | Yaw diff at end deg | End dist from start: est / odom m | Loop closures | Remark |
|---|---|---|---|---|---|---|
| 163003 | 11.58 | 2.08 (2.08) | 30 | **0.45 / 2.16** | 3 | owner eyeball: ~1 m from start mark |
| 164048 | 18.70 | 0.33 (0.42) | 9 | 0.47 / 0.78 | 1 | |
| 165055 | 18.19 | 0.77 (0.86) | 43 | 0.41 / 1.00 | 3 | |
| 160340 | 9.13 | 1.12 (1.19) | 29 | 0.75 / 1.36 | 1 | frozen from 83 s |
| 144914 | 9.61 | 0.58 (0.83) | 11 | 1.56 / 2.14 | 0 | |
| 145448 | 5.75 | 1.14 (1.14) | 16 | 5.17 / 5.14 | 9 | |
| 164553 / 164745 / 164921 | 1.99 / 3.15 / 2.07 | 0.14 / 0.22 / 0.10 (0.22 / 0.23 / 0.40) | -1 / 2 / **-106** | 0.47 / 0.27 / 0.33 vs 0.61 / 0.25 / 0.29 | 0 | |
| 143246 / 143528 / 144616 (no-drive) | 0 / 0.04 / 0 | est path 1.46 / 3.31 / 3.99 m while the robot stood | - | est 0.05 / 0.31 / **0.50** vs odom 0.00 / 0.03 / 0.00 | 0 | |

What this shows:
- All three open-place runs end "home" with the estimate at 0.41-0.47 m, just inside the 0.50 m stop radius. By odometry they
  are 0.78-2.16 m from the start. Owner measured ~1 m in 163003. So the true home error is about 0.5-1 m (estimate);
  the stop radius (0.50 m) is smaller than the localisation error.
- A standing robot makes the estimate wander: 144616 (odom path 0.00 m) shows the estimate 0.50 m from start, 143528 0.31 m.
  That is as large as the return radius; "returned_to_start: true" in 144616 is at 0.499 m. Cause suspected (scan matching
  in a feature-poor or changing scene; not tested).
- Est and odom agree during normal walking (diff 0.1-0.4 m) and separate over turns (163003: 0.71 m at 50 s, 1.42 m at 92 s).
  Drift per metre is not constant: 0.18 m/m (163003), 0.04 (165055), 0.02 (164048).
- **During recovery spins the SLAM heading separates from odometry.** 164553 t=32-38 s: odom yaw turns -68 -> +158 deg while
  est yaw stays at -101.1 deg for 6 s, then jumps to -134.8 at 40 s (diff back to -2 deg). 164921 t=60-64 s: diff grows 29 ->
  76 -> **-106 deg and stays -107 deg to the end**; one estimate step jumps 0.29 m at 55.3 s while odometry moves 0.03 m.
  Code: the SLAM motion prior comes only from `control/actuation` messages made by `LocomotionAgent.step`
  (`slam_agent.py:34,48-78`, `locomotion_agent.py:156,180,202`), and `ros2_main.py:566-567` skips that step during a spin, so
  SLAM gets no gyro prior for the whole spin (proven in code; that it causes the frozen estimate is suspected). A wrong
  heading puts new walls in the wrong place, which could explain marks ringing the start (not proven).
- "Assumes the current point is the start": two different things happen. (1) Boxed-in runs (164745, 164921): the robot truly is
  within 0.25-0.33 m of the start (est and odom agree), so `Back at the return point` fires at once; this is not drift.
  (2) Open runs: the estimate says home 0.5-1 m too early, or too soon in the sense of the owner's 1 m.

### Q6. Loop timing

Step budget 0.05 s (20 Hz). Average step = run length / steps.

| Run | Code | Record | Steps | Avg step ms | p50 ms | p95 ms | Overruns | Overrun % |
|---|---|---|---|---|---|---|---|---|
| 143246 | 5aabae7 | no | 751 | 53.1 | 19.3 | 29.6 | 30 | 4.0 |
| 143528 | 2bbaad3 | no | 1891 | 51.6 | 21.0 | 35.6 | 120 | 6.3 |
| 144616 | 68be711 | no | 1901 | 51.1 | 14.3 | 31.6 | 59 | 3.1 |
| 144914 | 68be711 | no | 3029 | 55.8 | 26.4 | 64.2 | 969 | 32.0 |
| 145448 | 68be711 | no | 1270 | 71.7 | 21.8 | 51.4 | 189 | 14.9 |
| 160340 | d52fddc | yes | 2700 | 66.7 | 31.9 | 106.9 | 1337 | 49.5 |
| 163003 | 6b7cab1+ | yes | 1271 | 87.6 | **56.3** | **153.0** | 997 | 78.4 |
| 164048 | 6b7cab1+ | yes | 1971 | 84.3 | **51.6** | **206.1** | 1480 | 75.1 |
| 165055 | 6b7cab1+ | yes | 1951 | 75.7 | **52.6** | 113.8 | 1463 | 75.0 |
| 164553 | 6b7cab1+ | yes | 971 | 59.0 | 27.9 | 90.1 | 315 | 32.4 |
| 164745 | 6b7cab1+ | yes | 1091 | 62.3 | 28.2 | 125.6 | 441 | 40.4 |
| 164921 | 6b7cab1+ | yes | 1241 | 59.2 | 27.1 | 100.6 | 401 | 32.3 |

In the three open-place runs the median step already exceeds 50 ms (about 11-13 Hz real loop, 75-78 % overruns); in
wall-start runs (little map, robot mostly standing) it is 27-28 ms. Recording is not the only cause: 144914 (no record) had
p95 64 ms and 32 % overruns when driving. Cost seems to rise with driving and a bigger map/path (suspected: SLAM keyframes,
mapping, A* re-plans about every 0.3-0.5 s as in the 160340 log, depth-camera layer, `ros2 bag` on the same CPU); not
measured per agent. `stale_sensor_steps` = 0 and `agent_errors` empty in all runs. /scan arrives at 10.0 Hz (164745 bag: 672
messages in 67.1 s), /odom 50 Hz.

### Q7. Other abnormal items
- 143246 and 143528 used a wrong camera floor fit (0.07 m, -5.8 deg; mount is 0.186 m). 144616 onward 0.19 m.
- `final_odometry` in `summary.json` is raw odometry, not in the start frame (e.g. 164553: -1.114, 3.258); do not read it as distance.
- Recovery "return" prints "Exploration time used up (time kept back for the way home)" (`frontier_agent.py` message, set by
  `ros2_main.py:561`), which is wrong in 164553 and 164921 (130 s and 107 s were left).
- `force_return` is never reset (`frontier_agent.py:110,453`; `ros2_main.py:548,561`). After a recovery "return" the mission can
  never explore again.
- Room logic: 164745 "Room 1 100% EXPLORED" at 7.2 s, Room 2 at 14.6 s, Room 3 at 19.4 s. A room is marked explored when no
  reachable candidate remains in it (`frontier_agent.py:706-710`), so a closed pocket looks like "explored".
- Two wasted first targets at t=0.2 s with GeoDist infm (164553, 164921), before the robot has moved.
- 144914 / 145448 returned a 5 m-far robot into an unreachable target with no change of plan for 40 s (older code).

## (c) PROBLEM LIST

**P1. Exploration ends early when the robot is boxed in near the start.**
Symptom: 164553, 164745, 164921 end at 57.3 / 68.0 / 73.5 s of 180 (59-68 % unused), 2-3 m driven. Evidence: Q1 table,
IDLE 13-45 s, 27-62 unreachable events, reachable floor 0.3-0.6 m2 at every margin. Likely cause (proven for the loop
mechanism, suspected for why the pocket closes): fallback picks raw unreachable frontiers (`frontier_agent.py:622-636`);
blacklist runs out; "No candidate left" (`:787`) or the recovery "return" rung sends the robot home; it is already within
0.50 m (`:349-351`), so it finishes. Nothing tries other places or moves out of the pocket.

**P2. Map around the start is closed by obstacle marks even at 0.15 m margin.**
Symptom: pocket 0.3-0.6 m2 beside a large free floor. Evidence: Q4 (50 of 121 cells occupied within 0.25 m of start in
164553, start cell itself occupied; lidar-only map still closed in 164553, 164921). Cause: suspected (depth-camera false
obstacles near a wall, lidar self-hits or marks written with a wrong heading). Margin is the cause only in 164745 (lidar-only
0.20 m opens 43.8 m2). Code: `core/depth.py` (camera layer `apply`, forces l_max), `ros2_main.py:528-536` (footprint clearing 0.12 m
only at the current pose), `ros2_main.py:249-266` (recovery "clear" forgets only lidar marks in front, keeps camera layer).

**P3. Frontier agent and planner disagree about reachability.**
Symptom: finite GeoDist, planner "unreachable" 5 times (164745, 164921, 160340); return/retrace target refused 37 and 114 times.
Evidence: Q3, 8 of 8 failing cells on final maps are diagonal corner cuts. Cause: proven for (a) fallback targets are
unreachable by construction (`frontier_agent.py:630-636`) and (b) wavefront allows diagonal corner cutting but A* does not
(`frontier_agent.py:22-41, 255-266` vs `planner.py:134-137`); suspected for the live return-target failures. Also the
return target is never blacklisted or changed (`frontier_agent.py:336-401`).

**P4. A recovery "return" rung ends exploration for good, with a wrong message.**
Symptom: 164553 and 164921 finish at 57 / 73 s after clear -> spin -> return. Evidence: summary `recoveries`,
`agent_log` "Exploration time used up" with 130 s and 107 s left. Cause: proven. `force_return` is set once and never cleared
(`ros2_main.py:561`; `frontier_agent.py:453`); ladder was designed to keep the robot moving, not to end the mission.

**P5. Recovery spin often does not turn, and in 160340 nothing moved for ~97 s.**
Symptom: spin turns 0.00 / 0.76 / 1.88 / 5.72 rad of 6.3 rad asked (160340 / 164745 / 164921 / 164553); 160340 odometry
path 0.00 m from 83 s, 889 safety stops, `turns_edged_clear` 1688. Cause: suspected. Turn-on-spot is vetoed by `turn_clear`
and replaced by "edge clear" (`core/limo.py:176-190`) when map/camera marks are near the body, i.e. the same false marks as P2.
Why the base did not move at all in 160340 is not diagnosed. `05d359b` claims a fix; not verified.

**P6. SLAM heading loses the turn during a recovery spin.**
Symptom: est yaw frozen 6 s (164553) or off by 107 deg until the end (164921) while wheel yaw turned. Cause: spin bypasses
`locomotion.step` (`ros2_main.py:566-567`), so no `control/actuation` message and no gyro prior reaches SLAM
(`slam_agent.py:34,48-78`): proven in code; effect on est suspected. Which yaw is right is unknown (no ground truth).

**P7. Home is declared 0.5-1 m from the true start.**
Symptom: 163003 est 0.45 m, owner ~1 m, odometry 2.16 m; 164048 / 165055 est 0.47 / 0.41 m vs odom 0.78 / 1.00 m. Static
robot: est wanders 0.31-0.50 m (143528, 144616). Cause: the stop radius 0.50 m is smaller than the localisation error (proven
by the numbers); scan-matching wander on a standing robot and drift over turns are suspected causes. Code: `frontier_agent.py:349`
(only the own estimate is used), `ros2_main.py:135`, `slam_agent.py` (no re-check against the start scan).

**P8. Time reserve costs exploration time.**
Symptom: 14-32 s unused in time-budget runs, plus the return time itself (42.5 s and 21.8 s). A fixed 20 s reserve costs
34 % of a 60 s run. Cause: proven (`ros2_main.py:545`); the 0.6 x cap speed is safe in one run (used 42 of 56 s) and very
safe in the other (22 of 54 s). Minor compared with P1.

**P9. Driving without exploring; rooms closed too soon.**
Symptom: 165055 mapped area reached 99 % at 33.8 s of 147.7 s (18 m driven); 164745 "Room N 100% EXPLORED" at 7-19 s.
Cause: suspected. "Explored" means "no reachable candidate" (`frontier_agent.py:706-710`), so closed pockets count as
explored; small places also saturate. Not tested whether 165055's place was simply small.

**P10. Control loop too slow in open places.**
Symptom: median step 51.6-56.3 ms, p95 114-206 ms, 75-78 % of steps over budget in 163003, 164048, 165055; 27-28 ms when standing.
Cause: suspected (cost grows with driving and map size; recording and A* re-plans may add). Not proven; not measured per
agent. Slower loop lowers control and SLAM update rate (10 Hz scans already).

**P11. Logging that hides the truth.**
State column shows IDLE during recovery spin; `summary.final_odometry` is raw odometry, not in the start frame; message
"Exploration time used up" for recovery return; the `[RETURN]` and `[RECOVERY]` lines are only on the terminal, not in
`agent_log.txt`. Cause: proven (`ros2_main.py:566-567, 545-565`).

Not covered: ground truth for any run except the owner's one estimate; the live map at the moment of failure (only final
maps were available; the bags were not replayed); runs 170020 and the mock runs.
