# LIMO Pro: exploration rebuilt after the freeze of 21 Dec 2026

Real robot data: run folders named below. Simulation: `evaluation/limo_sim.py` runs the real `ros2_main.py` against a
simulated robot (virtual time). **Simulation results are not robot results.** Sections 1-4 describe commit `8c1c19d`;
its robot runs and the corrections made after them are in sections 5-7.

## 1. What the raw recording of `limo_20261221_111233` showed (300 s, stood still 233.8 s)

| Finding | Evidence | Fix |
|---|---|---|
| Turn direction swapped every 0.45 s beside free floor | `/cmd_vel` 65-95 s and 255-300 s: about 99 steps left, 98 right per 10 s; lidar free all round, so only camera marks blocked it | One safety check that only allows or refuses, one manoeuvre planner that keeps to its plan (`core/local_motion.py`) |
| 130 s of zero commands, chair leg close ahead (first given as 4 cm from the bumper; with the measured lidar position it was 16 cm) | `/cmd_vel` 105-235 s; `/scan`: point at (0.20, 0.01) m | The planner searches forward, reverse and turning moves with the exact body shape |
| Wrong camera floor plane used (0.246 m, +4.7 deg) | 10 clean fits in 23 runs: 0.176-0.183 m, -1.4..-2.1 deg; the floor edge is at the same image row in the photos of 17, 18 and 21 Dec, so the camera never moved | Mounting 0.179 m / -1.8 deg, only clean fits accepted (rms <= 5 mm), camera used up to 1.1 m |
| SLAM mostly dead reckoning | the ICP accepted 12-48 % of the moving scans (table 2) | Scan-to-map matching (`core/scan_map.py`) |
| People stayed in the map | a lidar ray stopped at an occupied cell and never cleared it | Lidar update in `core/grid.py` (hits win, passing rays clear) |
| Hall counted as explored from its doorway | 12 m lidar range; frontier exploration ends at what has been seen | Coverage exploration (`agents/coverage_agent.py`) |

## 2. SLAM on real recordings (`python -m evaluation.limo_results --slam`)

Map blur = effective number of 5 cm cells holding the lidar hits; same scans, lower = sharper.

| Run | Scans used, ICP | Scans used, scan map | Map blur ICP | Map blur scan map | Ratio |
|---|---|---|---|---|---|
| limo_20261217_142717 | 24 % | 100 % | 1467 | 486 | 3.0 |
| limo_20261217_152808 | 46 % | 100 % | 2546 | 730 | 3.5 |
| limo_20261218_153006 | 38 % | 100 % | 3149 | 1126 | 2.8 |
| limo_20261218_162335 | 33 % | 100 % | 1698 | 436 | 3.9 |
| limo_20261218_163527 | 48 % | 100 % | 4031 | 1334 | 3.0 |
| limo_20261221_111233 | 12 % | 100 % | 2250 | 768 | 2.9 |

Maps side by side: `limo_slam_old_vs_new_2026-12-21.png`.

## 3. Simulation: commit 1e58a0c against this version (300 s, 0.15 m/s, 5 seeds)

Scenarios: `lab` = the real lab from the recording of `limo_20261218_163527`; `labchairs` = with rows of chairs; `doors` =
three rooms, 0.75 and 0.65 m doors; `halfdoor` = 0.60 m openings beside an open leaf; `side_doors` = corridor with
0.75 / 0.65 / 0.95 m side doors; `legs` = start between chair legs as in run 111233; `trap` = start in a pocket too narrow
to turn in; `people` = two people walking to and fro without giving way, one through a doorway.
"Covered" = reachable floor within 0.75 m of the true path. A touch is counted when the moving robot meets something.

**Before (1e58a0c)**

| Scenario | Runs | Runs with a touch | Touches | Every room entered | Covered floor % (mean) | Within 0.3 m of start | Longest stall s (worst) | Turn changes/min | SLAM error at end m (worst) |
|---|---|---|---|---|---|---|---|---|---|
| doors | 5 | 2 | 18 | 5/5 | 61 | 1/5 | 132 | 15.8 | 0.27 |
| halfdoor | 5 | 0 | 0 | 5/5 | 60 | 0/5 | 42 | 17.0 | 0.38 |
| lab | 5 | 0 | 0 | 3/5 | 26 | 1/5 | 34 | 11.2 | 0.29 |
| labchairs | 5 | 1 | 4 | 1/5 | 24 | 0/5 | 239 | 14.7 | 0.37 |
| legs | 5 | 0 | 0 | 5/5 | 43 | 1/5 | 279 | 89.3 | 0.46 |
| people | 5 | 4 | 12 | 0/5 | 31 | 0/5 | 285 | 7.4 | 0.47 |
| side_doors | 5 | 0 | 0 | 2/5 | 49 | 1/5 | 68 | 11.8 | 0.30 |
| trap | 5 | 0 | 0 | 5/5 | 9 | 5/5 | 280 | 2.8 | 0.09 |

**This version**

| Scenario | Runs | Runs with a touch | Touches | Every room entered | Covered floor % (mean) | Within 0.3 m of start | Longest stall s (worst) | Turn changes/min | SLAM error at end m (worst) |
|---|---|---|---|---|---|---|---|---|---|
| doors | 5 | 0 | 0 | 5/5 | 61 | 5/5 | 18 | 4.8 | 0.02 |
| halfdoor | 5 | 0 | 0 | 5/5 | 62 | 5/5 | 15 | 4.6 | 0.02 |
| lab | 5 | 0 | 0 | 5/5 | 42 | 5/5 | 11 | 1.9 | 0.02 |
| labchairs | 5 | 0 | 0 | 4/5 | 41 | 5/5 | 11 | 2.4 | 0.01 |
| legs | 5 | 0 | 0 | 5/5 | 94 | 5/5 | 12 | 1.8 | 0.01 |
| people | 5 | 4 | 7 | 5/5 | 57 | 4/5 | 41 | 5.9 | 0.02 |
| side_doors | 5 | 0 | 0 | 5/5 | 53 | 5/5 | 15 | 3.5 | 0.01 |
| trap | 5 | 0 | 0 | 5/5 | 96 | 4/5 | 19 | 4.4 | 0.04 |

**This version, hard mode** (lidar noise 18 mm, 8 % lost beams, 15 % wheel slip in turns, camera 1.2 deg / 1 cm off, the
glossy-floor depth error of 18-21 Dec, slower motors)

| Scenario | Runs | Runs with a touch | Touches | Every room entered | Covered floor % (mean) | Within 0.3 m of start | Longest stall s (worst) | Turn changes/min | SLAM error at end m (worst) |
|---|---|---|---|---|---|---|---|---|---|
| doors | 5 | 0 | 0 | 5/5 | 65 | 5/5 | 13 | 5.8 | 0.02 |
| halfdoor | 5 | 0 | 0 | 5/5 | 60 | 5/5 | 12 | 5.3 | 0.02 |
| lab | 5 | 0 | 0 | 5/5 | 40 | 5/5 | 10 | 2.4 | 0.00 |
| labchairs | 5 | 0 | 0 | 4/5 | 41 | 5/5 | 12 | 3.5 | 0.01 |
| legs | 5 | 0 | 0 | 5/5 | 94 | 5/5 | 21 | 4.2 | 0.01 |
| people | 5 | 4 | 8 | 5/5 | 55 | 5/5 | 24 | 6.7 | 0.02 |
| side_doors | 5 | 0 | 0 | 2/5 | 52 | 5/5 | 17 | 3.6 | 0.02 |
| trap | 5 | 0 | 0 | 5/5 | 90 | 5/5 | 20 | 7.3 | 0.04 |

The "before" runs used the simulator as it was before one change to it (a robot rubbing along a corner now slides off).
A separate series of 40 runs (`doors`, `halfdoor`, 20 seeds each) had one run with a touch: the side of a 9 cm high box.

## 4. Known limits

- People who walk into the robot or cross a doorway while it is in it are still touched (0-5 times per simulated run).
- Obstacles lower than about 5 cm (chair runners, cables) are seen by neither sensor; `BumpSensor` notices the contact.
- Glass, table tops at body height and black shiny legs are not in the simulator.
- At 0.15 m/s about 40 m can be driven in 300 s: a floor like the lab's (about 99 m2) cannot be covered completely.

## 5. Robot runs of commit 8c1c19d (21 Dec 2026, lab, 0.15 m/s, 300 s)

| Run | Driven m | Free floor on map m2 | Driven-over floor m2 | Covered m2 | Longest stall s | Bumps noticed | Own distance to start m | Measured by the owner |
|---|---|---|---|---|---|---|---|---|
| limo_20261221_143620 | 28.96 | 92.2 | 19.5 | 26.4 | 9.8 | 0 | 0.13 | no collision |
| limo_20261221_144912 | 29.39 | 89.4 | 18.8 | 26.3 | 10.7 | 0 | 0.14 | 13 cm (tape) |
| limo_20261221_150122 | 31.66 | 99.4 | 15.2 | 20.4 | 12.3 | 0 | 0.12 | stepped in front of it several times |

The scan matcher used 100 % of the scans. The freeze of run 111233 did not come back. **No room was entered**, and the
robot drove brake - turn - drive (7-8.4 forward starts per minute).

## 6. Why the rooms were not entered, and the corrections

| Cause | Evidence | Correction |
|---|---|---|
| Lidar and camera were taken as sitting at the centre, looking straight ahead | `evaluation/limo_mount.py` on 6 recordings: lidar +0.12 m ahead, -10.3 to -10.6 deg; camera +0.14 m, +3.0 deg. Camera walls lay 16 cm from the lidar walls, 2.4 cm with the measured mounting | `LIDAR_MOUNT` in `core/limo.py`, `camera_*` in `config/scenes/limo.json` |
| The rule "floor hidden behind a low obstacle is unknown" was applied to door posts | Run 150122: 15.4 of 104.3 m2 reachable, 82.9 m2 without the rule | Only for things the lidar does not see and at least 3 cells big |
| Floor counted as covered when seen from the door | Covered floor ends at all three doors (`limo_test3_map_2026-12-21.png`) | Rooms first: each is entered to its middle (`CoverageAgent._next_room`) |
| Map window ended at 8 m, the hall is longer | Floor up to -9.5 to -10.8 m in the recordings | `map_half_m` 15 |
| Stray depth pixels at door posts | Simulated copy of the lab: room A missed in 7 of 10 runs | Flying pixels dropped, 3 points per cell needed, doors looked at once more before giving up |
| Stop - turn - drive | Motors answer in 0.08-0.09 s, so no delay in the commands | Curves up to 57 deg heading error and curved manoeuvres |
| Accepted 0.15 m as "back at the start" | 13 cm by tape | 0.05 m |
| Long trips for small patches | "0.3 m2 of new floor on a 7.5 m way" in the rehearsal | At least 0.2 m2 per metre driven |

Map of run 150122, replayed with the corrected mounting: `limo_test3_map_2026-12-21.png`.

## 7. Simulation of the corrected version (hard mode, 300 s). **Not robot results; robot runs pending**

`lab` is now rebuilt from run 150122 with the measured mounting; its rooms are the three real ones. The hard mode adds
1 cm / 1 deg mounting error. Not comparable row by row with section 3, which had the sensors at the centre.

**0.25 m/s**

| Scenario | Runs | Runs with a touch | Every room entered | Covered floor % (mean) | Within 0.10 m of start | Longest stall s (worst) | Forward starts/min | SLAM error at end m (worst) | End s (mean) |
|---|---|---|---|---|---|---|---|---|---|
| doors | 5 | 0 | 5/5 | 88 | 5/5 | 18 | 3.6 | 0.05 | 253 |
| halfdoor | 5 | 0 | 5/5 | 91 | 5/5 | 17 | 3.9 | 0.05 | 261 |
| lab | 5 | 0 | 5/5 | 55 | 5/5 | 8 | 2.0 | 0.03 | 283 |
| labchairs | 5 | 0 | 5/5 | 56 | 5/5 | 8 | 1.8 | 0.04 | 286 |
| legs | 5 | 0 | 5/5 | 92 | 5/5 | 16 | 4.4 | 0.03 | 164 |
| people | 10 | 2 | 10/10 | 83 | 10/10 | 17 | 8.0 | 0.05 | 278 |
| side_doors | 5 | 0 | 5/5 | 82 | 5/5 | 9 | 2.6 | 0.05 | 283 |
| trap | 5 | 0 | 5/5 | 93 | 4/5 | 15 | 5.2 | 0.06 | 128 |

**0.15 m/s**

| Scenario | Runs | Runs with a touch | Every room entered | Covered floor % (mean) | Within 0.10 m of start | Longest stall s (worst) | Forward starts/min | SLAM error at end m (worst) | End s (mean) |
|---|---|---|---|---|---|---|---|---|---|
| doors | 5 | 0 | 5/5 | 71 | 5/5 | 9 | 2.5 | 0.04 | 279 |
| halfdoor | 5 | 0 | 5/5 | 76 | 5/5 | 10 | 2.5 | 0.05 | 281 |
| lab | 5 | 0 | 5/5 | 30 | 5/5 | 9 | 1.3 | 0.02 | 279 |
| labchairs | 5 | 0 | 5/5 | 30 | 5/5 | 9 | 1.2 | 0.03 | 280 |
| legs | 5 | 0 | 5/5 | 89 | 5/5 | 10 | 3.0 | 0.02 | 205 |
| people | 10 | 2 | 10/10 | 65 | 10/10 | 17 | 7.1 | 0.05 | 286 |
| side_doors | 5 | 0 | 5/5 | 67 | 5/5 | 9 | 1.8 | 0.03 | 282 |
| trap | 5 | 0 | 5/5 | 91 | 2/5 | 15 | 4.6 | 0.05 | 181 |

The two people never give way. Besides the touches in the table (robot drives into a person) they walked into the robot
11-21 times per run. A simulator fault was corrected for these runs: wheels stood still while a person gave way,
which had looked like a position error of 0.35 m.

ROS 2 Foxy / Python 3.8 rehearsal (`scripts/limo_mock_par.sh 300`, one run each): open, doors, trapin 0 collisions, back at
the start after 191, 270 and 194 s; clutter 9 contacts, all on the line of the walking person, who is modelled there as a
moving wall (2 contacts in the run before it, with almost the same code); back at the start. No agent errors, loop p95
36-42 ms with four programs on one PC.

## 8. Robot runs of commit 676b07b (22 Dec 2026, lab, 300 s)

| Run | Speed cap | Driven m | Rooms entered | Longest stall s | End, own estimate | Owner's observation |
|---|---|---|---|---|---|---|
| limo_20261222_110958 | 0.15 m/s | 33.65 | 2 of 3 (third given up: way blocked) | 9.3 | back at the start, 0.04 m, at 277 s | clean; went into the rooms but came straight out |
| limo_20261222_112426 | 0.25 m/s | 50.66 | 3 of 3 | 10.8 | 0.06 m from the start when the 300 s ran out | pushed a parked rover; turned to and fro near chairs |

What the recordings show:

| Observation | Evidence | Correction (22 Dec) |
|---|---|---|
| Parked rover pushed | Bag of run 112426, 58.4-60.6 s: lidar saw a small thing 7-9 cm from the front-right corner while the robot curved right towards it; then it turned on the spot at 0.5-0.6 rad/s for 0.8 commanded (pushing). The rover is black: the depth camera saw only its upper part (snapshot 0007, 0.83 m); its wheels stick out lower down. The safety margin was 3 cm (1.2 cm when turning on the spot) | Small separate things (cluster under 25 cm, not within 8 cm of a wall, not at the edge of the field of view) are kept 5 cm further away (`core/limo.py` `OBJ_EXTRA`), in the planner one grid cell more. Replayed scans of 58.4-59.9 s: the curve is slowed, then refused, and the turn on the spot is refused |
| Rooms entered and left at once | Run 110958: "room entered" and the next target in the same second | Room by room: a room is explored with the close pass until 85 % of its floor is covered, or its time is used (its size: 10 s + 0.75 s x m2 / speed, at most a fair part of the time left) |
| To and fro near chairs | Run 112426, 239-249 s: three manoeuvres within 1 m; the planned way led through a gap the safety check refused | Third manoeuvre in one place within 40 s: the target is given up at once |
| Robot "slow" | Run 112426: 66 s of 300 in manoeuvres at 0.12 m/s and 26 s turning on the spot; loop p95 39 ms, standing still waiting for a decision about 5 s | Fewer manoeuvres (planner and safety check agree; give up after three); room split cached 2 s |
| Typing over ssh slow | Robot processor 78 % idle during the run (load 1.46); ping from the PC 9-256 ms, mean 68 ms (20 pings) | Wi-Fi, not the robot program |

Found in simulation on the way: the scan matcher used its own 10 m window around the start; the robot lost its position
9.5 m from the start (six rooms, 600 s: 1.3 m off). It now uses the map window (`map_half_m`, 15 m). The lab hall
reaches 9.5-10.8 m from the start.

## 9. Simulation of the 22 Dec version (hard mode). **Not robot results**

300 s, 0.25 m/s (runs of 22 Dec only). `labrover` = the lab with the parked rover of run 112426 and a second one (black
wheels that no sensor sees, low body, small sensor head). `rooms6` = corridor with six 4 x 3 m rooms, doors 0.70-0.90 m.

| Scenario | Runs | Runs with a touch | Every room entered | Covered floor % (mean) | Within 0.10 m of start | Longest stall s (worst) | End s (mean) |
|---|---|---|---|---|---|---|---|
| doors | 4 | 1 | 4/4 | 90 | 4/4 | 16 | 212 |
| halfdoor | 4 | 0 | 4/4 | 90 | 4/4 | 16 | 214 |
| lab | 4 | 0 | 4/4 | 54 | 4/4 | 8 | 286 |
| labchairs | 4 | 0 | 4/4 | 56 | 4/4 | 8 | 288 |
| labrover | 4 | 0 | 4/4 | 54 | 4/4 | 8 | 289 |
| legs | 4 | 0 | 4/4 | 93 | 4/4 | 20 | 175 |
| people | 4 | 0 | 4/4 | 91 | 4/4 | 20 | 266 |
| rooms6 | 4 | 0 | 0/4 (4 of 6 rooms) | 54 | 4/4 | 8 | 287 |
| side_doors | 8 | 0 | 8/8 | 88 | 8/8 | 18 | 252 |
| trap | 8 | 0 | 8/8 | 93 | 6/8 | 15 | 134 |

"Every room entered" counts the three real rooms for `lab*`. The touch in `doors` is the 9 cm box seen from one side
only (its far corner, which the camera never saw). Each room entered was covered 79-98 % (lab rooms, 0.25 m/s).

600 s (`--max-time 600`), 3 runs each, version before the last change (camera-only things +5 cm):

| Scenario | Speed | Touches | Rooms | Covered % per room | Back within 0.10 m | End s |
|---|---|---|---|---|---|---|
| lab | 0.25 m/s | 0 | all 3 rooms and the hall, 3/3 | rooms 79-97, hall 89-100 | 3/3 | 507-590 |
| rooms6 | 0.25 m/s | 0 | all 6 rooms, 3/3 | 82-89 | 3/3 | 459-497 |
| lab | 0.15 m/s | 0 | all 3 rooms, 3/3 | rooms 79-93, hall 58-78 | 3/3 | 572-585 |
| rooms6 | 0.15 m/s | 0 | 6 rooms in 2/3, 5 in 1/3 | 82-87, last ones 1-73 | 3/3 | 571-574 |

ROS 2 Foxy / Python 3.8 rehearsal of the final code: open, doors 0 collisions, back at the start; clutter 2 contacts on
the walking person's line; trapin 0 collisions, back at the start in 2 of 3 runs (once out of time while turning beside a
wall).

## 10. Robot runs of commit e2a5d01 (22 Dec 2026, lab, 0.25 m/s)

| Run | Time limit | End | Driven m | Rooms entered | Scan points within 3 cm of the body | Turns held (bag) | Longest stall s |
|---|---|---|---|---|---|---|---|
| limo_20261222_134742 | 600 s | back at the start at 575 s, 0.01 m (own estimate) | 73.3 | 4 (one counted as hall) | 37 scans, two moments (92 s, 250 s) | 15 | 46.8 |
| limo_20261222_135921 | 300 s | back at the start at 290 s, 0.05 m (own estimate) | 51.0 | 2 (one counted as hall); third given up | 0 (nearest 0.10 m) | 0 | 13.2 |

Owner's observations: run 1 touched chair legs in two rooms; in one room it went to and fro between two chairs with
space to pass; run 2 covered the second room only partly and skipped the third. The robot screen showed only the map.

What the recordings show:

| Observation | Evidence | Correction |
|---|---|---|
| Chair legs touched | Run 1: 15 curves of at least 1.5 s in which the wheels and the gyro turned less than 30 % of the command (88-91 s: -57 deg commanded, +1 deg turned). Snapshots 0016, 0021, 0036, 0059: black five-star bases of office chairs and stools next to the robot; their arms are below the lidar and give the depth camera few points. After the command stopped, the held turn was released (-19 deg and +63 deg with no command) | `BumpSensor` also stops a curve that does not turn for 1 s: the corner is kept as an obstacle and the robot backs away. Replayed on the bags: 16 stops in run 1 at the held curves (the first at 89.7 s, 1.2 s after that curve began), 0 in runs 110958, 112426, 135921; on 21 older runs 6 stops, at least 2 of them at real contacts |
| To and fro between chairs | Run 1, 391-523 s at (4.1, 5.2): 14 times "three manoeuvres here: another target", each new target 0.5 m from the last, 14 m away, all leaving the room the same way. Scan clearance 0.25-0.36 m; depth snapshots rebuilt into the camera map put chair arms 0-0.09 m from the body. Safety check replayed with and without the 5 cm of 22 Dec: same result | Twice given up in one place within 60 s: back off along the way it came for up to 20 s, then explore again; a given-up target blocks 1.5 m around it (was 0.5 m) |
| Third room skipped (run 2) | 217-226 s: room at (1.1, 2.4), 2.6 m away, given up after manoeuvres; the next target was 15.6 m away with about 40 s left before the way home | Targets and rooms further than the time left allows (at the speed used) are not chosen |
| Only the map on the robot screen | Likely (not checked on the robot): a page left open from before the update keeps its old layout (camera below the map, out of view) | The page reloads itself when a new run starts. Press F5 once on the robot screen |
| Room 2 partly covered (run 2) | 25 s share at 192 s of a 300 s run (time left shared with two more rooms) | None: a time limit. 600 s covers the rooms |

Simulation, hard mode, 0.25 m/s, 300 s, 4 runs each, same simulator file for both versions. `laboffice` = the lab with
six five-star office chairs (centre post seen by the lidar, low arms by the camera only, wheels by neither):

| World | e2a5d01 touches (runs) | this version touches (runs) | Rooms entered, e2a5d01 | Rooms entered, this version | Longest stall s, e2a5d01 / this |
|---|---|---|---|---|---|
| lab | 0 (0) | 0 (0) | 01111 10111 10111 10111 | 01111 11111 10111 11111 | 8 / 11 |
| labchairs | 0 (0) | 0 (0) | 11111 10111 11111 10111 | 01111 10111 11111 11111 | 8 / 16 |
| laboffice | 34 (2) | 34 (2) | 01111 11111 00001 11111 | 01111 10111 00001 10111 | 255 / 255 |
| rooms6 | 0 (0) | 0 (0) | 1111100 (all 4) | 1111100 (all 4) | 8 / 9 |

The office-chair touches are the same in both versions: the first comes at 42-44 s, curving past a chair whose wheel no
sensor sees, before anything changed here acts. **Not solved.** In the simulator a body that overlaps an obstacle can
never move again (the 255 s); the robot can back out. The held-curve stop shortens the push on the robot (replay above).

**Chair arms erased from the camera map (found after the table above).** In the simulated chair world the camera map
showed most arm cells as free floor: a 3 cm arm gives one or two depth points in its 5 cm cell, under the 3 points a
cell needs (`min_points`, 21 Dec, against stray edge pixels), while the floor beside it in the same cell cleared it. Rule:
floor points no longer clear a cell that has an obstacle point in the same frame (`core/depth.py` `CameraLayer.update`).
The simulator now also gives no depth on black wheels (as the robot's camera on the rover of run 112426), instead of
showing the floor through them.

Real depth snapshots rebuilt into the camera map, without / with the rule: camera cells 596 / 625 (run 134742), 274 / 278
(135921), 411 / 430 (112426); floor reachable from the start unchanged (92.8 / 92.7, 89.7 / 89.7, 92.5 / 92.5 m2): no
doorway closed.

Simulation with the rule (black wheels give no depth), hard mode, 0.25 m/s, 300 s, 4 runs each:

| World | Touches (runs) | Rooms entered | Back within 0.10 m | Longest stall s |
|---|---|---|---|---|
| laboffice | 2 (1) (before the rule: 51 (3), one stall of 255 s) | 01111 11111 11011 10111 | 4/4 | 18 |
| labrover | 0 | 01111 11111 11111 11111 | 4/4 | 17 |
| lab | 0 | 01111 10111 10111 10111 | 4/4 | 19 |
| labchairs | 0 | 01111 10111 10111 10111 | 4/4 | 16 |
| rooms6 | 0 | 1111100 (all 4) | 4/4 | 11 |
| doors | 10 (1): the 9 cm box of section 9, same run | 111 (all 4) | 4/4 | 19 |
| halfdoor, side_doors, legs | 0 | all | 12/12 | 20 |
| people | 0 | 111 (all 4) | 3/4 | 20 |
| trap | 0 | 1 (all 4) | 3/4 | 15 |

## 11. Robot run of commit 460a112 (22 Dec 2026, lab, 0.25 m/s, 600 s): limo_20261222_151556

Held-curve stop and stuck-twice back-off, without the thin-arm camera rule. Compared with run 134742 (e2a5d01, 600 s):

| | 134742 (e2a5d01) | 151556 (460a112) |
|---|---|---|
| End | back at the start at 575 s, 0.01 m (own estimate) | back at the start at 593 s, 0.05 m (own estimate) |
| Driven m | 73.3 | 100.9 |
| Floor covered m2 (of mapped free) | 47.3 (of 129.8) | 71.3 (of 137.0) |
| Rooms entered (incl. counted as hall) | 4 | 5 (the far room at (-0.8, -7.3), given up in all earlier runs, and a new room at (-4.4, 5.8)) |
| Safety stops | 1151 | 263 |
| Manoeuvres | 55 | 22 |
| "three manoeuvres here" give-ups | 22 | 0 |
| Held curves (bag, 1.5 s, under 30 %) | 15 | 5 |
| Bumps stopped by the program | 0 | 5 |
| Moments with a scan point at the body outline | 2 | 2 (142-144 s, 241-243 s) |
| Longest stall s | 46.8 | 19.1 |

Owner's observations: touched chair legs and turned back; went into a room not explored before; went into a narrow gap
between a chair leg and a table leg, turned round and came out; explored one of four narrow aisles (another looked
blocked). The program aborted at exit after saving ("terminate called without an active exception").

From the recording: both touches came 1-3 s after a held curve was stopped, because the next manoeuvre drove on forward
(141.4 s: drive +0.20 m; 238.5 s: drive +0.10 m). Corrected in 5903915: after a bump the robot first backs 10 cm straight.
The aisles are the white (seen, not driven) area of `map.png`; at 458-493 s the robot tried their entrance near
(-5.0, 0.3) with manoeuvres and turned away. The exit abort is corrected in 389e907 (live page server stopped first).

## 12. Robot run of commit 2dd2e9a (22 Dec 2026, lab, 0.25 m/s, 600 s): limo_20261222_154200

Thin-arm camera rule; without the back-out after a bump (5903915) and the clean exit (389e907).

| | 134742 (e2a5d01) | 151556 (460a112) | 154200 (2dd2e9a) |
|---|---|---|---|
| End (own estimate) | start, 0.01 m, 575 s | start, 0.05 m, 593 s | start, 0.04 m, 568 s |
| Driven m | 73.3 | 100.9 | 85.5 |
| Covered m2 (of mapped free) | 47.3 (129.8) | 71.3 (137.0) | 64.5 (134.2) |
| Rooms entered (counted as hall) | 4 (1) | 5 (2) | 4 (2) |
| Scans with a point within 3 cm of the body | 37 | 41 | **0** (nearest 0.031 m) |
| Held curves (bag) / bumps stopped | 15 / 0 | 5 / 5 | 5 / 2 |
| Manoeuvres / failed | 55 / ? | 22 / 2 | 21 / 10 |
| Longest stall s | 46.8 | 19.1 | 55.1 |

The stall: bump at 129.8 s among stool bases (snapshot 0023), then the manoeuvre drove 0.35 m + 0.15 m forward,
deeper among the legs; from 133 s to 171 s at (5.82, -3.65), every turn refused and "no way" every 2 s; the recovery
cleared 181 marks at 161 s and turned once round at 171 s, then it drove on. 5903915 (back 10 cm first after a bump)
removes the forward step; not yet on the robot. The far room at (-1.1, -6.4) was given up at 56 s (no progress); run
151556 reached it. One run each: these differences are single samples.

## 13. Robot run of commit d7549c0 (22 Dec 2026, lab, 0.25 m/s, 600 s): limo_20261222_161134

Back-out after a bump (5903915), clean exit (389e907), current target kept while the time left shrinks (d7549c0).
Without the longer-way-round rule for rooms (836ea99). The robot's other uncommitted changes were old run files only.

| | 151556 (460a112) | 154200 (2dd2e9a) | 161134 (d7549c0) |
|---|---|---|---|
| End (own estimate) | start, 0.05 m, 593 s | start, 0.04 m, 568 s | start, 0.03 m, 582 s |
| Driven m | 100.9 | 85.5 | 83.4 |
| Covered m2 (of mapped free) | 71.3 (137.0) | 64.5 (134.2) | 44.1 (127.8) |
| Rooms entered (counted as hall) | 5 (2) | 4 (2) | 5 (2; one a 1.6 m2 corner, one "no longer a room" after 1 s) |
| Scans with a point within 3 cm of the body | 41 | 0 | 65, all at 268-275 s (door edge) |
| Held turns (bag) / bumps stopped | 5 / 5 | 5 / 2 | 13 / 8 |
| Longest stall s | 19.1 | 55.1 | 95.7 |
| Exit | aborted | not checked | clean (no abort in the terminal output) |

Where the time went (log and trajectory; the operator moved the robot by hand once during 64-170 s, time not logged):

| Time s | What | Evidence |
|---|---|---|
| 64-170 | Boxed in at (3.9-4.4, -6.6 to -6.75), the south-east corner of room 1 | Came in heading south at x = 3.9 for leftover patches of 1-1.7 m2; 7 new targets in 9 s (64-73 s), turned east, deeper into the corner. Snapshots 0011-0016: low wooden box at the wall, black metal rack, two office-chair star bases and a black table base. 7 of the 8 bumps and 8 of the 13 held turns here, lidar clearance 0.14-0.43 m (the touched parts are below the lidar). Four "given up twice here" recoveries |
| 134, 312-359 | Sent back to the same corner as a "room" at (3.7, -7.2), 1.6-1.7 m2 of floor | 0.75 m from where it was boxed in. Only the failed targets were marked bad, not where the robot was stuck, and those marks last 60 s |
| 262-310 | Doorway of the two rooms in the top middle at (1.4, 2.3) | Snapshot 0038: open wooden door, door stop, occupied office chairs. Lidar saw the door edge 0-1.6 cm from the front-right corner while driving at 0.12 m/s (273.5-274.3 s): 5 mm outside the straight path, so allowed. A left turn then pressed the side the lidar cannot see into it (bump 274.3 s, 3 held turns) |
| 455-548 | The two top-middle rooms "unreachable", then "no progress" | The doorway closed on the map (door, door stop, chairs) |
| whole run | The hall in the lower left with the aisles never entered | Map: about half of the mapped floor "seen, not explored"; room-first order and the time lost above |

Depth snapshots: the nearest depth in each is 0.47 m (0011, 0014, 0038: 0.465-0.471 m), so the camera sees nothing
closer than about 0.47 m; the black star-base arm right in front in 0014 has no clear shape in its depth image.
Going back to look at what was hit therefore needs about 0.4 m of reversing, and black chair bases may still not show.

Changes after this run (simulation, 8 worlds x 4 runs, 0.25 m/s, not robot results):

- Where targets are given up twice (the "backing off" recovery) is remembered for the whole run; no room or target
  is chosen within 1.0 m of it (`STUCK_R`). Test `test_no_room_or_target_where_it_was_boxed_in`. Batch SB: identical to
  RG line for line; no simulated run reaches that recovery, so only the test and the next robot run show its effect.
- Keeping the target inside a room (batch SK) was tried and reverted: `laboffice` touches 2 in 1 run -> 29 in 3 runs.

## 14. Simulation world `pocket` (29 Dec 2026). **Not robot results**

Modelled on robot run 161134, not a copy of its map (the run's map shows the corner as almost all free floor: the
lidar saw only a few small spots there, so the places of the chair arms and wheels are not known). Room 1 (7 x 4 m) has
a corner with three office chairs and a low box along the wall; five office chairs in all. Room 2 is behind a 0.80 m
doorway with a door leaf of 0.75 m and a door stop no sensor sees. `python -m evaluation.limo_sim pocket --seeds 4
--hard --speed 0.25 --max-time 300`, commit 32e6dc7 + this world:

| Door open | Runs | Touches (runs) | Room 2 entered | Back home | Notes |
|---|---|---|---|---|---|
| 70 deg (0.54 m left between leaf and frame) | 4 | 0 (0) | 1 of 4 | 4 of 4, at 153-202 s | the doorway is closed on the planner's map; "no uncovered floor left" |
| 80 deg (0.67 m) | 4 | 57 (1) | 0 of 4 | 3 of 4, at 154-170 s | run 0: turning on the spot at (5.31, -0.67) into a chair wheel no sensor sees, 131.5 s |

- Room 2 behind a half-open door was not entered in 7 of 8 runs, as the two top-middle rooms of run 161134.
- Run 0 (80 deg): coverage had ended at 130 s and the robot was on its way home when it touched. On the way home the
  "given up twice here" back-off is switched off (`ros2_main.py`: `not force_return`), so four "no way" give-ups at the
  same place (145.7-197.3 s) started no back-off. (Corrected 29 Dec: an earlier version said the simulated body cannot
  move after a touch. The trajectory shows it backs off 2-4 cm each time; it stays because its own marks surround it.)
- No run reached the "given up twice" back-off, so `2658ea9` is still exercised only by its unit test.

## 15. Kept bump marks (`f322a91`) and a rejected retrace escape (29 Dec 2026). **Not robot results**

`--hard --speed 0.25`, 4 seeds per world. Sources: `runs/sim/BM.txt`, `BM_pocket.txt`, `RT_pocket.txt`; baselines
`SB.txt`, `PK_new.txt` (git-ignored).

8 worlds: every row of `BM.txt` (with `f322a91`) is identical to `SB.txt` (without).

| world | touches | runs with touches | home | mean stall s | max stall s | rooms entered |
|---|---|---|---|---|---|---|
| doors | 10 | 1 | 4/4 | 16.8 | 19.0 | 12/12 |
| lab | 0 | 0 | 4/4 | 9.6 | 18.8 | 16/20 |
| labchairs | 0 | 0 | 4/4 | 9.8 | 16.5 | 16/20 |
| laboffice | 2 | 1 | 4/4 | 9.5 | 13.6 | 17/20 |
| labrover | 0 | 0 | 4/4 | 8.0 | 8.6 | 19/20 |
| legs | 0 | 0 | 4/4 | 15.1 | 19.9 | 4/4 |
| people | 0 | 0 | 4/4 | 15.7 | 17.8 | 12/12 |
| trap | 0 | 0 | 4/4 | 13.0 | 14.6 | 4/4 |

World `pocket` (seeds 1-3: 0 touches and home in all three columns):

| `pocket` | before (`PK_new`) | `f322a91` (`BM_pocket`) | `f322a91` + retrace (`RT_pocket`) |
|---|---|---|---|
| seed 0 touches | 57 | 29 | 27 |
| seed 0 walked_into | 0 | 4 | 2 |
| seed 0 stall s | 181.5 | 181.5 | 181.5 |
| seed 0 home | no | no | no |

**Retrace escape, rejected and reverted.** After two give-ups in one place (also on the way home) the robot drove the
last 0.6 m of its own path backwards. Seed 0 did not improve. A trace of the first retrace showed camera marks behind,
map marks beside and bump marks ahead within a few cm of the body, so the safety check refused its first turn. The
stall starts at the contacts of 131.5 s; after them the body moves only 2-4 cm at a time, boxed in by its own marks
(correction of section 14, 29 Dec). What would help there is not touching the unseen wheel.

## 16. Correction: `pocket` world was cut off by the simulator grid (30 Dec 2026). **Not robot results**

The simulator grid is +-8 m; `pocket` has walls to x = 10 m. `World.box` cut them off without a word, so room 2 had no
east wall and its side walls stopped at 8 m. Lidar rays into room 2 returned nothing, its floor stayed unknown and the
robot could not plan into it. Sections 14 and 15 ("room 2 not entered in 7 of 8 runs", seed 0 stall 181.5 s) measured
this bug, not the robot. Fix: `World.box` now refuses boxes outside the grid (test
`test_every_simulated_world_lies_inside_its_grid`; every other world fits, so their results are unchanged) and
`pocket` uses a +-10.5 m grid. Same command as section 14 (door 80 deg), robot code unchanged (`79526cf`):

| seed | touches | walked_into | driven m | visited % | rooms (room1, corner, room2) | home | end s | max stall s |
|---|---|---|---|---|---|---|---|---|
| 0 | 9 | 0 | 47.5 | 86 | 1 0 1 | yes | 252 | 17.3 |
| 1 | 0 | 0 | 47.2 | 84 | 1 0 1 | yes | 261 | 16.3 |
| 2 | 18 | 1 | 39.8 | 86 | 1 0 1 | yes | 221 | 11.7 |
| 3 | 0 | 0 | 54.1 | 88 | 1 0 1 | yes | 282 | 13.0 |

Room 2 is entered and the robot is home in 4 of 4. Touches: unseen office-chair wheels at (5.71, 0.28) and
(4.46, -0.49) (task L-S3). Source: `runs/sim/LS8_fix/` (git-ignored).

## 17. All 9 worlds after the grid fix, 600 s (30 Dec 2026). **Not robot results**

`python -m evaluation.limo_sim doors lab labchairs laboffice labrover legs people trap pocket --seeds 4 --hard --speed
0.25 --max-time 600`, robot code `79526cf` (unchanged since section 15). Source `runs/sim/FINAL_30dec.txt` (git-ignored).

| world | touches (runs) | every room entered | home | max stall s | floor visited % |
|---|---|---|---|---|---|
| doors | 10 (1) | 4/4 | 4/4 | 19.0 | 88-94 |
| lab | 0 (0) | 4/4 | 4/4 | 16.6 | 87-93 |
| labchairs | 0 (0) | 4/4 | 4/4 | 13.8 | 87-92 |
| laboffice | 18 (1) | 4/4 | 4/4 | 14.7 | 86-92 |
| labrover | 2 (1) | 4/4 | 4/4 | 29.1 | 88-93 |
| legs | 0 (0) | 4/4 | 4/4 | 19.9 | 90-97 |
| people | 0 (0) | 4/4 | 4/4 | 17.8 | 88-90 |
| pocket | 27 (2) | room 2 4/4; the chair corner 0/4 | 4/4 | 18.1 | 84-91 |
| trap | 0 (0) | 4/4 | 4/4 | 14.6 | 89-97 |

Touches are in 5 of 36 runs: the 9 cm box in `doors` (L-S2), office-chair wheels no sensor sees (`laboffice`,
`pocket`, L-S3), the rover in `labrover`. The `pocket` chair corner (three office chairs and a low box) is never
entered; its floor is visited from outside.

## 18. Robot run of commit 217a4f5 (30 Dec 2026, lab, 0.25 m/s, 600 s): limo_20261230_144914

`python3 ros2_main.py --max-speed 0.25 --max-time 600 --record`. Uncommitted changes on the robot: run files only.
Table from `python -m evaluation.limo_results`; near-body scans from the bag (points within 3 cm of the body box).

| | 161134 (d7549c0) | 144914 (217a4f5) |
|---|---|---|
| End (own estimate) | start, 0.03 m, 582 s | start, 0.04 m, 578 s, "exploration complete, back at the start point" |
| Driven m | 83.4 | 98.4 |
| Covered m2 (of mapped free) | 44.1 (127.8) | 72.4 (130.2) |
| Rooms entered | 5 | 4 (49, 174, 257, 310 s) and the hall aisles |
| Bumps | 8 | 2 (312 s, 333 s) |
| Longest stall s | 95.7 | 23.0 |
| Scans with a point within 3 cm of the body | 69 (least -0.3 cm) | 50, all at 384-390 s (least 1.5 cm) |
| Agent errors | 0 | 0 |

**Aisle, 301-386 s (about 75 s lost).** About (1.6, 4.3-5.3): wall on one side, office chairs and stools with black star
bases on the other (snapshots 0054-0057). The robot entered a 4.7 m2 dead end as a room (310 s), called it explored 1 s
later, and its next target was in the hall 15.9 m away, so it had to turn round. Bumps at 312 s (v +0.12, w +0.48) and
333 s (v +0.08, w +0.48), then manoeuvre / give-up cycles with 4-8 reversals per 5 s while moving 0.04-0.4 m per 5 s.
At 353.8 s, facing out of the aisle, the back-out manoeuvre (`drive -0.60 m ...`) took it 0.8 m back into the dead end.
The recorded lidar scans at 351.9 and 353.8 s alone show the way out free (a normal plan drives 0.9 m ahead), so marks
kept in memory held it shut; it left at 372-386 s. Which marks is not recorded: from this commit on, a failed plan logs
the points within 15 cm of the body by source (lidar, camera, map and bump marks).

Tried and reverted: back-out choosing only "room to turn" instead of a point 0.9 m behind. World `aisle_in` (drives
into the aisle, as here), 4 seeds, 300 s: seed 0 stall 44.8 -> 168.1 s and not home, seed 3 touches 34 -> 62 and stall
21.3 -> 165.3 s (it crept back 0.15 m at a time instead of backing out the way it came). The 9 older worlds were
identical but for `trap_1`. Sources `runs/sim/AISLE_in_base`, `AISLE_in_fix`, `FIX_30dec.txt` (git-ignored).

**Under the tables (owner's picture).** The lidar slice passes under the table tops and between the legs, so the floor
under the table blocks is mapped free. The camera marked the low table frames only along the aisles it drove (closer
than 1.1 m); the ends of the blocks were never marked. On the final map the planner's free floor joins the aisle to
(-5.47, -7.47) under the left block (81.8 m2 in one piece). The coverage agent counted that floor as 20-25 m2 of new
floor and chose targets there 5 times (184-524 s); a failed target is remembered 60 s. Joining straight runs of camera
marks across gaps under 0.55 m changed nothing on this map (the leak is at the block ends). Not fixed yet.

New simulator worlds `aisle` (starts in the dead end) and `aisle_in` (drives in from the hall). Baseline, 4 seeds:
`aisle` seed 1 wedged 221.7 s after turning in place into an unseen chair wheel (11 touches); `aisle_in` touches in 2 of
4 runs. Simulation, not robot results.

**Back out towards the last place with room to turn (30 Dec, after section 18).** The robot keeps the last pose where
nothing was within 0.25 m of its centre (it can turn in place there); backing out leads there instead of 0.9 m straight
back when that place is 0.4-3 m away. Test `test_backs_out_towards_the_last_place_with_room_to_turn`. Simulation, 4 seeds,
`--hard --speed 0.25` (sources `runs/sim/BO_*`, git-ignored; baselines `AISLE_base`, `AISLE_in_log`, `FINAL_30dec.txt`):

| | before | after |
|---|---|---|
| 9 older worlds, 600 s | `FINAL_30dec.txt` | identical, line for line |
| `aisle_in` seed 0 max stall s | 44.8 | 22.4 |
| `aisle_in` seed 2 max stall s | 20.1 | 18.1 |
| `aisle_in` seeds 1, 3 | | unchanged |
| `aisle` seed 2 touches (contact s) | 1 (0.0) | 8 (0.1), same chair arm at (-1.75, -0.1) on the way home, no back-out involved (the run takes another course from 6 s on) |
| `aisle` seeds 0, 1, 3 | | unchanged (seed 1 still wedged 221.7 s by the unseen chair wheel) |

The robot case (already facing the mouth) is not modelled by these worlds; the next robot run shows it.

**Floor under tables: world `tables` and a rejected rule (30 Dec).** World `tables`: two table blocks whose legs the
lidar sees and whose low frames (camera only) close them on every side. Baseline, 4 seeds, 600 s: 24 of 110 coverage
targets lie under the tables (12 / 1 / 5 / 6 per seed); touches 1 / 0 / 109 / 36 (along a block's frame). Tried: no
target on floor within 2 m of a long line of camera marks (>= 1 m) that the camera never saw as floor and the robot never
drove. No effect in `tables` (12 / 1 / 5 / 6), lab worlds changed by +-1-5 points either way. Cause: the camera, 0.18 m
high, sees over a low frame onto the floor behind it (40 % of the floor under a block in `tables`; up to 50 % around the
targets of robot run 144914), so "never seen by the camera" does not mark floor under a table. Reverted. Sources
`runs/sim/TB_base`, `TB_fix`, `TB_30dec.txt` (git-ignored). Open: L-S10.


## 19. Robot run of commit 303b09b (30 Dec 2026, lab, 0.25 m/s, 900 s cap): limo_20261230_164915

`python3 ros2_main.py --max-speed 0.25 --max-time 900 --record`. Uncommitted changes on the robot: run files only.
Table from `python -m evaluation.limo_results` and `summary.json`. The last three rows come from one scratch check (not
in the repo) run on all three bags the same way. Near-body means a lidar point within 3 cm of the body box (half
length 0.161 m, half width 0.110 m). Re-driven means driven length over 0.3 m cells first driven more than 30 s earlier,
counted up to the moment the robot turned home. Run 164915 had a 900 s cap and the others 600 s, so its driven
and covered numbers are not comparable one to one. The near-body counts differ a little from the ones in section 18 (69 and
50), because that section used a different clock alignment and point filter. The same method is used for all three runs here.

| | 161134 (d7549c0) | 144914 (217a4f5) | 164915 (303b09b) |
|---|---|---|---|
| End (own estimate) | start, 0.03 m, 582 s | start, 0.04 m, 578 s | start, 0.04 m, 792 s, "exploration complete, back at the start point" |
| Why it went home | time running out (559 s) | time running out (525 s) | "no uncovered floor left that can be reached (98 m2 covered)" at 725 s, 175 s before the cap |
| Driven m (odometry) | 83.4 | 98.4 | 136.4 |
| Covered m2 (of mapped free) | 44.1 (127.8) | 72.4 (130.2) | 98.2 (130.8) |
| Rooms entered | 5 | 4 | 4 (35, 121, 217, 513 s); the 5th candidate, the aisle dead end at (1.3, 5.6), was found unreachable at 393 s |
| Bumps | 8 | 2 | 0 |
| Recovery back-offs | 10 | 4 | 0 |
| Longest stall s | 95.7 | 23.0 | 18.3 |
| Stops for a moving person (`waits_for_people`) | | | 18 |
| Agent errors | 0 | 0 | 0 |
| Scans with a point within 3 cm of the body | 65, at 268-275 s (least 0.0 cm) | 44, at 375-382 s (least 1.5 cm) | 0 of 7936 |
| Re-driven before going home | 30.6 of 80.0 m (38 %) | 19.3 of 90.8 m (21 %) | 28.0 of 127.5 m (22 %) |

**Aisle (L-S9).** The robot drove into the aisle at about (1.6, 0.7-4.5) during 131-200 s: 9.0 m driven, four
manoeuvres, no bump, out again. It came back at 382-398 s (up to y = 3.68), found the target (1.32, 5.62) unreachable at
393 s and left. No back-out manoeuvre ran in this run. The new back-out direction was therefore not tested on the robot,
and "points within 15 cm" never logged (no manoeuvre failed). Whether the chairs stood as in run 144914 is not recorded.

**Under the tables (L-S10).** The path stays in the four aisles of the table hall (x about -5.2, -3.9, -2.0, -0.3;
`map.png`). Of the 45 distinct coverage targets, 22 were never approached within 0.6 m. None of those 22 lies in the
table hall (x < 0, y < -1). All of them are view points in the rooms, from which the camera sees the floor without the
robot going there. The targets near (-5, -7.5) were reached along the left aisle (684-714 s). One "three manoeuvres
here without getting through" at 645 s: the robot stayed within 0.3 m of (-3.88, -3.43) from 634 to 653 s.
The only other such wait of more than 12 s was 718-731 s, at the end of the left aisle, just before it went home. No code for L-S10 changed since run 144914,
so this run does not show it fixed. It only shows the lure did not cost time this time. Map snapshots: `maps/*.npz`,
14 files.

**Re-driving.** About a fifth of the exploring distance passes over floor driven earlier, the same share as run 144914.
Of the 28.0 m: 8.1 m in the
table hall (x < 0, y < -1), 7.0 m in the aisle at x 0.8-2.4 (two visits), 4.9 m within 2 m of the start (the hub between
the rooms), 7.9 m elsewhere.

**Remaining on the robot:** two more repeats of this code, a back-out case (L-S9 confirmation), and touch counts from the
video. The 900 s cap was enough: the run ended by itself at 792 s.


## 20. Robot runs of commit 303b09b, 31 Dec 2026 (lab, 0.25 m/s, 900 s cap): limo_20261231_142654, limo_20261231_144600

Both runs on `303b09b` (the recorded `uncommitted.diff` lists only old run folders deleted on the robot). 142654: same
start as 164915. 144600: start turned 180 deg and a chair put in front. Robot board: NVIDIA Orin Nano Developer Kit,
6 cores, 7.3 GiB memory (`cat /proc/device-tree/model; nproc; free -h`). Battery not recorded. The owner reports that
both runs ended at the start mark (no tape figure given).

| | 164915 (sec. 19) | 142654 | 144600 |
|---|---|---|---|
| End | exploration finished, 792 s | time limit, return at 846 s, 883 s | time limit, return at 839 s, 879 s |
| Driven m | 136.4 | 143.7 | 157.4 |
| Free floor / covered m2 (`limo_results`) | 130.8 / 98.2 | 134.7 / 92.1 | 131.0 / 107.8 |
| Rooms entered | 4 | 6 | 4 |
| Bumps felt | 0 | 3 (186.6, 730.3, 741.7 s) | 0 |
| Recoveries | 0 | 1 (768.6 s, clear) | 0 |
| Longest stall s | 18.3 | 27.9 | 17.9 |
| Safety stops / waits for people | | 622 / 13 | 402 / 5 |
| Scans with a point within 3 cm of the body | 0 of 7936 | 30 of 8850, 156-159 s (least 0.8 cm) | 16 of 8803, 343-345 s (least 1.7 cm) |
| Re-driven before going home | 28.0 of 127.5 m (22 %) | 35.0 of 141.8 m (25 %) | 36.5 of 154.0 m (24 %) |
| Loop p95 ms | 51.6 | 61.5 | 53.6 |

**Bumps of 142654, from the snapshots.** 186.6 s: in the passage near (1.4, 5.0) beside the stool room. 730.3 s: a
stool's five-arm base straight ahead (snapshots 0608-0609). 741.7 s: an office-chair base with castors (0611-0612). At
727.4 s, 3 s before the second bump, the doorway recheck (`forget_specks`) forgot 81 lone camera marks; map snapshots 720
and 780 s show lone camera marks about 0.28 m from a lidar post at about (0.85, 5.6) before and none after. The 0.8 cm
close call at 156-159 s is a wall (snapshot 0114). Owner's report: stool legs and a wall touched (video times not given).

**Stops in a free aisle (owner's report).** At 538-563 s in the aisle at x about -3.9 the lidar's nearest point was
0.3-0.6 m, the camera's 0.14-0.17 m at +-90 deg (from the robot centre; these are remembered camera marks). Map snapshot
600 s: a straight line of camera-only marks about 0.24 m from the path, with a few lidar cells (table legs) on it.
Snapshots 0443-0444: a black foot rail along the floor under the table, below the lidar. Real obstacle, not a phantom.

**144600.** 1.7 cm close call at 343-345 s: driving along a wall towards a door (snapshots 0284-0286; L-S5, 5 mm side
margin). 578-623 s: under a table among cantilever-chair runners (snapshots 0512-0518); "points within 15 cm: camera 21"
at 616 s. These are real runners: L-S10 (targets under tables) cost about 45 s here.

**Revisits (owner's report).** 142654 drove to the passage near (1.4, 5.0) at 146-221 s, 700-760 s and 775-860 s.
146-221 s: room (1.1, 4.4) entered at 148 s, then room (-0.5, 2.4) tried from there through the passage (stuck, bump at
186.6 s, back-off). 700-760 s: rooms not entered before, (-1.6, 5.7) (way closed on the map, given up at 733.6 s) and
(0.0, 5.7). Room (-0.5, 2.4) was entered at 811 s from the hub side, not through the passage. So the later visits went
to rooms not yet entered; the cost is the first attempt through the cluttered passage. One sample: no code change.

**Fix (after these runs, not yet on the robot).** `forget_specks` keeps lone camera marks within 0.35 m
(`STAR_BASE_M`) of a thin post the lidar sees (a lidar component shorter than 0.25 m). Marks in open floor and past
the end of a wall (a doorway) are still forgotten. Test `test_door_recheck_keeps_star_base_marks_around_a_thin_post`
(failed before the change); 158 tests pass. Simulator, 10 worlds x 4 seeds, hard, 600 s
(`runs/sim/STARBASE_31dec.txt`, git-ignored): touches per world identical to section 17 and to `tables` of section 18
(doors 10, laboffice 18, labrover 2, pocket 27, tables 1/0/109/36, others 0). The simulator has no doorway-recheck case
near a chair, so it shows no regression, not the fix. Status line: "backing off after being stuck" instead of
"returning to start" during the stuck back-off.


## 21. Robot run of commit 9ac6258 (star-base fix), 31 Dec 2026 (lab, 0.25 m/s, 900 s cap): limo_20261231_162245

Same start as 142654. Code `9ac6258` (contains `d75c4af`; `uncommitted.diff` lists only deleted run folders). Battery
11.4 V before, 11.1 V after (`/limo_status battery_voltage`). Owner: no touches on the video; ended at the start mark.
First copy was cut off by switching the robot off (snapshots incomplete); the bag was complete (189329 of 189329
messages, sqlite quick_check ok) and the snapshots were copied again (755 rows).

| | 142654 (303b09b) | 162245 (9ac6258) |
|---|---|---|
| End | time limit, 883 s | "no uncovered floor left that can be reached" at 792 s, home 828 s, 0.03 m (own estimate) |
| Driven m | 143.7 | 155.2 |
| Free floor / covered m2 | 134.7 / 92.1 | 133.3 / 108.1 |
| Rooms entered | 6 | 6 |
| Bumps felt / touches seen | 3 / stool legs and a wall | 1 (430.0 s) / 0 |
| Recoveries | 1 | 0 |
| Longest stall s | 27.9 | 13.8 |
| Safety stops / waits for people | 622 / 13 | 132 / 7 |
| Scans with a point within 3 cm of the body | 30 of 8850 | 0 of 8297 |
| Re-driven before going home | 35.0 of 141.8 m (25 %) | 27.2 of 152.4 m (18 %) |
| Loop p95 ms | 61.5 | 53.5 |

**Bump line at 430.0 s** (-3.09, -6.04), table hall, while turning at -0.77 rad/s: snapshots 0370-0372 show a table with a
low black foot beside the robot. No touch on the video, no lidar point within 3 cm. A wheel held by the foot or a slip
on the turn; not decided.

**Gaps (owner's tape).** A 50 cm gap between a wall/door and a chair base was passed on the second try (map: 0.46 m at
(1.33, 4.04), 280 s, snapshot 0227). A 43 cm gap between a stool leg and a wall was not taken: the planner keeps the
centre 0.15 m from walls and 0.20 m from small things, about 0.35-0.45 m with the 5 cm cells. Margins unchanged
(D39; this run had no touch). Hall aisles 100 cm (tape); on the map the floor under the tables is free, so aisle width
cannot be read from it. Doorway tape widths (65 / 75 / 85 / 100 cm open) are not yet paired with map gaps: no
map-accuracy figure is claimed.

One run of this code: one sample. Repeats pending.

Figure: `docs/results/limo_before_after_2026-12-31.png` (final maps and paths of 142654 and 162245, same start; bump lines circled).

**Simulator world `tables` is not a valid touch test (31 Dec).** In all 4 seeds the SLAM error at the end is 1.6-2.3 m
(0.06 m at most in the other 9 worlds; `runs/sim/STARBASE_31dec.txt`). Seed 1, clocks aligned by the speed profile:
during the start manoeuvre (5-18 s) wheel odometry moved 1.6 m and the estimate 0.02 m; from 19 s it follows, heading
error stays under 5 deg, and the 1.6-1.7 m offset stays for the whole run. At the start the lidar sees mainly the two
long side walls (open hall ahead, rear 140 deg blind, table frames invisible to it), so motion along them is not seen
by the scan matcher. Four wall pillars added to the world did not change it (1.66-1.91 m, `runs/sim/TB_feat.txt`;
reverted). So the `tables` touch counts come from a wrong map. L-S10 needs a world without this start, or the scan
matcher must fall back to odometry along an unobservable direction (a SLAM change: replay first; F55 degeneracy-aware
closures were rejected, this would be the front end). Not done.


## 22. Look before driving forward after a turn (31 Dec 2026, simulator only). **Not robot results**

**World `tables` repaired.** Start moved from (2.5, 0, pi) to the corner (4.3, -3.3, 135 deg): SLAM error 0.02-0.05 m
in 8 seeds (was 1.6-2.3 m). Baseline with the corner start (`runs/sim/TB_corner.txt`): touches in 7 of 8 seeds, 235
contact steps, 30 of 126 distinct coverage targets under the tables.

**Cause of the table touches.** 27 of 28 first contacts were in path following, right after a fast turn round a block
corner (seed 0: 0.4-0.7 rad/s at 81-85 s, contact at 85.4 s on the block's low frame bar). The camera skips frames while
turning faster than 0.35 rad/s and the lidar passes over the 9 cm bar; the map had no mark on that bar before the
contact. Robot run 162245's bump line at 430 s was also during a 0.77 rad/s turn beside a table foot (not proven to be
the same cause).

**Rule (`core/limo.py` LOOK_RAD).** Forward speed waits while the robot has turned more than 20 deg since the last camera
frame used (`ros2_main.py` `DepthInput.turned_since_frame`); turning and backing up go on; no image for 1 s switches it
off. Tests `test_no_forward_drive_where_the_camera_has_not_looked`, `test_camera_turn_since_its_last_frame` (written
first, failed first); 160 tests pass.

Simulator, hard mode, 0.25 m/s, 600 s: `tables` 8 seeds against `TB_corner`, the other 9 worlds 4 seeds against
`STARBASE_31dec` (git-ignored files `runs/sim/LOOK*_*.txt`):

| Version | Touch steps (all 44 runs) | Runs touched | Longest stall s | Floor visited mean % |
|---|---|---|---|---|
| Baseline | 292 | 12 | 29.1 | 90.7 |
| v1: all forward motion waits | 14 | 6 | 134.0 | 89.9 |
| v2: path following only | 134 | 7 | 23.2 | 89.9 |
| **v3 (kept): path following and straight manoeuvre drives** | **8** | **6** | **26.5** | **89.8** |

v1 held manoeuvre curves too and turned them into turns on the spot (stalls 134 s `pocket`, 65 s `people`). v2 left
touches in manoeuvre drives after a turn (`tables` 127 in 2 seeds). v3 per world: `tables` 235 -> 0, `doors` 10 -> 0,
`laboffice` 18 -> 1, `labrover` 2 -> 0, `pocket` 27 -> 3, `labchairs` 0 -> 2, `people` 0 -> 2; every-room counts as
baseline. Cost: about 1 point less floor visited and longer runs in some worlds (mean end `pocket` 261 -> 336 s,
`doors` 209 -> 244 s) from the pauses. Not yet run on the robot.

**L-S10 in the repaired `tables` world (v3, 8 seeds).** 30 of 132 distinct coverage targets lie under the tables (2-6 per
seed), but the robot's centre was under a table for 0 s in every seed: the closed low frames keep it out and those
targets are dropped as unreachable. The robot case (run 144600: under a table among chair runners, no closed frame)
is not in this world, so L-S10 needs the next robot runs' map snapshots, not more simulation.
