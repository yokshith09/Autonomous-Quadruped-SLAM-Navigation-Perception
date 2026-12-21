# LIMO Pro: exploration rebuilt after the freeze of 21 Dec 2026

Real robot data: run folders named below. Simulation: `evaluation/limo_sim.py` runs the real `ros2_main.py` against a
simulated robot (virtual time). **Simulation results are not robot results.** No robot run of this version exists yet.

## 1. What the raw recording of `limo_20261221_111233` showed (300 s, stood still 233.8 s)

| Finding | Evidence | Fix |
|---|---|---|
| Turn direction swapped every 0.45 s beside free floor | `/cmd_vel` 65-95 s and 255-300 s: about 99 steps left, 98 right per 10 s; lidar free all round, so only camera marks blocked it | One safety check that only allows or refuses, one manoeuvre planner that keeps to its plan (`core/local_motion.py`) |
| 130 s of zero commands, chair leg 4 cm from the bumper | `/cmd_vel` 105-235 s; `/scan`: point at (0.20, 0.01) m | The planner searches forward, reverse and turning moves with the exact body shape |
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
