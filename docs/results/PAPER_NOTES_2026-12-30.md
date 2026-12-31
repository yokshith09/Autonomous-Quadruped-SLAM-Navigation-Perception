# Paper notes: settings, sources and what must (and must not) be written (30 Dec 2026)

Collected for writing the paper. Every number points to its source; do not round or re-derive. If a number here and its
source disagree, the source wins. Robot results are added after each robot run (section 6).

## 1. What the system is (one paragraph for the paper)

Seven Python agents (Perception, SLAM, Mapping, Frontier, Planning, Locomotion, Supervisor) on a publish/subscribe bus,
one process, one thread, CPU only, no ROS in simulation. Simulation: a quadruped in CoppeliaSim with one depth camera,
gyro and leg odometry. Real robot: AgileX LIMO Pro (ROS 2 Foxy, Jetson Orin Nano) with a 220 deg lidar, Orbbec depth
camera, wheel odometry and IMU, same agent structure (`ros2_main.py`, branch `limo-ros2-robot`).

Write the rates that actually run: the loop steps every 0.05 s and calls agents by step count, so
Perception/SLAM/Mapping/Locomotion 20 Hz, Planning 4 Hz, Frontier and Supervisor 2 Hz. The declared 10/10/10/1/5/20/2 Hz
are not enforced (`KNOWN_ISSUES.md` K2). The quadruped has 6 joints (2 hips + 4 legs), not 12 (K4).

## 2. Simulation settings behind the final numbers

| Setting | Value | Source |
|---|---|---|
| Simulator | CoppeliaSim Edu 4.10, headless, ZMQ remote API | `README.md` 7 |
| Scene 1 / scene 2 | `robot_working.ttt` (office, 1800 s) / `SearchRescueScene (1).ttt` (rescue field, 2400 s) | runs below |
| Depth view | 90 deg (D36, D37); the scene's Kinect is 60 deg, kept as the labelled baseline | `DECISIONS.md` |
| Scene 2 route | none (D38); "pass through the building" dropped as a goal (D39) | `DECISIONS.md` |
| Scene 2 SLAM overrides | `manhattan_gain 0.0`, `icp_yaw_weight 0.0`, `submap_keyframes 16` | `config/scenes/searchrescuescene.json` |
| Code of the final runs | `3ee8edf`, no uncommitted changes (scene 1 sample A: `c0165cf`) | `FINAL_RESULTS_2026-12-30.md` |
| Code of the TUM rerun | `5376648` (includes F86) | `paper_comparisons_2026-12-30.md` |
| Ground truth | scoring only; integrity audit in every `REPORT.md` | `evaluation/audit.py` |

**Code version matters.** F86 (zero odometry gates scan matching, `0b9f16b`) came after the final runs. It changed the
seeded replays of 20261230_032428 from 17.23 / 25.01 / 23.75 / 17.75 cm to 20.97 / 21.46 / 13.81 / 22.21 cm, and the
scene 1 mean over 8 replays from 16.9 to 16.2 cm (within noise); 223030 and scene 2 012455 were unchanged or nearly so.
Name the code with every table, and do not mix 3ee8edf and 5376648 numbers in one table.

## 3. Metric definitions (D35) to print in the paper

- **ATE**: RMSE of the 2D position, no alignment, against the simulator's true pose (`trajectory.csv` est vs gt).
  The TUM table uses ATE after a rigid 2D alignment (as the published systems do, they use 3D SE(3)).
- **Walls seen (precision / recall / F1)**: map against the real scene, 10 cm tolerance, on wall cells the camera could
  see (truth cells seen by the true-pose reference map). F1 depends strongly on tolerance (scene 1: 63 / 79 / 89 % at
  5 / 10 / 15 cm); give the tolerance with the number. The true-pose reference itself reaches only 91.6 % (scene 1) /
  82.8 % (scene 2) recall, so ">95 % on every metric" is impossible by definition.
- **Floor mapped**: share of the floor the body can reach that the map marks free.
- **Contacts**: the contact check fixed on 30 Dec (earlier runs saw only the Kinect: "not valid").
- One live run is one sample. Seeded replays give a spread for SLAM, not for exploration.

## 4. Simulation results to use (all from `FINAL_RESULTS_2026-12-30.md`)

- Our system: section 1 (scene 1 samples A and B, scene 2).
- Ablation, one change at a time: section 2 (without scan matching 369.9 cm, without the Manhattan prior 177.7 cm).
- Other SLAM on the same recordings: section 3 (odometry, BreezySLAM, Cartographer). Must say: they run at default
  settings and are made for 360 deg lasers, not a 60-90 deg depth view.
- Exploration vs nearest-frontier (same code and view): section 4. Say that nearest-frontier's lower scene 2 ATE comes
  with a third of the path and 58 % of the floor, and that in scene 1 it stood still from about 600 s.
- November finals and run 34 (`best-sim-v3`, 11.7 cm) are older code and 60 deg: section 5, history only, label them.

## 5. Published comparisons (from `paper_comparisons_2026-12-30.md`)

| Comparison | Use in the paper |
|---|---|
| TUM RGB-D Pioneer vs RTAB-Map / OpenVSLAM / ORB-SLAM3 (MM, IROS 2021, Table IV checked) | **Main table**, with the caveats printed: ours 2D x-y vs their 3D SE(3); ours one deterministic replay vs their mean of 10 runs; ours also uses wheel odometry; settings named (scene 2 settings 23.0 cm, scene 1 settings 24.3 cm; wheel odometry alone 28.7 cm) |
| Ours vs odometry / BreezySLAM / Cartographer on our recordings | **Main table** (same data) |
| Ours vs nearest-frontier | **Main table** (same code, scene and view) |
| A1 quadruped SLAM (arXiv preprint), Explore-Bench (ICRA 2022), Holz | **Related work only** (other sensors, maps, path lengths) |
| Wall precision/recall/F1 at 10 cm | Our own metric; no published number to compare |

Still to check before submission: the TUM dataset citation (Sturm et al., IROS 2012).

## 6. LIMO Pro (real robot)

Settings of the comparable robot runs: lab, `python3 ros2_main.py --max-speed 0.25 --max-time 600 --record`,
`self_mask_m 0.04`, lidar yaw offset 0, camera `orbbec_camera dabai.launch.py enable_ir:=false`. Profile
`config/scenes/limo.json` on `limo-ros2-robot`: clearance 0.30 m, narrow clearance 0.15 m (used only when no route
exists at 0.30 m), `return_home` true, `submap_keyframes` 8, `manhattan_gain` 0.0, camera max range 1.1 m. Position is
held while wheel odometry reads zero (ZUPT, `ros2_main.py`).

Robot runs so far (`docs/results/limo_rebuild_2026-12-21.md` on `limo-ros2-robot`, sections 11-13, 18, 19):

| | 151556 (460a112) | 154200 (2dd2e9a) | 161134 (d7549c0) | 144914 (217a4f5) | 164915 (303b09b) |
|---|---|---|---|---|---|
| End (own estimate) | start, 0.05 m, 593 s | start, 0.04 m, 568 s | start, 0.03 m, 582 s | start, 0.04 m, 578 s | start, 0.04 m, 792 s (finished by itself at 725 s; 900 s cap) |
| Driven m | 100.9 | 85.5 | 83.4 | 98.4 | 136.4 |
| Covered m2 (of mapped free) | 71.3 (137.0) | 64.5 (134.2) | 44.1 (127.8) | 72.4 (130.2) | 98.2 (130.8) |
| Rooms entered (counted as hall) | 5 (2) | 4 (2) | 5 (2) | 4 | 4 |
| Bumps stopped | 5 | 2 | 8 | 2 | 0 |
| Longest stall s | 19.1 | 55.1 | 95.7 | 23.0 | 18.3 |
| Scans with lidar point within 3 cm of body | | | 65 | 44 | 0 of 7936 |

Fixes in run 144914 (217a4f5) since 161134: longer way round to a room for up to 120 s (`836ea99`); no room or target
within 1.0 m of where it was boxed in, for the whole run (`2658ea9`); bump marks kept where touched again (`f322a91`).

Simulator (`evaluation/limo_sim.py`, 9 worlds x 4 seeds, 0.25 m/s, 600 s): every room entered and home in all worlds
except the `pocket` chair corner (0/4); touches in 5 of 36 runs (section 17). **Simulator results, not robot results.**

Run 144914 lost about 75 s in an aisle dead end and chose targets under table blocks 5 times (the lidar sees
under the tables); `limo_rebuild_2026-12-21.md` section 18 on `limo-ros2-robot`. Touches are not measured on the robot
(no external truth): count them on video.

Run 164915 (303b09b, after the back-out-direction change and map snapshots): no bump, no near-body scan, no recovery;
the aisle was visited twice without trouble and no back-out ran, so the back-out change is untested on the robot; table
hall targets were all reached but the under-table floor has no fix (L-S10 open). One run is one sample: repeats pending. Its cap was 900 s, the others 600 s,
so driven and covered are not comparable one to one.

900 s-cap runs, 31 Dec 2026 (`limo_rebuild_2026-12-21.md` sections 20-21 on `limo-ros2-robot`). Touches counted by the
owner on video:

| | 164915 (303b09b) | 142654 (303b09b) | 144600 (303b09b, start turned 180 deg, chair in front) | 162245 (9ac6258, star-base fix) |
|---|---|---|---|---|
| End | finished by itself 725 s, home 792 s | time limit, 883 s | time limit, 879 s | finished by itself 792 s, home 828 s |
| Driven m | 136.4 | 143.7 | 157.4 | 155.2 |
| Covered m2 (of mapped free) | 98.2 (130.8) | 92.1 (134.7) | 107.8 (131.0) | 108.1 (133.3) |
| Rooms entered | 4 | 6 | 4 | 6 |
| Bumps felt / touches seen | 0 / not counted | 3 / stool legs, a wall | 0 / not counted | 1 / 0 |
| Longest stall s | 18.3 | 27.9 | 17.9 | 13.8 |
| Scans with lidar point within 3 cm of body | 0 of 7936 | 30 of 8850 | 16 of 8803 | 0 of 8297 |
| Re-driven before going home | 22 % | 25 % | 24 % | 18 % |

Run 142654 bumped a stool base 3 s after the doorway recheck forgot its arm marks; fixed in `d75c4af` (D41). Run
162245 is the only run of the fix: one sample, repeats pending. Battery 11.4 -> 11.1 V in 162245 (not recorded before).

## 7. What must be written (honest limits)

- ATE target < 11 cm and wall F1 > 95 % were **not met** (scene 1 seed mean 16.9 cm, scene 2 16.8 cm; F1 70.6-80.0 %).
  Likely cause: scan misfit while walking (ICP residual 16.6 mm walking vs 5.0 mm standing), body roll +-5-6 deg with a
  scan band up to 0.60 m; not fixed (D37).
- Scene 2 did not pass through the building; the goal was dropped (D39). Run 20261115_022940 reached the inner room
  through the north gap only; nearest-frontier only reached the south edge (K1).
- Return to start: implemented and unit-tested, added after the November final runs, not shown in a recorded
  simulation run (K5, T11). On the LIMO every robot run above ended at its start by its own estimate (0.03-0.05 m; no external truth on the robot).
- Scene 2 contacts (6 events, 0.35 s) came from map error (pose error 40 cm late in the run; planner clearance 15 cm).
- Six of seven agents catch their own errors; the Supervisor does not (K3).
- Median control step per scene: 33.8 / 22.5 ms, not "29 ms" (K6). Not a hard real-time loop (p95 140 / 160 ms).
- Not implemented (do not draw as built): crime-type video clips, tamper-evident logging, cloud sync, event trigger and
  decision stages, battery-aware return (K9, README 2). Scene understanding is a separate repository, not integrated.
- The quadruped heading is set directly in simulation (`core/robot.py`), not by leg-driven turning (T17).

## 8. What must not be claimed

- "Passed through the building" for any final run, or "the only one to pass" (K1).
- One ATE table mixing unaligned simulation ATE (3ee8edf) and aligned TUM ATE (5376648).
- The TUM 26.15 / 40.8 cm numbers from an earlier note: no saved source, withdrawn (T27).
- Simulator LIMO results as robot results.
- Any number not traceable to a run folder, a replay or `docs/results/`.

## 9. Known small mismatch to keep in mind

`config/scenes/limo.json` note text says narrow clearance "0.20 m", the value is `narrow_clearance_m 0.15`. The value is
what the robot runs; quote the value.
