# Final CoppeliaSim results, side by side (30 Dec 2026)

Every number below comes from a run folder (`runs/<id>`), a seeded replay of its recording, or a source table already
checked (`comparisons_verified_2026-12-29.md`). Truth is used only for scoring.

**Definitions (D35).**
- ATE is the RMSE of the 2D position, with no alignment, against the simulator's true pose.
- "Walls seen" scores the map against the real scene, at 10 cm, on the wall cells the camera could see.
- "Floor mapped" is the share of the floor the body can reach that the map marks as free.
- Contacts are counted by the contact check fixed on 30 Dec: before that it saw only the Kinect.

Final settings: 90 deg depth view (D37), scene 2 without route points (D38), code `3ee8edf` with no uncommitted
changes (unless a row says otherwise).

## 1. Our system, final runs

| | Scene 1 (office, 1800 s) sample A | Scene 1 sample B | Scene 2 (rescue, 2400 s) |
|---|---|---|---|
| Run | 20261229_223030 (c0165cf) | 20261230_032428 | 20261230_012455 |
| ATE live | 14.1 cm | 17.2 cm | 21.0 cm |
| ATE, 4 seeded replays | 14.15 / 10.76 / 12.55 / 13.82, mean 12.8 | 17.23 / 25.01 / 23.75 / 17.75, mean 20.9 | 20.96 / 15.20 / 19.31 / 11.91, mean 16.8 |
| ATE max | 31.2 cm | 35.2 cm | 44.2 cm |
| Walls seen: precision / recall / F1 | 80.8 / 79.2 / 80.0 % | 81.7 / 76.9 / 79.2 % | 67.2 / 74.4 / 70.6 % |
| Floor mapped | 93.4 % of 85.8 m2 | 92.8 % of 85.8 m2 | 95.1 % of 225.7 m2 |
| Explored free area | 87.6 m2 | 87.9 m2 | 240.5 m2 |
| Rooms completed | 5 of 8 | 8 of 8 | 13 of 15 |
| Path walked (truth) | 117.1 m | 140.8 m | 135.4 m |
| Stuck / unreachable targets | 1 / 1 | 0 / 0 | 1 / 11 |
| Contacts (fixed check) | not valid (old check) | **0** | **6 events, 0.35 s** (concrete blocks at (2.04, -1.55) and (-5.6, 2.1)) |
| Passed through the building | - | - | **No** (west part entered from the south, 583-675 s, left south) |
| Scans matched | 43.4 % | 38.8 % | 25.8 % |

Scene 1 over all 8 seeded replays: mean ATE 16.9 cm.

## 2. Same code, one change at a time (scene 1)

| Variant | Run or recording | ATE |
|---|---|---|
| 90 deg view (final) | 223030, 4 seeds | mean 12.8 cm |
| 60 deg view (the scene's Kinect) | 231301, 4 seeds | mean 16.8 cm (18.15 / 12.15 / 16.87 / 19.93) |
| Without scan matching (odometry + gyro) | 223030 ablation | 369.9 cm |
| Without the Manhattan heading prior | 223030 ablation | 177.7 cm |
| Without loop closure | 223030 ablation | 12.0 cm (lower than full on this recording) |
| Without the degeneracy filter | 223030 ablation | 13.3 cm (lower than full on this recording) |

## 3. Other SLAM methods on the same recordings (ATE RMSE, no alignment)

| Method | Scene 1, 90 deg (223030) | Scene 1, 60 deg (231301) | Scene 2, 90 deg (012455) |
|---|---|---|---|
| **Ours** | **14.1 cm** (seed mean 12.8) | **18.2 cm** (16.8) | **21.0 cm** (16.8) |
| Odometry only | 370.1 cm | 291.5 cm | 686.1 cm |
| BreezySLAM, seeds 1-4, mean (sd) | 1325.6 (239.8) cm | 1544.8 (426.4) cm | 1546.7 (264.4) cm |
| Cartographer, default | 443.5 cm | 510.9 cm | 842.6 cm |
| Cartographer, odometry x10 + strict loops | 355.9 cm | 561.1 cm | not run |

BreezySLAM and Cartographer run at their default settings and are made for 360 deg laser scanners, not a 60-90 deg
depth camera. Say this next to the numbers.

## 4. Exploration: ours vs nearest-frontier (Yamauchi), same code and view

| | Scene 1 ours (B) | Scene 1 nearest | Scene 2 ours | Scene 2 nearest |
|---|---|---|---|---|
| Run | 20261230_032428 | 20261230_035753 | 20261230_012455 | 20261230_022716 |
| Floor mapped | 92.8 % | 74.8 % | 95.1 % | 58.0 % |
| Explored free area | 87.9 m2 | 57.2 m2 | 240.5 m2 | 140.7 m2 |
| Path walked | 140.8 m | 21.6 m | 135.4 m | 48.5 m |
| ATE | 17.2 cm | 18.4 cm | 21.0 cm | 10.5 cm |
| Walls seen F1 | 79.2 % | 75.0 % | 70.6 % | 84.7 % |
| Contacts | 0 | 15 (1.95 s) | 6 (0.35 s) | 65 (8.35 s) |
| Stuck events | 0 | 2 | 1 | 5 |

Nearest-frontier's lower scene 2 ATE comes with a third of the path and 58 % of the floor. In scene 1 it stood still at
(-4.12, 2.26) from about 600 s to the 1800 s limit with 93 frontiers left (contacts all at 58 s and 282-287 s); its
ATE is over a mostly standing run. Both nearest runs are one sample each.

## 5. Against the November finals (older code, 60 deg, re-scored with D35)

| | Scene 1: run 34 (best-sim-v3) | Scene 1 final 001709 | Scene 2 final 022940 (route) | Scene 2 run 14 (no route) |
|---|---|---|---|---|
| ATE | 11.7 cm | 14.8 cm | 28.8 cm | 19.0 cm |
| Walls seen F1 | 94.9 % | 82.0 % | 59.7 % | 70.6 % |
| Floor mapped | 94.9 % | 94.5 % | 87.4 % | 68.9 % |
| Passed through the building | - | - | No | **Yes** (613.9-692.6 s south to north, back 704.4-787.4 s) |
| Code pinned | yes (tag) | no (uncommitted changes) | no | no |

The headless simulator repeats a run exactly from the same start (223030 = 235714 to 0.000000 m), but after a scene
reload the run took a different route (032428). So sample A and sample B are two different routes.

## 6. Published systems (context only, numbers checked against the sources)

| Source | Metric | Value | Like-for-like? |
|---|---|---|---|
| TUM RGB-D Pioneer (MM, RTAB-Map / OpenVSLAM / ORB-SLAM3) | ATE RMSE, 4 sequences, mean | 28.7 / 39.2 / 172.0 cm | **Ours on the same sequences (code 5376648, with F86): 23.0 cm** (scene 2 settings; 15.2 / 23.1 / 33.2 / 20.4), 24.3 cm with scene 1 settings; wheel odometry 28.7 cm. Caveats: `paper_comparisons_2026-12-30.md` |
| A1 quadruped SLAM (Cartographer) | ATE RMSE, ~5 m paths | 4.0-139.7 cm | same metric, real lidar, short paths |
| Explore-Bench | time to 90 / 99 % explored | 124-230 / 145-537 s | other maps, 360 deg lidar: pattern only |

No published source gives map precision/recall/F1 at 10 cm, or uses a narrow depth-only view.

## 7. Targets (D35) against the results

| Target | Result | Met? |
|---|---|---|
| ATE < 11 cm | scene 1: 14.1 / 17.2 cm live, seed mean 16.9 cm; scene 2: 21.0 cm live, seed mean 16.8 cm | **No** |
| Walls seen precision > 95 % and F1 > 95 % | 80.8 / 81.7 / 67.2 % precision | **No** |
| Floor mapped (as much as possible) | 92.8-95.1 % | best so far in scene 2 (was 87.4 %) |
| No collisions | scene 1 B: 0; scene 2: 6 brief touches (0.35 s) | scene 1 yes, scene 2 no |
| All rooms, no re-exploring | scene 1 B 8 of 8 rooms, frontiers done at 1262 s; scene 2 13 of 15 | scene 1 yes |
| Scene 2 passes through the building | no (run 14 did, older code) | **No** |

Why ATE stays above 11 cm: while walking, the scan fits the map worse (ICP residual 16.6 mm against 5.0 mm standing).
The likely cause is the body roll of +-5-6 deg with a scan band up to 0.60 m, which this flattened recording cannot
test (`PROGRESS.md` 2026-12-30). A scan-levelling fix was offered and the owner chose to finish the runs instead (D37).
