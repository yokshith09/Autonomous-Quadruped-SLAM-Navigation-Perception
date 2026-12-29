# Comparison numbers checked against primary sources (29 Dec 2026)

Status: V = VERIFIED (seen in source), M = MISMATCH, NC = NOT CHECKED.
"Ours" = one simulated depth camera, 60 or 90 deg horizontal view, 10 m range, no lidar.

## Part A: the 7 candidates

### 1. Holz, Basilico, Amigoni, Behnke - Evaluating the Efficiency of Frontier-Based Exploration Strategies
ISR/ROBOTIK 2010, Munich. Authors, title, venue: V.
URL: https://www.ais.uni-bonn.de/papers/ISR_Robotik_2010_Holz_Exploration.pdf
Sim (Player/Stage, MSRDS), SICK LMS 200 lidar, 180 deg, 1 deg step. Metric: total path (m) until no reachable frontier; mean +/- std. Table 1: 10 runs.

| metric | value | unit | definition | table | status |
|---|---|---|---|---|---|
| Open space ~256 m2: random / closest / +RR / +RR+Seg / DT n=100 / DT n=500 | 102.84+/-34.50, 73.71+/-1.00, 70.45+/-0.97, 72.89+/-5.77, 100.01+/-17.64, 98.27+/-11.76 | m | path to full coverage | 1 | V |
| AVZ 5th floor: random / closest / +RR / +RR+Seg / DT n=500 | 601.51+/-141.93, 382.07+/-3.99, 361.88+/-3.01, 359.77+/-12.91, 447.68+/-32.78 | m | same | 2 | V |
| Hospital: same order | 669.17+/-186.41, 281.07+/-3.82, 253.09+/-3.12, 221.37+/-19.97, 312.68+/-38.11 | m | same | 3 | V |

RR = repetitive re-checking, Seg = map segmentation, DT = decision-theoretic.

### 2. Trejos, Rincon, Bolanos, Fallas, Marin - 2D SLAM Algorithms Characterization, Calibration, and Comparison...
Sensors 2022, 22(18):6903, doi:10.3390/s22186903. Authors, title, venue: V.
URL: https://www.mdpi.com/1424-8220/22/18/6903 ; tables read from https://www.ebi.ac.uk/europepmc/webservices/rest/PMC9506160/fullTextXML
Gazebo, TurtleBot3 Burger, 2D lidar (range: not found in text), 3 arenas, 15 observations.
Pose error = mean Euclidean distance (NOT RMSE ATE), text says m. Map error = mean nearest-neighbour distance from ground-truth point to SLAM map, cm.

| metric | Cartographer | Gmapping | Hector | Karto | RTAB-Map | unit | table | status |
|---|---|---|---|---|---|---|---|---|
| Pose error, total mean | 1.0312 | 0.2997 | 155.5109 | 0.0873 | 0.0363 | m | 11 | V |
| Pose error, total std | 0.4678 | 0.3066 | 580.9297 | 0.0743 | 0.0515 | m | 11 | V |
| Map error, total mean | 5.5036 | 15.0043 | 17.5320 | 4.2696 | 3.0809 | cm | 12 | V |
| CPU, total mean | 138.1737 | 52.0110 | 15.3132 | 29.2278 | 25.1455 | % | 13 | V |

Warning: the paper is not consistent with itself. Table 16 uses 2.8461 (map), 24.1511 (CPU), 0.0292 (pose) for RTAB-Map, not the values in Tables 11-13, and for Cartographer pose it uses 0.4678 (the std) as the mean. Hector pose mean is driven by divergent runs (2255 m in one). Cite Tables 11-13 only, with this note.

### 3. Labbe, Michaud - RTAB-Map as an Open-Source Lidar and Visual SLAM Library...
Journal of Field Robotics 36(2):416-446, 2019; arXiv:2403.06341 (posted 2024). Cite the year as 2019.
URL: https://arxiv.org/html/2403.06341v1
MIT Stata Center bags (real PR2). Long range = UTM30 lidar, 30 m. Short range = same scans cut to 5.6 m. ATEend / ATEmax (m), from the TUM ATE tool; not RMSE over the whole path.

| Odometry -> SLAM (ATEend/ATEmax, seq 12-14-25 ; seq 12-33-29) | long range | short range (5.6 m) | table | status |
|---|---|---|---|---|
| S2M -> RTAB-Map | 0.05/0.05 ; 0.08/0.09 | 0.07/0.08 ; 0.09/0.10 | 9 | V |
| Cartographer | 0.11/0.11 ; 0.10/0.12 | 0.45/0.52 ; 0.32/0.47 | 9 | V |
| GMapping | 0.19/0.19 ; 0.10/0.16 | 1.71/1.71 ; 0.38/1.84 | 9 | V |
| Karto | 0.22/0.29 ; 0.15/0.17 | 0.48/0.60 ; 0.21/0.21 | 9 | V |
| Hector (no odometry) | 0.06/0.07 ; 0.09/0.09 | 4.59/4.59 ; 5.53/5.53 | 9 | V |

### 4. Yang, Zhang, Fu, Manchester - Cerberus: Low-Drift Visual-Inertial-Leg Odometry For Agile Locomotion
arXiv:2209.07654 (2022). Page says "submitted to IEEE ICRA 2023"; publication not checked. URL: https://arxiv.org/pdf/2209.07654
Real quadrupeds: stereo cameras + IMU + joint and contact sensors. Drift % = final position error / distance.

| dataset | KF | VINS | VILO no calib | VILO calib | table | status |
|---|---|---|---|---|---|---|
| Indoor (mean of 10) | 6.53% | 1.31% | 1.02% | 0.92% | II | V |
| Street | >10% | 0.89% | 0.70% | 0.85% | II | V |
| Track | >10% | 3.9% | 2.6% | 0.98% | II | V |
| Campus | >10% | break | 3.32% | 1.65% | II | V |

### 5. Hess, Kohler, Rapp, Andor - Real-Time Loop Closure in 2D LIDAR SLAM
ICRA 2016 (venue from memory is not used here: the PDF itself does not print it, so venue NC). Title, authors: V.
URL: https://research.google.com/pubs/archive/45466.pdf
2D lidar, Radish data sets. Error = relative pose error between hand-checked pose pairs (m), not ATE. Xeon E5-1650 3.2 GHz.

| dataset | abs translational error (m) | data duration (s) | wall clock (s) | table | status |
|---|---|---|---|---|---|
| Aces | 0.0375+/-0.0426 | 1366 | 41 | II, V | V |
| Intel | 0.0229+/-0.0239 | 2691 | 179 | II, V | V |
| MIT Killian Court | 0.0395+/-0.0488 | 7678 | 190 | II, V | V |
| MIT CSAIL | 0.0319+/-0.0363 | 424 | 35 | II, V | V |
| Freiburg bldg 79 | 0.0452+/-0.0354 | 1061 | 62 | II, V | V |
| Freiburg hospital (local / global) | 0.1078+/-0.1943 / 5.2242+/-6.6230 | 4820 | 10 (as printed; looks odd) | II, V | V |
Also Deutsches Museum: 1913 s data, 2253 m, 360 s wall clock (V).

### 6. Xu, Yu, Tang, Qiu, Wang, Shen, Wang, Yang - Explore-Bench
ICRA 2022 (arXiv comment), arXiv:2202.11931. V. URL: https://arxiv.org/html/2202.11931v1
Section IV-A, exact meaning:
- T_total = "The total time T_total when the exploration ratio is 99%."
- T_topo = "The time T_topo when the exploration ratio is 90%." (the paper says 90% gives the main layout and connectivity)
So the search label "time to 90 / 99 % coverage" was right: T_topo = 90%, T_total = 99%.
Gazebo, TurtleBot3 Burger, 360 deg laser, 7 m range, Cartographer map.

| map | T_topo (90%) | T_total (99%) | unit | table | status |
|---|---|---|---|---|---|
| loop | 124 | 145 | s | III, cost-based | V |
| corridor | 162 | 169 | s | III | V |
| corner | 210 | 426 | s | III | V |
| room | 159 | 210 | s | III | V |
| comb1 | 169 | 175 | s | III | V |
| comb2 | 230 | 537 | s | III | V |

### 7. Farias, Martin, Flores, Melgar, Nunes, Sodre, Moraes, Grando - Situation Aware Frontier Prioritization for Quadruped Search and Rescue
arXiv:2608.02571 (Aug 2026), preprint only. V. URL: https://arxiv.org/html/2608.02571v1
Gazebo, Unitree Go2 model, 20 runs per method. No lidar/camera type, range or view angle stated (searched the page). Completion = successful runs; path length = distance in mission; no SLAM error.

| method | S1 completion, mission time, path | S2 completion, mission time, path | unit | table | status |
|---|---|---|---|---|---|
| Nearest frontier | 17/20, 499.6, 70.91 | 18/20, 414.9, 60.88 | s, m | 1 | V |
| Theirs (SA) | 15/20, 548.7, 79.11 | 20/20, 373.5, 57.45 | s, m | 1 | V |
| Information gain | 19/20, 424.2, 58.67 | 14/20, 612.9, 91.05 | s, m | 1 | V |
| Risk-aware | 17/20, 528.2, 74.62 | 19/20, 391.8, 60.72 | s, m | 1 | V |

## Part B: evaluation/benchmarks.py

| source | what was checked | status | URL |
|---|---|---|---|
| MNE (Deng et al., CVPR 2025, pp.1485-1494, DOI) | pages/DOI (Crossref); MNE_REPLICA (Table 1, global, 11 rows); MNE_APARTMENT (Table 2, global, 12 rows); MNE_RUNTIME (Table 5) | V, all | https://openaccess.thecvf.com/content/CVPR2025/papers/Deng_MNE-SLAM_Multi-Agent_Neural_SLAM_for_Mobile_Robots_CVPR_2025_paper.pdf |
| ORB2 (arXiv 1610.06475) | ORB2_TRACK_MS 25.58 ms, Table IV, fr3 office, RGB-D 640x480, i7-4790 | V | https://arxiv.org/pdf/1610.06475 |
| MM (Merzlyakov, Macenski, IROS 2021) | TUM_PIONEER, Table IV, 3 methods x 4 sequences + average | V, all | https://arxiv.org/pdf/2107.07589 |
| A1 (Chen, Dellaert, arXiv 2022) | Table 1 distance and speed, Table 2 APE RMSE, 4 rows | V, all | https://arxiv.org/pdf/2211.14432 |
| QUAD (Corlito et al., arXiv 2026) | 7 distances (Table I); ATE/RPE (Tables II-IV); CPU/RAM (Table V) | V, with notes below | https://arxiv.org/pdf/2606.19067 |
| FARE (Liao et al., arXiv 2026) | FARE_INDOOR Table I(a), 5 rows; wheeled robot, 16-channel 3D lidar, 2 m/s | V, all | https://arxiv.org/pdf/2601.14681 |
| ROS (Filipenko, Afanasyev, arXiv 2025) | title, authors only; file holds no numbers from it | V | https://arxiv.org/abs/2501.09490 |
| SPOT | 1.6 m/s, 90 min, 564 Wh, IP54, 360 deg 4 m; Directed Exploration uses known waypoints only | V | https://bostondynamics.com/products/spot/ ; https://dev.bostondynamics.com/docs/concepts/autonomy/directed_exploration.html |
| ANYMAL | 0.75 m/s, 90-120 min, 2 km, 2x i7, IP67, 360 lidar, 6 depth, 2 cameras | V | https://www.anybotics.com/robotics/anymal/ |
| GO2 | L2 360x96, depth EDU only, app map + specified path, ~5 m/s lab, 1-2 h / 2-4 h, prices, 8-core CPU | V ("optional Orin" for EDU: page says module such as Orin) | https://www.unitree.com/go2 |
| B2 | 1 lidar, 2 depth, 2 optical, >6 m/s, 4-6 h, i5/i7, Orin NX, IP67, human operation note | V | https://www.unitree.com/b2 |
| X30 | IP67 and runtime 2.5-4 h | V | https://www.deeprobotics.cn/en/products/detail/6.html |
| X30 speed | file ">= 4 m/s"; page now "4.5 m/s top tested, 2.5 m/s max operating" | M | same |
| X30 sensing | file "sensors not listed"; page now "LiDAR x4, wide-angle camera x1" | M | same |
| X30 compute | file "not stated"; page now "octa-core 64-bit industrial processor x2" | M | same |
| X30 autonomy text | "darkness, strong light and flicker; surveying and mapping" not seen as written; page says zero-light, inspection, patrol, route planning | NC (page changed) | same |
| X30 URL | old en.deeprobotics.cn does not resolve; use www.deeprobotics.cn | M | same |
| HOVERMAP | LiDAR, pilot assist / waypoint / exploration, GPS-denied, onboard | V | https://www.emesent.com/autonomy |

QUAD notes (no error in the file, but say these when citing):
- ORB-SLAM3 stereo-inertial 0.229 / 0.014 (Table IV, ADIS) is a partial mean (one mission failed, marked *). Same for RTAB-Map stereo 0.579 (*), RTAB-Map RGB-D 2.413 (*). Means over different mission sets are not like-for-like.
- The paper's own Table V prints 0.96 / 0.10 for RTAB-Map stereo; Table II prints 0.579 / 0.058. The file uses Table II. 0.96/0.10 looks like the DPV-SLAM row (0.97/0.06) mixed in, but that is my guess.
- A1: paper text says trajectories 2,3 were 2-3x faster than "1 and 2"; table values in the file are right.

## Summary: what can be compared like-for-like with ours

| our metric | source | like-for-like? | sensor difference |
|---|---|---|---|
| 2D pose ATE RMSE (cm) | A1 (Cartographer 4.0-139.7 cm) | Same metric (RMSE APE), ~5 m paths, real quadruped: closest, but short paths | 2D lidar (+IMU) vs our 60/90 deg depth |
| | TUM Pioneer (MM) | Same metric; like-for-like only if we run the same sequences | real Kinect RGB-D, wheeled |
| | MNE, QUAD | RMSE ATE but other scenes/3D: context only | RGB-D / stereo / 3D lidar |
| | Trejos | No: mean distance, not RMSE | 2D lidar, sim |
| | RTAB-Map Table 9 | No: end/max error | lidar 30 m or 5.6 m, real |
| | Cartographer, Cerberus | No: relative error / drift % | lidar; stereo+legs |
| Map precision/recall/F1 at 10 cm | none | No source. Trejos gives one-way mean distance (cm); MNE gives Comp.Ratio at 5 cm in 3D | - |
| Coverage % | Explore-Bench (90/99% are thresholds) | Pattern only; other maps | 360 deg lidar 7 m |
| Path length (m) | Holz | No absolute match (other maps). Only relative saving against nearest frontier on their own maps | 180 deg lidar |
| | Farias, FARE | No: other maps; FARE wheeled 16-ch 3D lidar | Farias: sensor not stated |
| Time to coverage (s) | Explore-Bench | Only if we use their maps, speed and 90/99% definition | 360 deg lidar 7 m |
| | Farias, FARE | No: mission / completion time on other maps | as above |

No source uses a narrow depth-only view, so none is a strict like-for-like except TUM Pioneer replay (and that is RGB-D).
