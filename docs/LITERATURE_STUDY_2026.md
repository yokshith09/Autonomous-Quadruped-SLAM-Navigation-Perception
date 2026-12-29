# Deep Literature Study and Critical Research Review: Autonomous SLAM, Exploration, and Cross-Platform Evaluation

**Repository:** `e:\project_phase1\Agentic_pipeline` (branch `limo-ros2-robot`, HEAD `1e58a0c`, plus inspected uncommitted working-tree state)  
**Review Date:** 2026-12-21  
**Role / Perspective:** Senior robotics researcher & peer-reviewer (IEEE T-RO / RA-L / ICRA / IROS / JFR standards)  
**Scope Note:** No source code, tests, configs, or existing experiment logs were modified. Every project number below is traced to a recorded run folder, JSON file, or verified audit document in this repository. Every literature citation was checked against arXiv, Crossref/DOI metadata, or official publisher listings; unverified entries from earlier repository notes are explicitly flagged.

---

## 1. Executive Summary & Reviewer Verdict

### Overall Verdict
As of commit `1e58a0c` (and the inspected uncommitted working-tree prototypes), this repository contains **substantive engineering and a strong diagnostic evaluation harness**, including reproducible negative results against Cartographer and BreezySLAM on narrow-FOV (`58°` scanned / `60°` camera) depth slices, a real-robot ROS 2 Foxy port deployed on an AgileX LIMO Pro, and rich failure-mode logs across **23 recorded real-hardware `bag=True` runs** (Dec 16–21, 2026) plus **20 uncommitted non-physics raster-sim sweeps (`runs/sim/`, snapshot `2026-12-21`: 21 tabulated directories plus the in-progress `OLD/` sweep = 22 directories and 8 top-level files including `OLD.txt`, `legs_0.log`, and 6 `limo_*.png` snapshots)**. However, **it is not currently ready for submission to a top-tier robotics venue (ICRA/IROS/RSS/RA-L/T-RO)** without fixing critical scientific, methodological, and documentation issues.

The three largest blockers a strict reviewer would immediately flag are:

1. **Non-equivalent sim-to-real platform pairing (construct & external validity failure):** Simulation benchmarks evaluate a **6-joint quadruped** (`main_agentic.py`, CoppeliaSim) with a **60° Kinect depth camera (58° 2D scan slice)**, lookup-table leg odometry, synthetic gyro, and **direct yaw overwriting** (`setObjectOrientation`). Real-robot tests evaluate a **wheeled skid-steer robot** (AgileX LIMO Pro, `ros2_main.py`, ROS 2 Foxy) with a **220° 2D LiDAR**, **Orbbec DaBai depth camera** (for low obstacles), wheel odometry, and an HI226 IMU. These platforms share core software modules, *not* dynamics, perception geometry, sensing failure modes, or kinematics. Claims that "sim validates the robot" are scientifically invalid.
2. **Evidence fragility & unresolved documentation discrepancies:** Every headline simulation result is a **single live run** (`n = 1`) executed with `uncommitted_changes: true` (and the Scene 2 `.ttt` file is untracked). Earlier docs (`docs/report_phase2/Phase2_Report.tex`, `G040_ppt_ordered.tex`) retain **refuted claims** (e.g., K1: claiming the robot crossed through the damaged building in Scene 2 when true-path analysis in `KNOWN_ISSUES.md` shows it did not). Every real-robot run from Dec 16–21 lacks external ground truth, and the Dec 21 run (`limo_20261221_111233`) actually **regressed severely** (`longest_stall_s = 233.8 s`, `driven_m = 5.42 m`, `safety_stops = 1251`) immediately after commit `1e58a0c` loosened floor-plane fit tolerances (`rms <= 11 mm`, `height <= 6 cm`), accepting a corrupted `0.246 m / +4.7 deg` plane fit.
3. **Weak relative novelty against 2022–2026 state of the art:** Individual components (PL-ICP, 2-DOF fixed-yaw DCS pose graph, log-odds grid, frontier exploration, A*, layered costmaps, turn-away recovery) are classical and well-established. On real Kinect data (TUM RGB-D Pioneer), the system (`25.9 cm` avg ATE) only marginally beats raw wheel odometry (`28.7 cm`) and loses on two of four sequences (`slam`, `slam3`).

### Bottom Line: Where Defensible Publishable Value *Does* Exist
Despite these gaps, a **sharply scoped systems/empirical paper** (e.g., *IEEE RA-L*, *Sensors*, *Robotics and Autonomous Systems*, *Autonomous Robots* systems track, or ICRA/IROS workshop/field-robotics track) is defensible **if** reframed around:
- **Failure-mode-driven, low-compute, CPU-only indoor exploration** combining **blind-spot-aware 2D LiDAR + floor-plane-validated RGB-D low-obstacle fusion** on budget wheeled hardware (with an honest diagnostic comparison against `slam_toolbox` / Cartographer on recorded bags).
- **Controlled empirical study of narrow-FOV (58°–60°) sliced depth SLAM** showing *quantitatively* why standard 360°-oriented 2D laser SLAM (Cartographer, BreezySLAM) fails catastrophically on narrow depth slices while submap PL-ICP + stand-still gyro calibration + odometry gating maintains bounded drift.
- **Honest "no-mocap" real-world failure taxonomy & benchmark** (quantifying glossy-tile floor-plane corruption, doorway inflation closure, frontier-planner reachability disagreement, loop-overrun phase lag, and recovery-spin SLAM desynchronization).

---

## 2. System Audit: What Actually Exists in the Repository

Before comparing with literature, a reviewer must separate **three distinct codebases/states** inside this repository.

| Aspect | Simulation Stack (`main_agentic.py`) | Real-Robot Stack (`ros2_main.py`, HEAD `1e58a0c`) | Uncommitted WIP Prototypes (not yet deployed/validated) |
|---|---|---|---|
| **Robot platform** | CoppeliaSim simulated quadruped (`LizardRobot`, 6 joints: 2 hips, 4 legs) | AgileX LIMO Pro (322 × 220 mm, differential/skid-steer wheeled mode) | Targets LIMO Pro (`limo_sim.py` 2.5 cm raster sim) |
| **Compute & OS** | Desktop CPU, Windows 11, Python 3.12, pure Python/NumPy/Numba | Onboard Jetson (CPU-only execution), ROS 2 Foxy, Python 3.8 | Pure Python/NumPy/Numba (`limo_sim.py` PC rehearsal) |
| **Primary ranging sensor** | Simulated Kinect depth (60° FOV, 2D slice 4–20 cm above body, ~356–629 pts/scan) | YDLIDAR T-mini Pro (`/scan`, 10 Hz, 247 beams, **220° FOV: −110° to +110°, rear 140° blind**) | Same LIMO sensors simulated in `limo_sim.py` |
| **Secondary perception** | Floor-edge (drop) check ahead from depth image | Orbbec DaBai depth camera (`/camera/depth/image_raw`) -> `CameraLayer` (4–40 cm obstacles, `max_range 1.8 m`) | Tighter floor-fit guard (`rms <= 5 mm`, `height <= 3.0 cm`, `pitch <= 5.0 deg`, `slope_slack`, `camera_max_range_m = 1.1` — updated mid-session in working tree) |
| **Odometry & IMU** | Lookup curve (`GAIT_SPEED_CURVE × ODOM_SCALE`) + **synthetic gyro** (bias ±0.05°/s, noise 0.10°/s) | Wheel odometry (`/odom`, 50 Hz) + HI226 IMU (`/imu`, 100 Hz) | Same |
| **Turning mechanics** | **Direct yaw write (`setObjectOrientation`, 0.06 rad/step)** — simulation shortcut F23 | Real skid-steer `/cmd_vel` capped at `0.15 m/s` + turn-sweep safety check | SE(2) exact-rectangle manoeuvre planner (`core/local_motion.py`) |
| **SLAM Estimator** | `ICPPoseEstimator`: PL-ICP scan-to-submap (8/16 keyframes), odom gate, degeneracy filter, **2-DOF translation-only fixed-yaw DCS-IRLS PGO** (`robust_pgo_closure()`, `core/slam.py:497-541`, `spsolve`, updating only `kf.x, kf.y`; legacy fallback `optimize_pose_graph()` at `core/slam.py:543-563` linearly interpolates `x, y, yaw`), optional Manhattan prior (`manhattan_gain = 0.1` Scene 1; `0.0` Scene 2) | Same `ICPPoseEstimator` (`manhattan_gain = 0.0`, 8 keyframes, `gyro_calibration_s = 5.0`) | **`core/scan_map.py` (`ScanMapEstimator`)**: correlative/likelihood-field scan-to-map matching replacing PL-ICP |
| **Exploration / Planning** | 7 bus agents (actual rates **20/20/20/2/4/20/2 Hz**); wavefront frontier + A* (0.20 m / 0.15 m narrow) + operator route (Scene 2) | Same agents + `graded_cost` (0.15 m lethal, 0.30 m soft), `return_home`, `LOOK_AND_GO` escape | **`agents/coverage_agent.py`**: visibility-based coverage (`COVER_R = 1.5, 0.8 m`) replacing frontier target selection |
| **Raycasting & JIT Runtime** | `_raycast_kernel` (`@njit(cache=True)`, stops at occupied cells; optional Python fallback in `core/grid.py`) | Same + `numba` cache loading; cold compile rare | **`_raycast_lidar`** (`core/grid.py`, `+53/-0`): clears occupied cells along 2D LiDAR rays at half rate; **`numba` required** in `local_motion.py` (`warmup_all()` in `ros2_main.py:233-239`: **~1 min cold compile after update** on robot) |
| **Ground truth** | Exact CoppeliaSim pose & mesh geometry (`truth_eval.py`, isolated via `audit.py`) | **None** (only tape eyeball on run `163003`: ~1 m error vs 0.455 m estimate) | Raster truth in `evaluation/limo_sim.py` (non-physics 2.5 cm grid; `limo_sim.py:10` warns only robot runs count as results) |

### Uncommitted Working-Tree State (`git diff --stat`, `HEAD 1e58a0c`)
Nine tracked files are modified (`347 insertions(+), 870 deletions(-)` total at end of review; `6 code/test files` changed; note `core/depth.py` and `config/scenes/limo.json` were modified externally during this session):
- **`core/limo.py` (`+30/-217`):** removes legacy reactive/escape helpers (`turn_clear`, `sweep_escape`, `blocked_ahead`, `clear_straight_ahead`, `free_distances`, `pick_escape_bearing`, `drive_straight`), replacing them with `near_points()`, `_send(v, margin=MARGIN)`, and `drive(v, w, margin)`.
- **`ros2_main.py` (`+190/-127`):** adds `warmup_all()` (pre-compiling `planner_module`, `local_motion`, `grid`, `CoverageAgent`, and `ScanMapEstimator`), `seen_floor_window()`, `path_target()`, parameterized `map_points_near(radius_m=0.45)`; removes `_robot_points()`, `step_escape()`, `rear_clear_now()`.
- **`tests/test_limo.py` (`+10/-447`):** deletes tests for the removed escape/turn-clear/reverse-budget functions (new WIP tests live in untracked `tests/test_limo_motion.py`).
- **`core/grid.py` (`+53/-0`):** adds Numba-compiled `_raycast_lidar` (`self.lidar = True`) so 2D LiDAR rays clear stale moving-person cells at half rate instead of terminating at occupied cells forever.
- **`core/depth.py` (`20 +-`):** tightens `fit_floor()` to `rms <= 5 mm`, `height_err <= 3.0 cm`, `pitch_err <= 5.0 deg`, adds `slope_slack` (`slope_slack * p[:, 2]`), and notes window-glare glossy-tile distortion beyond 0.7 m. *(Earlier snapshot in this session had `6 mm / 1.5 cm / 1.0 deg`; updated externally.)*
- **`agents/locomotion_agent.py` (`+8/-3`):** adds `self.reactive` flag (set `False` on LIMO so `local_motion` owns obstacle handling) and `self.turn_exit_rad` hysteresis.
- **`config/scenes/limo.json` (`8 +-`):** updates mounted camera prior from `0.186 m / 0.0 deg` to `0.179 m / -1.8 deg` (citing `camera_note`: *"10 floor fits of 16-17 Dec 2026 with a residual of 4 mm or less"*: `0.176–0.183 m`, `-1.4..-2.1 deg`; **7 of the 23 `bag=True` runs** on disk have `rms <= 4.0 mm`, implying 3 additional Dec 16–17 fits not among these 23 `bag=True` folders) and reduces `camera_max_range_m` from `1.8` to `1.1` (glossy tiles against window).
- **Remaining tracked diffs:** `.gitignore` (`+1`) and `runs/20261113_213216/truth_eval.json` (`+38/-65`). Untracked WIP modules include `agents/coverage_agent.py`, `core/local_motion.py`, `core/scan_map.py`, `evaluation/limo_sim.py`, `evaluation/worlds/`, `tests/test_limo_motion.py`, and `runs/sim/`.

### Critical Internal Audit Findings (`KNOWN_ISSUES.md`, `docs/research/01–05`, and Verified Run Data)
1. **Known documentation errors (`docs/project/KNOWN_ISSUES.md`, verified against `docs/report_phase2/Phase2_Report.tex`):**
   - **K1 (Critical):** `docs/report_phase2/Phase2_Report.tex` (**L265** TC-02, **L465** comparison table `"yes"`, **L594** figure caption) and `G040_ppt_ordered.tex` claim the robot *"passed through the building (in at 218 s, out of the north doorway at 594 s)"* in Scene 2 (`runs/20261115_022940`). True-path inspection shows it entered the west part from the south (185–297 s), exited south, entered the north gap at ~602 s, and exited north (~669 s) — **it never crossed south-to-north** (closest true approach to east-room waypoint: `0.61 m`). Because `ROUTE_REACHED_M = 0.6 m` is evaluated on the *drifting estimated pose*, false completion occurred.
   - **K2:** Agent rates declared as `10/10/10/1/5/20/2 Hz` in `docs/report_phase2/Phase2_Report.tex` / `README.md` are **not enforced**; actual rates at 20 Hz tick are `20/20/20/2/4/20/2 Hz`.
   - **K3:** Failure isolation claims were inconsistent (all agents except `SupervisorAgent` catch exceptions in `step()`).
   - **K4:** Reports state "12 joints" whereas `core/robot.py:54-60` controls **6 joints**.
   - **K5:** Return-to-start was committed (`c117bd5`, 2026-11-15 13:08) *after* both final simulation runs (`00:17`, `02:29`), so it is unverified in any full CoppeliaSim mission.
   - **K6:** "Median control step 29 ms" in `docs/report_phase2/Phase2_Report.tex` (**L121** NFR-01, **L313** table, **L612** summary) averages `33.8 ms` (Scene 1) and `22.5 ms` (Scene 2).
   - **Benchmark mixing:** `docs/report_phase2/Phase2_Report.tex` (**L442**) cites *"cuts the odometry error by 96% in scene 1 and 22% in scene 2"*, which comes from **older best runs** (`run 34`: `11.7 vs 291.4 cm`; `run 19`: `12.3 vs 15.7 cm`), not the final full-length runs (`14.8 cm` and `28.8 cm`).
2. **Traceability gap:** Both final CoppeliaSim runs (`20261115_001709`, `20261115_022940`) and **22 of 23** real LIMO `bag=True` runs (only `limo_20261216_160340` at `d52fddc` has `uncommitted_changes: false`) record `"uncommitted_changes": true` in `manifest.json`. The Dec 18–21 runs save a `~2.3 MB` `uncommitted.diff` (e.g., `2,312,606 B` in `20261221_111233`), inflated by whole-file CRLF/LF replacement diffs that obscure algorithmic changes.
3. **New real-robot finding (`limo_20261221_111233` vs. `1e58a0c`):** Commit `1e58a0c` raised `fit_floor()` acceptance limits to `rms <= 11 mm`, `height_err <= 6 cm`. Across all **23** Dec 16–21 `bag=True` runs, every fit with `rms <= 4 mm` gave **`0.176–0.183 m`, `-1.4..-2.1 deg`**, whereas `rms 9–11 mm` drifted up to `0.246 m / +4.7 deg`. In `limo_20261221_111233`, the accepted plane was `height = 0.246 m, pitch = +4.7 deg, rms = 10.5 mm` — **+6.0 cm above** the old `0.186 m` prior (**+6.7 cm above** the `0.179 m / -1.8 deg` `rms <= 4 mm` cluster). That tilted plane lifts floor 0.3 m ahead by ~4 cm, turning flat floor into persistent camera obstacles (`safety_stops = 1251`, `turns_edged_clear = 3691`, `longest_stall_s = 233.8 s`, `driven_m = 5.42 m`, `18` recoveries). The uncommitted `core/depth.py` diff reverts limits to `rms <= 5 mm, height_err <= 3.0 cm, pitch_err <= 5.0 deg` (and `config/scenes/limo.json` caps `camera_max_range_m` at `1.1 m`).
4. **Synthesized internal findings from `docs/research/01–05`:**
   - **`01_robot_data_analysis.md` (Dec 16 forensic audit, P1–P11):** Early exits in wall-start runs (`164553`, `164745`, `164921`: 57–74 s, 59–68% unused) stem from fallback selection of raw unreachable frontiers (`frontier_agent.py:630-636` in `d52fddc`/`6b7cab1`/`9413511`, as recorded in `docs/research/01_robot_data_analysis.md`; `:828` in HEAD `1e58a0c`), permanent blacklisting, and `force_return` never resetting (`ros2_main.py:561` in commit `9413511`; `:737` in HEAD `1e58a0c`, `:772` in uncommitted working tree; `frontier_agent.py:453` in `d52fddc`/`6b7cab1`/`9413511`, `:642` in HEAD `1e58a0c`). Frontier wavefront vs. A* diagonal corner-cutting disagreement was proven on final maps (8/8 failing cells: 2/150 in `164745`, 6/144 in `164921`). Recovery spins bypass `locomotion.step` (`ros2_main.py:566-567` in commit `9413511`; `:801` in HEAD `1e58a0c`, `:854` in uncommitted working tree), starving SLAM of gyro priors and producing up to `106–107°` yaw divergence (`164921`). Static wander reached `0.31–0.50 m` while standing (`143528`, `144616`), matching the `0.50 m` home radius! Closed pockets falsely fired `"Room N 100% EXPLORED"` (`164745` at `7.2–19.4 s`). Logging hid recovery spins under state `IDLE` and emitted `[RETURN]`/`[RECOVERY]` terminal-only.
   - **`02_exploration_under_time_budget.md`:** Fixed `20 s` return reserve alone consumes `11%` of `180 s` (`17–33%` of `60–120 s`); `165055` reached 99% of final free area by `33.8 s` of `147.7 s` (`18.19 m` driven). Reviews `FUEL`, `TARE`, `explore_lite`, and `FIG-OP`, proposing per-frontier geodesic return-feasibility + time-front-loaded utility.
   - **`03_never_get_stuck.md`:** Compares VFH+/ND/DWA vs. CPU-heavy TEB/MPPI on pure-Python Jetson; maps Nav2 BT recoveries (`ClearCostmapAroundRobot`, `Spin`, `BackUp`, `IsStuck`, `CollisionMonitor`) against our stack; diagnoses circular `0.30 m` inflation vs. `0.22 m` body width.
   - **`04_drift_and_return_home.md`:** Quantifies scan smear (`0.1 s × 0.8 rad/s = 4.6°`, `~0.24 m` shift at `3 m`), loop-latency yaw mismatch (`50–150 ms × 0.8 rad/s = 2.3–6.9°`), and `1%` gyro scale-factor error over `1450°` rotation (`~14.5°`). Verifies ROS 2 Foxy rosdistro availability (`slam_toolbox 2.4.1-1`, `cartographer 1.0.9001-1`, `robot_localization 3.1.2-1`; no `gmapping`/`hector`). Recommends start-keyframe correlative relocalization (`Olson 2009`).
   - **`05_learning_and_models.md`:** Concludes end-to-end learning/RL/VLMs are premature before fixing geometry and rule bugs; highlights `APPL` (Xiao et al. 2021), `CMA-ES`/BO offline tuning, contextual bandits for recovery selection, `Active Neural SLAM` (`2004.05155`), `ARiADNE` (`2301.11575`), and `VLFM` (`2312.03275`).

---

## 3. Literature Comparison Table (Verified Citations, 2022–2026 + Foundations)

### Legend
- **Venue Status:** Peer-reviewed journal/conference vs. arXiv preprint.
- **Verification:** Checked via arXiv API/page, Crossref/DOI lookup, or official publisher listing during this review.

### Table A: Localization, 2D/Multimodal SLAM, and Robust Loop Closure

| # | Citation (Authors, Year, Venue) | DOI / arXiv Link | Platform & Sensors | Core Method | Key Reported Metrics / Findings | Eval. Environment | Main Limitations vs. Our Setting |
|---|---|---|---|---|---|---|---|
| 1 | **Censi (2008)**, *ICRA* — PL-ICP | [10.1109/ROBOT.2008.4543181](https://doi.org/10.1109/ROBOT.2008.4543181) | 2D wheeled, 2D LiDAR | Point-to-line metric ICP (closed-form 2D step) | Faster quadratic convergence than point-to-point ICP | Indoor 2D laser datasets | Requires decent initial guess; brittle on outlier-heavy thin legs / narrow FOV |
| 2 | **Olson (2009)**, *ICRA* — Correlative Scan Matching | [10.1109/ROBOT.2009.5152375](https://doi.org/10.1109/ROBOT.2009.5152375) | Wheeled, 2D LiDAR | Likelihood-grid brute-force / coarse-to-fine search | Robust to poor pose priors; avoids local minima | Real 2D laser indoor/outdoor | Higher compute if search window is large; basis for `core/scan_map.py` & Cartographer |
| 3 | **Grisetti et al. (2010)**, *IEEE ITS Mag.* — Graph-Based SLAM | [10.1109/MITS.2010.939925](https://doi.org/10.1109/MITS.2010.939925) | General mobile robots | Pose-graph optimization tutorial (sparse least squares) | Foundational formulation for back-end optimization | Tutorial / multi-dataset | Standard L2 objective breaks on single false loop closure |
| 4 | **Agarwal et al. (2013)**, *ICRA* — DCS | [10.1109/ICRA.2013.6630557](https://doi.org/10.1109/ICRA.2013.6630557) | Standard pose-graph benchmarks | Dynamic Covariance Scaling (closed-form M-estimator) | Suppresses outlier loop closures without switch variables | 2D/3D pose-graph benchmarks | Downweights large errors, cannot *detect* structural aliasing before proposing |
| 5 | **Steux & El Hamzaoui (2010)**, *ICARCV* — tinySLAM / BreezySLAM | [10.1109/ICARCV.2010.5707402](https://doi.org/10.1109/ICARCV.2010.5707402) | 2D wheeled, 2D LiDAR | Random-mutation hill-climbing scan-to-map | Lightweight C (<200 lines) | Indoor laser | No loop closure; 360° assumption; fails on 58° depth slice (our bench: `149.6 cm` avg) |
| 6 | **Hess et al. (2016)**, *ICRA* — Cartographer | [10.1109/ICRA.2016.7487258](https://doi.org/10.1109/ICRA.2016.7487258) | Backpack/wheeled, 2D/3D LiDAR + IMU | Submap Ceres scan matching + branch-and-bound loop closure | Real-time 2D SLAM industry reference | Museum / indoor real logs | Built for dense wide-FOV LiDAR; fails on 58° depth slice (our bench: `213.4 cm` avg) |
| 7 | **Macenski & Jambrecic (2021)**, *JOSS* — `slam_toolbox` | [10.21105/joss.02783](https://doi.org/10.21105/joss.02783) | ROS 2 mobile robots, 2D LiDAR + odom | Karto-style correlative scan matching + Ceres pose graph | Standard ROS 2 Foxy/Humble production 2D SLAM | Real large indoor buildings | Requires good odometry; **not yet run on our LIMO bags** (major gap!) |
| 8 | **Merzlyakov & Macenski (2021)**, *IROS* — Visual SLAM Comparison | [arXiv:2107.07589](https://arxiv.org/abs/2107.07589) | Pioneer wheeled, Kinect RGB-D | Benchmark: RTAB-Map, OpenVSLAM, ORB-SLAM3 | TUM Pioneer avg ATE: `28.7 / 39.2 / 172.0 cm` | Real TUM RGB-D Pioneer bags | Visual-only (no wheel odom); our `25.9 cm` uses wheel odom too (unequal input!) |
| 9 | **Vizzo et al. (2023)**, *IEEE RA-L* — KISS-ICP | [10.1109/LRA.2023.3236571](https://doi.org/10.1109/LRA.2023.3236571) | Autonomous cars/UGVs, 3D LiDAR | Point-to-point ICP + adaptive threshold + robust kernel | Minimal tuning, competitive 3D odometry | KITTI, MulRan, NCLT, etc. | 3D dense LiDAR; adaptive gate hurt our sparse 2D depth slice (`22.0->32.8 cm`) |
| 10 | **Zhang et al. (2024)**, *Meas. Sci. Technol.* — 2DLIW-SLAM | [10.1088/1361-6501/ad3ea3](https://doi.org/10.1088/1361-6501/ad3ea3) / [arXiv:2404.07644](https://arxiv.org/abs/2404.07644) | Wheeled robot, **2D LiDAR + IMU + wheel odom** | Tightly coupled line-feature front end + global feature loop closure | Claims lower error than Cartographer & robustness in degenerate scenes | Real indoor/degenerate 2D | **Closest sensor match to our LIMO!** Code availability unverified; heavier optimization |
| 11 | **Jiang et al. (2024)**, *Sensors* — TS-LCD | [10.3390/s24123702](https://doi.org/10.3390/s24123702) | Mobile robot, LiDAR + camera | Two-stage heterogeneous visual+LiDAR loop-closure detection | Handles repetitive layouts & lighting variation | Real indoor/outdoor | Uses RGB appearance for closure (ours rejected naive ORB checks) |
| 12 | **Cao et al. (2025)**, *Sensors* — DPCR-SLAM | [10.3390/s25175561](https://doi.org/10.3390/s25175561) | Indoor wheeled robot, 2D LiDAR | Dual point-cloud reg. (line features): scan->submap->regional map | Lower error & compute vs Cartographer (claimed in paper) | Real indoor mobile robot | Assumes 360° 2D LiDAR; regional-map tier absent in our stack |
| 13 | **Gupta et al. (2025/2026)**, ***IJRR* (accepted Apr 14, 2026; ext. of ICRA 2024)** — MapClosures | [10.1177/02783649261449269](https://doi.org/10.1177/02783649261449269) / [arXiv:2501.07399](https://arxiv.org/abs/2501.07399) | LiDAR SLAM benchmarks | Density-preserving BEV map descriptors + ORB + self-similarity pruning | Fast geometric loop closure with aliasing pruning; multi-map 3D support | Real 3D/2D LiDAR datasets | Not integrated; targets perceptual aliasing we observed in Scene 1 runs 29/31 |
| 14 | **Tran et al. (2026)**, *arXiv* — HP2-SLAM | [arXiv:2608.14996](https://arxiv.org/abs/2608.14996) | LiDAR SLAM | Adaptive hybrid ICP (planarity-aware point-to-plane vs point-to-point) | Handles both planar corridors and unstructured clutter | Real/benchmark LiDAR | Preprint; targets 3D LiDAR structure rather than sparse 2D leg/table returns |
| 15 | **Zheng et al. (2024/2025)**, *IEEE T-RO* — FAST-LIVO2 | [10.1109/TRO.2024.3502198](https://doi.org/10.1109/TRO.2024.3502198) | UAV/UGV/quadruped, 3D LiDAR + camera + IMU | Direct LIVO via ESIKF | Real-time SOTA accuracy (`~10.5 cm` on GrandTour per [16]) | Real aerial/ground/legged | Expensive 3D LiDAR + tight HW sync; completely different sensor class |

### Table B: Legged SLAM, Sim-to-Real Validity, and Multi-Modal Sensor Benchmarks

| # | Citation (Authors, Year, Venue) | DOI / arXiv Link | Platform & Sensors | Core Method / Contribution | Key Findings / Relevance | Eval. Environment | Implications for Our Project |
|---|---|---|---|---|---|---|---|
| 16 | **Corlito et al. (2026)**, *arXiv* — Sensor Config Matters | [arXiv:2606.19067](https://arxiv.org/abs/2606.19067) | **ANYmal-D quadruped** (GrandTour Boxi payload) | Systematic eval of visual, VI, and LIVO SLAM across shutter/IMU/stereo configs | Sensor choice & shutter/IMU tier dominate quadruped SLAM robustness | Real wild/indoor GrandTour | Highlights why our clean synthetic gyro + 60° depth slice cannot predict real quadruped SLAM |
| 17 | **Tuna et al. (2026)**, *arXiv* — GrandTour | [arXiv:2602.18164](https://arxiv.org/abs/2602.18164) | ANYmal-D quadruped, multi-LiDAR, 6×D435i, ZED2i, 8 IMUs, joints | Large-scale legged dataset (49 episodes) with Leica/RTK GT | Standard benchmark for legged perception/state estimation | Real alpine, urban, demolished | Demonstrates what real legged validation requires (contact shocks, vibration, GT) |
| 18 | **Chen & Dellaert (2022)**, *arXiv* — A1 SLAM | [arXiv:2211.14432](https://arxiv.org/abs/2211.14432) | **Unitree A1 quadruped**, onboard sensors | GTSAM factor-graph Pose-SLAM with sliding window of LiDAR odom factors | Outperforms Cartographer during aggressive quadruped motion | Real indoor runs (~5 m) | Closest real low-cost quadruped SLAM work; uses LiDAR, no autonomy/exploration |
| 19 | **Kadian et al. (2020)**, *IEEE RA-L* — Sim2Real Predictivity | [10.1109/LRA.2020.3013848](https://doi.org/10.1109/LRA.2020.3013848) | Wheeled robot (LoCoBot), RGB-D | Measures Sim-vs-Real correlation (**SRCC**) across policies | **Sim rank-order can invert in real world** if dynamics/collisions diverge | Habitat sim + real indoor | Direct methodological warning against claiming CoppeliaSim rankings hold on LIMO |
| 20 | **Wu et al. (2026)**, *arXiv* — RoboGauge | [arXiv:2602.00678](https://arxiv.org/abs/2602.00678) | Quadruped locomotion | Predictive sim-to-sim/sim-to-real transferability suite | Quantifies proprioceptive transfer across terrain difficulties | Sim + real quadruped | Shows modern sim-to-real validation requires explicit transferability metrics |
| 21 | **Mandow et al. (2007)**, *IROS* & **Yi et al. (2009)**, *IEEE T-RO* | [10.1109/IROS.2007.4399139](https://doi.org/10.1109/IROS.2007.4399139) · [10.1109/TRO.2009.2026506](https://doi.org/10.1109/TRO.2009.2026506) | Skid-steer wheeled UGVs | Experimental kinematics, slip & ICR analysis; IMU fusion | Skid-steer wheel yaw breaks badly due to lateral scrubbing & shifting ICR | Real outdoor/indoor wheeled | Directly explains LIMO Pro odometry drift (`0.78–3.44 m` in 11–25 m runs) |
| 22 | **Okawara et al. (2024, 2025)**, *arXiv* & *RAS* | [arXiv:2404.02515](https://arxiv.org/abs/2404.02515) · [arXiv:2407.08907](https://arxiv.org/abs/2407.08907) · [10.1016/j.robot.2025.104929](https://doi.org/10.1016/j.robot.2025.104929) | Skid-steer UGV, 3D LiDAR + IMU + wheels | Tightly-coupled LIO-wheel with online kinematic (2024) / neural slip calibration (2025) | Skid-steer kinematics drift with floor & load; online calibration helps | Real outdoor/tunnel | Explains why skid-steer model differs fundamentally from legged gait lookup |
| 23 | **Borenstein & Feng (1996)**, *ICRA* & *IEEE T-RA* | [10.1109/ROBOT.1996.503813](https://doi.org/10.1109/ROBOT.1996.503813) · [10.1109/70.544770](https://doi.org/10.1109/70.544770) | Differential-drive wheeled | Gyrodometry & **UMBmark** square-path calibration | Standard protocol to separate systematic vs non-systematic drift | Real indoor wheeled | Essential cheap test still **missing** for LIMO Pro (gyro scale & slip gap!) |

### Table C: Autonomous Exploration, Budget/Return Constraints, and Narrow-FOV Active SLAM

| # | Citation (Authors, Year, Venue) | DOI / arXiv Link | Platform & Sensors | Core Method | Key Findings / Relevance | Eval. Environment | Gap / Comparison vs. Ours |
|---|---|---|---|---|---|---|---|
| 24 | **Yamauchi (1997)**, *IEEE CIRA* — Frontier Exploration | [10.1109/CIRA.1997.613851](https://doi.org/10.1109/CIRA.1997.613851) | Indoor wheeled, sonar/laser | Nearest-frontier exploration | Foundational baseline used in our repo | Real indoor / sim | Stops when frontier empty; no return, no budget, no narrow-FOV handling |
| 25 | **Kulkarni et al. (2022)**, *ICRA* — GBPlanner2 | [10.1109/ICRA46639.2022.9812401](https://doi.org/10.1109/ICRA46639.2022.9812401) | **Legged (ANYmal) + aerial**, 3D LiDAR | Bifurcated local/global graph exploration + teamed subT | DARPA SubT winner; handles degraded/extreme underground terrain | Real mines/tunnels | Heavy 3D LiDAR & compute; ours targets low-cost CPU-only 2D/RGB-D |
| 26 | **Peltzer et al. (2022)**, *IROS* — FIG-OP | [10.1109/IROS47612.2022.9981271](https://doi.org/10.1109/IROS47612.2022.9981271) · [arXiv:2203.06316](https://arxiv.org/abs/2203.06316) (pp. 8754–8761) | SubT ground robots | Fixed-time-budget exploration as orienteering problem; front-loaded `F(a)*IG` | Fastest to 95% coverage in subway (`12.07` vs `14.64 min` greedy); maze similar | Simulated maze/subway | **No hard return-to-start constraint** in objective; uses GLS solver |
| 27 | **Placed et al. (2023)**, *IEEE T-RO* — Active SLAM Survey | [10.1109/TRO.2023.3248510](https://doi.org/10.1109/TRO.2023.3248510) | Survey | Unified taxonomy of Active SLAM (entropy, D-opt, belief space) | Frames trade-off between exploration speed & localization uncertainty | Survey | Highlights our gap: we decouple SLAM from frontier choice (passive, not active) |
| 28 | **Deshpande et al. (2023)**, *ICRA* — Lighthouses / SAE | [arXiv:2306.10463](https://arxiv.org/abs/2306.10463) | **Low-compute, narrow-FOV** consumer robot | Panoramic "lighthouses" + global pose-graph stabilization | Directly addresses narrow-FOV drift & loop-closure scarcity on low compute | Indoor consumer robotics | **Closest conceptual neighbor to our sim stack!** We lack active lighthouse revisits |
| 29 | **Li et al. (2023)**, *arXiv* — CCRL | [arXiv:2302.13025](https://arxiv.org/abs/2302.13025) | 2D mobile robot, 2D LiDAR | Cumulative curriculum DRL in lightweight grid sim (narrow corridors) | Addresses narrow-corridor trapping in 2D occupancy exploration | 2D grid sim + real | Learned policy; lacks safety veto & hardware low-obstacle fusion |
| 30 | **Zhang et al. (2024)**, *arXiv* — OTO Planner | [arXiv:2406.07294](https://arxiv.org/abs/2406.07294) | Mobile robot exploration | Enclosed sub-region detection ("Only Travelling Once") | Cuts redundant backtracking & compute | Sim/real | Same intuition as our room-sweep heuristic, more principled |
| 31 | **Maheshwari et al. (2025)**, *arXiv* — Region-Based SAE | [arXiv:2504.10416](https://arxiv.org/abs/2504.10416) | Consumer mobile robot (Amazon Lab126) | Scalable region-partitioned SLAM-aware exploration | Stabilizes map segments incrementally under constrained sensors | Large indoor homes | Directly challenges our room-label drift issue (`18` events for `8` rooms at baseline) |
| 32 | **Zhang et al. (2025)**, *arXiv* — Stepwise & Consistent Motions | [arXiv:2503.17005](https://arxiv.org/abs/2503.17005) | Indoor wheeled, 2D LiDAR | Straight segments + in-place junction turns + waypoint retracing | Decoupled motion cuts scan-matching drift & secures loop closures | Real indoor 2D LiDAR | Matches our turn-in-place & smear findings; we lack deliberate closure retracing |
| 33 | **Liao et al. (2026)**, *arXiv* — FARE | [arXiv:2601.14681](https://arxiv.org/abs/2601.14681) | Wheeled robot, 3D LiDAR + LLM + RL | Fast-slow agentic exploration (LLM topological graph + RL local) | Large-scale real buildings (`200×130 m`), high-speed (up to 2 m/s) | Gazebo + large real building | Requires 3D LiDAR, GPU/LLM; completely incomparable speed/compute class to ours |
| 34 | **Er et al. (2026)**, ***IROS 2026* (accepted)** — Energy-Aware UAV-UGV | [arXiv:2603.22507](https://arxiv.org/abs/2603.22507) | UAV-UGV team | Coupled orienteering maximizing IG under rendezvous/return deadline | Directly models hard return-time feasibility per tour via density-aware layered PRM | Sim + real-world experiments | Multi-robot; single-robot specialization matches our open O3 design |
| 34b | **Wang et al. (2025)**, *arXiv* — DART | [arXiv:2503.12782](https://arxiv.org/abs/2503.12782) | Mobile robot exploration | Dual-level topological graph + convex-region prioritization + APF | Cuts redundant travel & boosts robustness in unknown indoor/large maps | Sim/unknown envs | More structured global graph than our room-blob frontier heuristic |
| 34c | **Yin et al. (2025)**, *arXiv* — PUL-SLAM | [arXiv:2511.04180](https://arxiv.org/abs/2511.04180) | Mobile robot, 2D LiDAR | Path-uncertainty co-optimization DRL + lightweight stagnation detection | Authors claim up to −65% time / −42% path vs frontier/RRT; clean stop on stagnation | Sim + real robot | Directly addresses stagnation/looping (`P1/P9`); uses DRL unlike our CPU-only heuristics |

### Table D: Multi-Modal 2D LiDAR + Depth Fusion, Costmaps, Local Planning, and Scene Memory

| # | Citation (Authors, Year, Venue) | DOI / arXiv Link | Platform & Sensors | Core Method | Key Findings / Relevance | Eval. Environment | Gap / Comparison vs. Ours |
|---|---|---|---|---|---|---|---|
| 35 | **Elfes (1989)**, *Computer* — Occupancy Grids | [10.1109/2.30720](https://doi.org/10.1109/2.30720) | Mobile robot, sonar | Log-odds probabilistic occupancy grid | Foundational map representation | Indoor | Static-world assumption; blind-spot stale marks need separate TTL |
| 36 | **Lu et al. (2014)**, *IROS* — Layered Costmaps | [10.1109/IROS.2014.6942636](https://doi.org/10.1109/IROS.2014.6942636) | ROS mobile robots | Static, obstacle, inflation layers with master merge | Industry standard (Nav2); basis for our `CameraLayer` + graded cost | Real indoor | Shared single-grid requirement violated before our `6c723b9` fix |
| 37 | **Fox et al. (1997)**, *IEEE RAM* · **Ulrich & Borenstein (1998)**, *ICRA* · **Minguez & Montano (2004)**, *IEEE T-RA* | [10.1109/100.580977](https://doi.org/10.1109/100.580977) · [10.1109/ROBOT.1998.677362](https://doi.org/10.1109/ROBOT.1998.677362) · [10.1109/TRA.2003.820849](https://doi.org/10.1109/TRA.2003.820849) | Wheeled mobile robots | DWA / VFH+ / Nearness Diagram reactive avoidance | Low-CPU local collision avoidance; ND targets narrow troublesome gaps | Real indoor | Classic foundations; our uncommitted `local_motion.py` replaces ad-hoc rules with SE(2) search |
| 38 | **Hughes et al. (2022)**, *RSS* — Hydra | [10.15607/RSS.2022.XVIII.050](https://doi.org/10.15607/RSS.2022.XVIII.050) | Ground/legged, RGB-D/LiDAR | Real-time 3D Dynamic Scene Graph (places, rooms, objects) + loop closure | Gold standard for robotic spatial knowledge graphs | Real multi-room indoor | Far stronger than our placeholder blob-label knowledge graph (F28/F29) |
| 39 | **Xu et al. (2024)**, *arXiv* — MakeWay | [arXiv:2408.17034](https://arxiv.org/abs/2408.17034) | Indoor robot, LiDAR | Object-aware costmaps for proactive indoor navigation | Avoids over-inflating doorways/objects in tight layouts | Sim/real indoor | Directly targets our O1 doorway closure failure |
| 40 | **Xu et al. (2025)**, *arXiv* — LV-DOT | [arXiv:2502.20607](https://arxiv.org/abs/2502.20607) | Lightweight UAV, LiDAR + RGB-D | Real-time LiDAR-visual dynamic obstacle detection & Kalman tracking | Distinguishes moving vs static obstacles on Jetson/NUC | Datasets + real drone | Addresses our O6 moving-person gap (TTL/waiting alone is reactive) |
| 41 | **Lei et al. (2025)**, *arXiv* — RoboMemory | [arXiv:2508.01415](https://arxiv.org/abs/2508.01415) | Embodied robots | Brain-inspired multi-memory + dynamic spatial KG | Long-horizon interactive learning | Embodied tasks | Conceptual inspiration for supervisor memory; much larger scope |
| 41b | **Rasheed & Kabtoul (2026)**, *arXiv* — eMEM | [arXiv:2606.03374](https://arxiv.org/abs/2606.03374) | Embodied agents (ProcTHOR-10K) | Hybrid spatio-temporal memory graph (`SQLite` + `hnswlib` + `R-tree`) + consolidation | Simultaneous meaning/space/time retrieval + `eMEM-Bench v1` | Embodied sim (LLM tools) | Far richer than our flat JSON episodic/KG store; targets LLM-agent recall |
| 42 | **Pushparaju et al. (2026)**, *arXiv* — Bootstrap Perception | [arXiv:2603.28890](https://arxiv.org/abs/2603.28890) | **Indoor wheeled (Jetson Orin Nano), 2D LiDAR + ToF depth** | **Failure-aware hierarchy**: 2D LiDAR anchor + valid depth + distilled mono-depth fill | Reflective/glossy surfaces lose up to **78%** ToF pixels; +55–110% obstacle coverage; 218 FPS Orin Nano | Real corridor/pedestrian + sim | **Closest real-world perception match to our LIMO!** Directly explains glossy-tile failures; uses distilled neural depth fill we lack |
| 43 | **Zheng et al. (2026)**, *arXiv* — SCAN-Planner | [arXiv:2606.19555](https://arxiv.org/abs/2606.19555) | Quadruped, 3D sliding map | Yaw-aware twin-cylinder footprint for local planning | Shows isotropic circular inflation breaks narrow spaces | Real quadruped | Validates replacing circular 0.30 m inflation with exact rectangle (`local_motion.py`) |
| 44 | **Gu et al. (2026)**, *arXiv* — Local-Minimum Escaper (LME) | [arXiv:2609.38928](https://arxiv.org/abs/2609.38928) | Diff-drive + quadruped, unknown env | Programmatic hierarchical subgoal generation to escape local minima | Training-free, planner-independent heuristic escape vs DRL | Sim + real (wheeled & legged) | Closely parallels our `LOOK_AND_GO` + `local_motion.py` escape manoeuvres |

### Table E: Evaluation Standards & Middleware

| # | Citation (Authors, Year, Venue) | DOI / arXiv Link | Contribution | Relevance |
|---|---|---|---|---|
| 45 | **Kümmerle et al. (2009)**, *Autonomous Robots* | [10.1007/s10514-009-9155-6](https://doi.org/10.1007/s10514-009-9155-6) | Relative pose error (RPE) metric without external GT map | Core SLAM accuracy evaluation standard |
| 46 | **Sturm et al. (2012)**, *IROS* | [10.1109/IROS.2012.6385773](https://doi.org/10.1109/IROS.2012.6385773) | TUM RGB-D benchmark & ATE/RPE | Used directly in our `evaluation/tum_pioneer.py` |
| 47 | **Macenski et al. (2022)**, *Science Robotics* | [10.1126/scirobotics.abm6074](https://doi.org/10.1126/scirobotics.abm6074) | ROS 2 architecture & DDS | Context for our Jetson Foxy control-loop latency |

---

## 4. Closest Existing Work & Research Gaps

### 4.1 Closest Papers by Subsystem (Not One Single Competitor)
No single published paper matches *all* axes of this system simultaneously (budget CPU-only, no GPU, 2D/sliced-depth SLAM + low-obstacle fusion + doorway/tight-space exploration + hard time-budget return-to-start + zero-touch safety + interpretable multi-agent bus). Instead, five clusters surround it:

1. **Narrow-FOV, low-compute autonomous mapping:** **Deshpande et al. (2023, *Lighthouses*, `arXiv:2306.10463`)** and **Maheshwari et al. (2025, *Region-Based SAE*, `arXiv:2504.10416`)**. Both recognize that low-compute consumer robots with narrow FOVs suffer catastrophic drift unless exploration *actively* stabilizes pose graphs via revisited landmarks or region partitioning. Our system lacks active stabilization — it relies on a passive **2-DOF translation-only fixed-yaw DCS-IRLS pose graph** (`core/slam.py:497-541`) and opportunistic revisits.
2. **Same sensor stack on wheeled hardware (2D LiDAR + IMU + wheel odom):** **Zhang et al. (2024, *2DLIW-SLAM*, `10.1088/1361-6501/ad3ea3`)**, **Cao et al. (2025, *DPCR-SLAM*, `10.3390/s25175561`)**, and **Macenski & Jambrecic (2021, *`slam_toolbox`*)**. Crucially, **we have not yet benchmarked `slam_toolbox` or Cartographer on our real LIMO bags** — a glaring omission a reviewer will demand.
3. **2D LiDAR + depth camera low-obstacle fusion under hardware failure:** **Pushparaju et al. (2026, *Bootstrap Perception*, `arXiv:2603.28890`)** is the single closest real-world perception match to our LIMO Pro. It explicitly studies reflective/glossy indoor floor depth loss (up to 78% missing ToF pixels) on Jetson Orin Nano and uses a conservative 2D-LiDAR-anchor hierarchy — the exact failure mode that ruined `limo_20261216_170020`, Dec 18 runs (`rejected` fits `0.201–0.236 m`), and `limo_20261221_111233` (`0.246 m / +4.7 deg`).
4. **Tight-space footprint, topological exploration & escape planning:** **SCAN-Planner (`arXiv:2606.19555`)**, **MakeWay (`arXiv:2408.17034`)**, **DART (`arXiv:2503.12782`)**, **PUL-SLAM (`arXiv:2511.04180`)**, and **Local-Minimum Escaper (`arXiv:2609.38928`)** directly address isotropic inflation closing doorways, redundant backtracking, stagnation detection, and heuristic trap escape.
5. **Time-budgeted exploration & return:** **FIG-OP (`IROS 2022`, pp. 8754–8761, `10.1109/IROS47612.2022.9981271`, `arXiv:2203.06316`)** and **Er et al. (`IROS 2026`, `arXiv:2603.22507`)** formalize time/energy-budgeted orienteering and rendezvous deadlines. Note also **Stepwise & Consistent Motions (`arXiv:2503.17005`)**, which mirrors our finding that continuous small turns smear 2D scans and degrade localization.

### 4.2 Gap Matrix: What Literature Leaves Unaddressed vs. What We Actually Built

| Research Gap Identified in 2022–2026 Literature | Status in Published Work | Status in Our Repository | Gap Closed? |
|---|---|---|---|
| **G1. Exploration with a *hard single-robot return-to-start time budget* on slow budget UGVs** | FIG-OP has no hard return constraint; Er et al. (2026, *IROS 2026*) is UAV-UGV; FUEL/TARE ignore return; `explore_lite` returns only after completion; GBPlanner2 uses 3D LiDAR | Implemented heuristic straight-line reserve (`20 + d/(0.6·v_max)`); **fails on tight runs (early exit) & long paths (misses deadline in 5/6 Dec 18–21 runs, 4/5 Dec 18 runs!)** | **Partially (heuristic only; O3 open)** |
| **G2. Blind-rear (220°) 2D LiDAR + glossy-floor-vulnerable depth camera on CPU-only Jetson** | Most 2D SLAM/exploration assumes 360° LiDAR; Bootstrap Perception (`2603.28890`) uses GPU/TensorRT distilled mono-depth fill; **no standard CPU-only geometry+reliability benchmark** | Built separate `CameraLayer` (un-erasable by LiDAR) + mount-bounded floor fit + turn-smear skip + TTL. Exposed **glossy-tile plane drift bug** in real data | **Partially (strong failure data; lacks dynamic tracking / robust plane fitting)** |
| **G3. Quantitative failure analysis of 360°-assumed 2D SLAM on narrow (58°–60°) depth slices** | Rarely isolated on *identical* recorded inputs; papers usually compare full visual SLAM (ORB-SLAM3/RTAB-Map) instead of feeding depth slices to Cartographer/BreezySLAM | Replayed *identical* recordings through Odometry, BreezySLAM (11 settings), Cartographer (8 settings), and ours. Demonstrated catastrophic Cartographer (`213.4 cm`) / BreezySLAM (`149.6 cm`) failure | **Yes (strongest empirical result in repo, albeit sim recordings!)** |
| **G4. Unification of frontier reachability, local safety veto, and exact rectangular escape in tight starts (<0.4 m to wall, 65–75 cm doors)** | Papers separate global exploration (frontier) from local planning (Nav2/SCAN-Planner); few document the *interaction deadlock* between safety vetoes, frontier blacklists, and circular inflation | Diagnosed all 3 failure modes empirically on real LIMO logs; added graded cost (`6c723b9`), and prototyped exact SE(2) `local_motion.py` (uncommitted) | **In progress (diagnosis strong; fix not yet validated on robot)** |
| **G5. Relocalized "home verification" without fiducials on low-cost 2D LiDAR** | Most planners declare "home" using estimated pose or use AprilTags/docking beacons; `slam_toolbox` has "Start By Dock" | Still uses drifting SLAM pose (`<= 0.5 m` radius); owner measured `~1 m` error on `163003` while robot claimed `0.455 m`! | **No (O2 open)** |
| **G6. Real-world cross-platform validity (legged sim vs wheeled robot)** | Sim2Real Predictivity (`Kadian 2020`) and `RoboGauge` (`2026`) measure *same-morphology* sim-to-real; **cross-morphology transfer is invalid without explicit abstraction validation** | Repo runs CoppeliaSim quadruped & real LIMO wheeled robot under different sensor suites with no paired real-quadruped or CoppeliaSim-LIMO baseline | **No (major methodological gap)** |
| **G7. Reproducible, zero-GT-leak evaluation of pure-Python CPU-only multi-agent stacks** | High-profile papers often lack replay determinism or leak GT start poses/oracle checks | Built `audit.py`, exact deterministic `slam_replay.py` (0.01 cm match), `noise_stage.py`, `evaluation/limo_sim.py`. Hurt by `uncommitted_changes: true` | **Mostly (harness is strong; needs clean commits + multi-seed runs)** |

---

## 5. Defensible Novelty & Contribution Statements

### Claims That Are **NOT** Defensible (Do Not Put in a Paper)
- *"Our SLAM outperforms Cartographer / BreezySLAM / RTAB-Map / ORB-SLAM3."* -> **False / unfair.** Cartographer & BreezySLAM were built for 360° LiDAR and tested on our 58° depth-camera slice; TUM Pioneer comparisons gave our method wheel odometry while RTAB-Map/OpenVSLAM/ORB-SLAM3 were vision-only.
- *"Our system transfers seamlessly from simulated quadruped to real wheeled robot."* -> **Unproven and scientifically invalid** (different morphology, sensors, FOV, kinematics, turning shortcut, middleware).
- *"Our system passes through the damaged building in Scene 2 and returns to start in final simulation runs."* -> **Factually refuted by K1 and K5.**
- *"Multi-agent publish/subscribe architecture is a novel algorithmic contribution."* -> **Engineering pattern** (standard ROS/actor pub-sub in one Python thread), not research novelty.
- *"Our knowledge graph / scene understanding performs semantic room-and-object mapping."* -> **Unintegrated / placeholder.** Object labels are blob-size heuristics (`"chair"`), and VideoMamba sits in a separate repo.

### Defensible Contribution Statements (Grounded in Current Evidence)
1. **Empirical characterization of narrow-FOV (`58°` scanned / `60°` camera) depth-sliced 2D SLAM vs. 360° LiDAR SLAM baselines (Strongest Ready Contribution — *with explicit caveats*):**  
   Using deterministic offline replay on identical sensor recordings, we demonstrate that widely deployed 2D LiDAR SLAM systems (BreezySLAM tuned over 11 configs, no loop closure/lateral odom: `149.6 cm` avg; Cartographer ROS 2 Humble Docker tuned over 8 configs, no IMU: `213.4 cm` avg) fail catastrophically when fed a narrow `58°` sliced depth scan (290 bins, ~210 points), whereas point-to-line scan-to-submap ICP with odometry gating, degeneracy filtering, and **2-DOF translation-only fixed-yaw DCS-IRLS loop closure** (`core/slam.py:497-541`) achieves `11.7–12.3 cm` on those same recordings (`14.8–28.8 cm` on final full-length runs). **Essential caveats that must accompany this claim:** (i) in Scene 1 (`run 34`), stand-still gyro calibration was **off** (`gyro_calibration_s = 0`), so dead reckoning drifted `44.6°` (`291.4 cm`) and our win depended critically on the **Manhattan prior** (`manhattan_gain = 0.1`; removing it explodes ATE to `295.6 cm`, worse than dead reckoning!); (ii) in Scene 2 (`run 19`), `manhattan_gain = 0.0` and `gyro_calibration_s = 62.0 s`, so dead reckoning was already `15.7 cm` and ours gave `12.3 cm` (`-22%`, exploding to `178.0 cm` without stand-still gyro calibration).
2. **Real-world failure taxonomy for low-cost, blind-rear 2D LiDAR + RGB-D indoor exploration (Strong Contribution once clean robot runs complete):**  
   Through **23 recorded `bag=True` hardware runs** on an AgileX LIMO Pro (ROS 2 Foxy, CPU-only Jetson, 220° LiDAR + Orbbec DaBai), we isolate and quantify five coupled real-world failure mechanisms rarely reported together in simulation-heavy literature: (a) glossy-tile floor-plane corruption (`0.201–0.246 m`, `rms 9–11 mm` vs. the `rms <= 4.0 mm` cluster at `0.176–0.183 m`, `-1.4..-2.1 deg` — 7 of the 23 `bag=True` runs on disk plus 3 additional Dec 16–17 fits cited in `config/scenes/limo.json`'s `camera_note`) injecting persistent phantom obstacles; (b) doorway closure from isotropic inflation + dual-layer wall thickening; (c) frontier-vs-planner diagonal corner-cutting disagreement (`GeoDist` finite vs. A* unreachable, proven on 8/8 final-map failing cells); (d) recovery-spin SLAM desynchronization (up to `106–107°` yaw divergence when `LocomotionAgent.step` is bypassed at `ros2_main.py:566-567` in commit `9413511` recorded in `docs/research/01_robot_data_analysis.md`; `:801` in HEAD `1e58a0c`, `:854` in uncommitted working tree); and (e) control-loop overrun phase lag (`p95 39.3–306.9 ms` across Dec 16–21 vs. `50 ms` tick), plus the **`numba` cold-start compilation penalty (~1 min after code updates on robot)**.
3. **Diagnostic & reproducible evaluation harness (Supporting Contribution):**  
   An open-source measurement pipeline enforcing ground-truth isolation (`audit.py`), bit-accurate offline SLAM replay (`0.01 cm` live-vs-replay agreement), seeded fault injection (`noise_stage.py`), and multi-run hardware telemetry (`bag/`, `snapshots/`, `summary.json`, per-agent `p95` timing).
4. **Potential Future Novelty (Only *after* completing uncommitted WIP + new experiments):**  
   - **Unified exact-rectangle SE(2) close-quarters escape (`local_motion.py`) + visibility-driven coverage (`coverage_agent.py`) + point-voting scan-to-map (`scan_map.py`)** under hard return-to-start time budgets (`O3`) and start-scan home relocalization (`O2`), evaluated across fixed S1–S6 real-robot scenarios with `n >= 3` repeats and tape/AprilTag ground truth.

---

## 6. Critical Analysis: Legged-Robot Simulation vs. Wheeled-Robot Real World

This is the **single most serious methodological flaw** in the current project framing. Simulation uses a **quadruped**; real-world testing uses a **skid-steer wheeled robot**. They are **not equivalent platforms**, and conflating them violates basic robotics validity standards (cf. Kadian et al., 2020; Corlito et al., 2026; Okawara et al., 2024/2025).

### Detailed Technical Comparison of the Two Platforms

| Dimension | CoppeliaSim Quadruped (`main_agentic.py`) | Real AgileX LIMO Pro (`ros2_main.py`) | Scientific Consequence of Mismatch |
|---|---|---|---|
| **Locomotion & Contact Dynamics** | Intermittent diagonal trot over 6 joints; foot scuffing, body sway/surge (18% backward samples before `LEG_LIFT=0.05`); speed `~0.06–0.09 m/s` | Continuous 4-wheel differential/skid-steer contact; lateral wheel scrubbing during turns; shifting instantaneous centre of rotation (ICR); speed capped at `0.15 m/s` | Odometry error distributions are completely different: legged error is stride/gait-dependent (lateral sway + floor friction scale `0.701`), whereas skid-steer error explodes during *in-place turns* (`Mandow 2007`, `Yi 2009`). |
| **Turning Execution** | **Direct orientation overwrite (`setObjectOrientation`, 0.06 rad/step)** — zero slip, zero inertia, zero angular-rate overshoot | Real `/cmd_vel` torques against floor friction; motor lag; turn vetoes (`turns_edged_clear` up to `3691`!) | **Fatal sim-to-real gap.** Turning is precisely where LIMO Pro fails (scan smear, heading drift, rocking, safety stops), and turning dynamics are *completely bypassed* in CoppeliaSim! |
| **Primary Sensor Geometry & FOV** | Forward **60°** depth slice (2D projection of 4–20 cm band, ~356–629 pts, up to 6.6 m) | **220°** YDLIDAR T-mini Pro (−110° to +110°, 247 beams, 10 Hz, blind 140° rear) + **Orbbec DaBai** depth camera | Scan geometry flips completely: sim has severe narrow-FOV aliasing & degenerate open-floor views (only 26% ICP acceptance); real robot sees wide walls **plus** thin chair legs/tabletops/glass/glossy floors and has a *140° blind rear* causing sweep collisions during spin-in-place. |
| **Inertial Sensing & Noise** | Idealized synthetic gyro (fixed bias ±0.05°/s, Gaussian noise 0.10°/s, `random.Random(0)`), **no scale factor error, no vibration spikes, no temp drift** | Real HI226 MEMS IMU (100 Hz) with unmeasured scale-factor error (1% × 1450° = `14.5°` yaw error!), temperature drift, and wheel/chassis shock | Ablation showed residual gyro bias of `0.03°/s` causes `100.5 cm` ATE in Scene 2! Uncalibrated gyro scale error on real hardware cannot be studied in this sim. |
| **Depth Artifacts** | Clean synthetic depth (no multipath, no glossy reflection, no missing IR pixels, no motion blur) | Real Orbbec DaBai IR/stereo depth: **glossy tile floor-plane drift** (`0.201–0.246 m`), dropouts, turn smear | Simulated depth **cannot** expose the single biggest perception failure observed on the real robot (`limo_20261216_170020`, `limo_20261221_111233`). |
| **Footprint & Clearance** | Small low body (~7 cm tall; walks *under* tabletops!) | Taller rigid box (`322 × 220 mm`, ~25 cm tall; spin radius `0.195 m`); **cannot** pass under low overhangs/chairs | Clearance, inflation, and obstacle-height band (`4–20 cm` vs `4–40 cm`) transfer neither numerically nor geometrically. |
| **Middleware & Real-Time Timing** | Stepped synchronous CoppeliaSim ZMQ loop (virtual clock advances *only* after Python finishes! So `140–160 ms` steps cause **zero phase lag**!) | Asynchronous wall-clock ROS 2 Foxy DDS on Jetson CPU: `p95 = 39.3–306.9 ms` (post-O5 `39.3–52.6 ms`, pre-O5 up to `306.9 ms`) causes **skipped scans, stale yaw pairing, and 0.1 s sweep smear** (`2.3–6.9°` error at 0.8 rad/s!) | **Hidden killer gap:** Stepped simulation completely masks real-time latency bugs that corrupt SLAM & control on the real robot. |
| **Environment & Ground Truth** | Static furniture/rubble, exact mesh GT, drop-off edge (Scene 2) | Live lab with glossy tiles, chairs, tables, narrow doors (65/75/95 cm), walking people, **no GT** | Real-world dynamic obstacles and optical artifacts do not exist in Scene 1/2. |

### What This Trade-Off Means for Scientific Claims
- **What transfers conceptually:** High-level software modularity (message bus), log-odds grid mapping, DCS pose-graph concepts, standoff-viewpoint frontier logic, and offline evaluation principles (`audit.py`, replay).
- **What does NOT transfer:** Numerical ATE/F1/coverage claims, odometry/gyro calibration parameters, ICP acceptance rates, narrow-gap clearance margins, stall/recovery statistics, and real-time latency behavior.
- **How a paper must handle this:** **Never present CoppeliaSim quadruped results and LIMO Pro wheeled results as "simulation vs. real validation of the same robot."** Either:
  1. **Option A (Recommended, fastest):** Separate the paper cleanly into (i) a **simulation study** of narrow-FOV depth-sliced SLAM & exploration (plus a matching **real-world narrow-FOV dataset**, e.g., TUM Pioneer + sliced LIMO bags!) and (ii) a **wheeled real-robot deployment study** paired with its own **matching wheeled simulator** (`evaluation/limo_sim.py` upgraded with realistic noise/latency, or Gazebo + LIMO URDF). Treat the quadruped sim strictly as an *earlier/auxiliary exploration platform* or omit it from the hardware-validation claims.
  2. **Option B (Harder):** Add real **quadruped** hardware data (e.g., Unitree Go2 / A1, or benchmark publicly on **GrandTour** `arXiv:2602.18164` RGB-D slices + legged kinematics).

---

## 7. Analysis of Existing Simulation Benchmarks vs. Real-World Results

### 7.1 CoppeliaSim Quadruped Benchmarks (Verified from `runs/*/metrics.json` & `truth_eval.json`)

| Run / Experiment | Code State | Length / Dist | ATE RMSE | Max Err | Map P / R / F1 (15 cm) | Free Floor | Stuck / Collisions |
|---|---|---|---|---|---|---|---|
| Baseline (`20261024_210638`) | `baseline-code-run1` | 1800 s / 157.9 m | 31.0 cm | 63.1 cm | 73.4 / 83.0 / 77.9% | 88.3% | 4 / *not measured* |
| Scene 1 Best (`20261113_232046`, run 34) | `best-sim-v3` (non-repro¹) | 1800 s / 156.9 m | **11.7 cm** | 24.5 cm | 99.7 / 92.4 / **95.9%** | 94.6% | 0 / *not measured* |
| Scene 1 Final (`20261115_001709`) | `402227a` + **uncommitted** | 1800 s / 156.1 m | **14.8 cm** | 33.7 cm | 93.1 / 84.9 / **88.8%** | 94.2% | 1 / **0** |
| Scene 1 Nearest-Frontier (`20261115_041713`) | nearest baseline | 1800 s / 72.6 m | 17.5 cm | 36.8 cm | 92.4 / 85.9 / 89.1% | 84.9% | **18** / 0 |
| Scene 2 Best 12 min (`20261114_171629`, run 19) | `final-multi-env-v1` | 720 s / 38.5 m | **12.3 cm** | 21.3 cm | 95.8 / 38.8 / 55.2% | 59.0% | 1 / 0 |
| Scene 2 Final (`20261115_022940`) | `cd3205e` + **uncommitted** | 2400 s / 134.7 m | **28.8 cm** | 61.0 cm | 67.7 / 66.4 / **67.1%** | 85.8% | 5 / **0** (K1: no crossing!) |
| Scene 2 Nearest-Frontier (`20261115_032432`) | nearest baseline | 2400 s / 83.4 m | 36.2 cm | 73.4 cm | 62.6 / 44.7 / 52.1% | 72.4% | 7 / 0 |

¹ `FINAL_scene1.md` and `KNOWN_ISSUES.md` document that Scene 1 live runs vary wildly across 5 full runs (`16.5, 17.9, 27.1, 30.7, 49.1 cm` ATE; 3 full missions: `27.9 ± 15.1 cm` ATE, F1 `84.0 ± 10.5%`), driven by rare false loop closures under perceptual aliasing.

### 7.2 Identical-Input Offline Benchmarks (Verified from `docs/results/benchmarks_*.md`)

| Benchmark | Method | Scene 1 (run 34) | Scene 2 (run 19) | Avg / Notes |
|---|---|---|---|---|
| **Same-data SLAM** (`benchmarks_slam_baselines.md`, `benchmarks_cartographer.md`) | Odometry + gyro only | 291.4 cm | 15.7 cm | 153.6 cm |
| | BreezySLAM (default / best of 11) | 1791.9 / 189.7 cm | 568.4 / 109.5 cm | 1180.2 / 149.6 cm |
| | Cartographer (default / best of 8) | 585.8 / 341.5 cm | 216.5 / **85.2 cm** | 401.2 / **213.4 cm** |
| | **Ours (replay = live)** | **11.7 cm** | **12.3 cm** | **12.0 cm** |
| **Ablation** (`benchmarks_ablation_robustness.md`, Scene 1 = 1 replay; Scene 2 = 3-seed mean) | Full system | 11.7 cm (submap 8) | 11.0 cm (submap 16) | Note: submap 8 gave **8.3 cm** in Scene 2! |
| | No loop closure | 25.9 cm | 12.4 cm | Large gain in Scene 1, modest in Scene 2 |
| | Plain L2 (no DCS) | 27.3 cm | **9.3 cm** | Mixed evidence on DCS for Scene 2 |
| | Scan-to-scan (no submap) | 131.8 cm | 29.0 cm | **Largest single SLAM gain** |
| | Point-to-point ICP | 291.4 cm (= odom) | 15.9 cm (= odom) | Never passes odom gate |
| | No Manhattan prior | 295.6 cm | n/a (`manhattan_gain = 0.0`) | Huge Scene 1 dependence (hurts TUM & rescue!) |
| | No gyro calibration | n/a (`gyro_cal = 0 s`) | **178.0 cm** | Critical when heading prior is off |
| **Noise robustness** (Scene 2, 3 seeds) | Residual gyro bias 0.01 / 0.03 °/s | — | 29.9 / **100.5 cm** | Straight pass-through! Main sim-to-real risk |
| | Depth noise 3 cm / 50% dropout | — | 11.1 / 9.7 cm | Robust to geometric depth noise & dropout |
| **TUM RGB-D Pioneer** (`benchmarks_tum_pioneer.md`, 4 real bags) | ORB-SLAM3 / OpenVSLAM / RTAB-Map (RGB-D only, [8]) | — | — | Avg: `172.0 / 39.2 / 28.7 cm` |
| | **Wheel odometry only** | — | — | Avg: **`28.7 cm`** (`16.3, 19.0, 58.5, 21.0`) |
| | **Ours (Scene 1 / Scene 2 profile, depth + wheel odom)** | — | — | Avg: `40.5 / 25.9 cm` (`15.2, 22.9, 38.3, 27.3`) |

**Sharp reviewer critique on `benchmarks_ablation_robustness.md`:** On Scene 2 `run 19`, **plain L2 pose graph (`9.3 cm`)** and **submap 8 (`8.3 cm`)** both beat the adopted DCS + submap 16 (`11.0 cm`). Notice also that `robust_pgo_closure()` (`core/slam.py:497-541`) solves only **2-DOF translations (`kf.x, kf.y`) with fixed yaw**, meaning loop closures can *never* correct accumulated heading error from gyro bias/scale drift — explaining why residual gyro bias of `0.03°/s` passes straight through to `100.5 cm` ATE (`98.0 cm` dead reckoning)! Moreover, **on real TUM Kinect data**, our Scene-2 profile (`25.9 cm`) improves on Pioneer wheel odometry (`28.7 cm`) by only **2.8 cm** (and *loses* on `slam` and `slam3`). This proves the ICP front end is heavily tuned to clean synthetic geometry.

### 7.3 Real-World AgileX LIMO Pro Runs — All 23 `bag=True` Hardware Runs (Dec 16–21, 2026)

Out of **130 `runs/limo_*` folders on disk** (**126 with `summary.json`**, 4 incomplete without `summary.json`: `limo_20261211_164529`, `limo_20261212_000722`, `limo_20261218_165632`, `limo_20261221_130422`), exactly **23** are recorded real-hardware runs with `bag/` present (`rosbag2`). All `odom_d` values below are **start-frame odometry displacement** computed from `trajectory.csv` (`odom_x_m, odom_y_m`), *not* raw `final_odometry` norm (per `01_robot_data_analysis.md`, `final_odometry` is raw and unzeroed). `dyaw` is wrapped `(est_yaw - odom_yaw)` delta from start to end (`deg`). No external ground truth exists except the owner's tape eyeball on `163003` (`~1 m`).

| Run ID | Commit | Dur (s) | Drv (m) | Free (m²) | Vis (m²) | Stall (s) | p50 / p95 (ms) | Ov% | Stops | Esc / Rec | LC | Home? (est / odom m) | `dyaw` (°) | Floor Fit (`h` m / `p`° / `rms` mm / status) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `160340` (Dec 16) | `d52fddc` | 180.0 | 9.13 | 42.0 | 6.8 | 99.0 | 31.9 / 106.9 | 50% | 889 | – / 8 | 1 | False (0.74 / 1.36) | −29 | 0.179 / −1.7 / 2.4 (`acc`) |
| `163003` (Dec 16) | `6b7cab1+` | 111.3 | 11.57 | 62.9 | 7.9 | 12.0 | 56.3 / 153.0 | 78% | 51 | – / 0 | 3 | True (0.46 / 2.16; eye ~1) | −30 | 0.183 / −1.7 / 4.1 (`acc`) |
| `164048` (Dec 16) | `6b7cab1+` | 166.1 | 18.69 | 83.7 | 12.0 | 9.7 | 51.6 / 206.1 | 75% | 62 | – / 0 | 1 | True (0.47 / 0.78) | −9 | 0.189 / −0.7 / 6.9 (`acc`) |
| `164553` (Dec 16, wall) | `6b7cab1+` | 57.3 | 1.99 | 23.2 | 1.2 | 46.2 | 27.9 / 90.1 | 32% | 11 | – / 3 | 0 | True (0.47 / 0.61) | +1 | 0.193 / +0.7 / 10.1 (`acc`) |
| `164745` (Dec 16, wall) | `6b7cab1+` | 68.0 | 3.15 | 44.8 | 1.4 | 38.8 | 28.2 / 125.6 | 40% | 26 | – / 2 | 0 | True (0.27 / 0.25) | −2 | 0.177 / +1.2 / 11.1 (`acc`) |
| `164921` (Dec 16, wall) | `6b7cab1+` | 73.5 | 2.07 | 41.7 | 1.0 | 22.0 | 27.1 / 100.6 | 32% | 73 | – / 4 | 0 | True (0.33 / 0.29) | **+106** | 0.192 / +2.1 / 11.0 (`acc`) |
| `165055` (Dec 16) | `6b7cab1+` | 147.7 | 18.19 | 29.5 | 8.9 | 9.3 | 52.6 / 113.8 | 75% | 13 | – / 0 | 3 | True (0.41 / 1.00) | −43 | 0.188 / −0.7 / 5.4 (`acc`) |
| `131439` (Dec 17, Ctrl+C) | `1d25cfd+` | 143.4 | 3.35 | 19.8 | 0.9 | 105.1 | 27.1 / 52.2 | 27% | 597 | – / 9 | 4 | False (0.56 / 0.53) | +56 | 0.190 / +0.7 / 10.2 (`acc`) |
| `142717` (Dec 17) | `f38907c+` | 156.6 | 9.81 | 31.2 | 3.6 | 45.9 | 31.1 / 87.3 | 44% | 143 | – / 5 | 4 | True (0.47 / 0.27) | −168 | 0.181 / −1.8 / 3.4 (`acc`) |
| `145055` (Dec 17, Ctrl+C) | `ee2783a+` | 174.7 | 12.06 | 40.0 | 9.0 | 80.6 | 38.0 / 251.2 | 68% | 40 | – / 6 | 1 | False (4.50 / 4.37) | −16 | 0.177 / −1.9 / 2.3 (`acc`) |
| `150508` (Dec 17) | `98f99b9+` | 146.0 | 12.71 | 76.1 | 5.9 | 17.0 | 47.9 / 164.7 | 70% | 94 | – / 4 | 0 | True (0.48 / 0.45) | +32 | 0.177 / −2.1 / 2.5 (`acc`) |
| `151148` (Dec 17) | `98f99b9+` | 180.1 | 9.53 | 68.8 | 6.2 | 85.0 | 36.0 / 134.2 | 55% | 192 | – / 8 | 0 | False (2.49 / 3.90) | +58 | 0.187 / −1.4 / 5.2 (`acc`) |
| `151544` (Dec 17) | `98f99b9+` | 180.1 | 14.42 | 26.3 | 8.9 | 32.7 | 40.6 / 99.7 | 58% | 203 | – / 4 | 2 | False (2.51 / 2.70) | −3 | 0.176 / −2.1 / 2.3 (`acc+rej`) |
| `152808` (Dec 17) | `98f99b9+` | 180.0 | 17.82 | 36.6 | 7.9 | 11.9 | 45.3 / 128.7 | 70% | 125 | – / 2 | 3 | False (0.90 / 0.75) | −41 | 0.221 / +2.0 / 9.8 (`acc`) |
| `153538` (Dec 17) | `98f99b9+` | 180.1 | 10.46 | 85.4 | 10.8 | 17.2 | 38.8 / 253.6 | 59% | 52 | – / 6 | 0 | False (6.88 / 0.78) | −166 | 0.180 / −1.6 / 3.7 (`acc`) |
| `154803` (Dec 17) | `26351a1+` | 180.1 | 17.17 | 67.9 | 10.7 | 9.2 | 43.3 / 172.1 | 69% | 46 | – / 0 | 0 | False (0.95 / 1.15) | −20 | 0.180 / −1.4 / 2.5 (`acc`) |
| `155602` (Dec 17) | `5b016d6+` | 180.0 | 16.13 | 72.6 | 10.8 | 20.4 | 46.8 / 260.9 | 71% | 56 | – / 3 | 3 | False (4.19 / 4.14) | −35 | 0.222 / +2.1 / 9.6 (`acc+rej`) |
| `153006` (Dec 18, 300 s) | `6c723b9+` | 300.0 | 18.36 | 73.4 | 13.4 | 20.3 | 29.5 / **306.9** | 48% | 169 | 9 / 0 | **0** | False (6.35 / 3.22) | +14 | `rej` (0.201/+0.8/8.5) → 0.186 |
| `155309` (Dec 18, 300 s) | `6c723b9+` | 300.1 | 8.57 | 34.2 | 6.4 | 20.3 | 21.3 / 122.5 | 43% | 448 | 14 / 0 | **0** | False (1.84 / 2.00) | +8 | `rej` (0.236/+3.7/10.0) → 0.186 |
| `162335` (Dec 18, 300 s) | `c3b6ab9+` | 294.1 | 25.45 | 55.5 | 4.7 | 17.4 | 23.4 / **48.3** | 28% | 193 | 12 / 4 | 6 | True (0.43 / 0.30) | −50 | `rej` (0.218/+1.9/9.1) → 0.186 |
| `163000` (Dec 18, Ctrl+C) | `c3b6ab9+` | 233.0 | 9.49 | 63.8 | 6.7 | **155.2** | 6.8 / **39.3** | 11% | **1086** | 12 / 11 | **0** | False (2.31 / 2.34) | −33 | `rej` (0.236/+4.1/9.3) → 0.186 |
| `163527` (Dec 18, 300 s) | `c3b6ab9+` | 300.0 | **30.02** | **78.4** | **15.9** | 27.8 | 25.6 / **52.6** | 29% | 115 | 8 / 3 | 4 | False (3.77 / 7.10) | −118 | `rej` (0.226/+2.8/9.2) → 0.186 |
| **`20261221_111233`** | **`1e58a0c+`** | 300.0 | **5.42** | 65.0 | **4.6** | **233.8** | 6.9 / **39.5** | 11% | **1251** | 18 / **18** | **0** | False (2.48 / 2.36) | +11 | **`acc+rej` (0.246/+4.7/10.5)!** |

*Key aggregate counts across the 23 real-hardware runs:*
- **`uncommitted_changes: true`:** **22 of 23** (only `160340` is clean).
- **`returned_to_start = False`:** **14 of 23** overall (9 `True`, 14 `False`); **5 of 6** in Dec 18–21 (4 of 5 Dec 18 + Dec 21).
- **`loop_closures = 0`:** **11 of 23** overall; **4 of 6** in Dec 18–21 (`153006`, `155309`, `163000`, `20261221_111233`).
- **`turns_edged_clear`:** extreme in stall runs (`160340`: `1688`, `153006`: `1353`, `155309`: `2290`, `163000`: `3126`, `20261221_111233`: `3691`).
- **Floor-fit cluster:** **7 of the 23 `bag=True` runs** on disk have `rms <= 4.0 mm` (`160340`, `142717`, `145055`, `150508`, `151544`, `153538`, `154803`, all sitting tightly at `0.176–0.181 m`, `-1.4..-2.1 deg`; plus `163003` at `4.1 mm`, `0.183 m / -1.7 deg`). The figure **"10"** (`0.176–0.183 m`, `-1.4..-2.1 deg`) comes from `config/scenes/limo.json`'s `camera_note` and implies 3 additional Dec 16–17 fits not among these 23 `bag=True` folders. Fits with `rms 9–11 mm` drifted up to `0.246 m / +4.7 deg`.

*Bag sizes:* `6.6–21.0 MB` (Dec 16–17) and `27.3–36.2 MB` (Dec 18–21, ~68.8k msgs in `20261221_111233`: `/scan` ~10 Hz, `/odom` ~50 Hz, `/imu` ~100 Hz, `/cmd_vel`, `/tf`). *Note:* Run `limo_20261216_170020` is documented in `limo_robot_runs_2026-12-16.md` (`0.288 m / +9.4 deg`, `330` stops, `84.6 s` stall) but its folder is not present on disk here.

### 7.4 Uncommitted Raster-Sim Sweeps (`runs/sim/`, Non-Physics Prototype Check)

All **21** directories tabulated below (**20** sweep dirs — 15 multi-scenario/main sweeps: `a1`, `a2`, `a3`, `a5`, `b`, `base`, `f1`, `f3`, `h1`, `h3`, `r1.0`, `r1.2`, `r1.5`, `t1`, `t2`; plus 5 small/targeted sweeps: `a4`, `c1.2`, `c1.5`, `f2`, `h2` — plus 1 nested `runs/sim/runs/` directory holding `limo_legs_0`; snapshot note: `runs/sim/` is actively growing and later held **22 dirs** incl. an in-progress `OLD/` sweep plus **8 top-level files**: `OLD.txt`, `legs_0.log`, and 6 `limo_*.png` snapshots) record exact ground-truth `score.json` files from `evaluation/limo_sim.py` (2.5 cm raster grid; **non-physics** — per `limo_sim.py:10`, *"only robot runs count as results"*).

| Sweep | `n` | Touches | `walked_into`* | Returned | Avg Home (m) | Avg SLAM Err (m) | Max Stall (s) | Notable Scenario Breakdown |
|---|---|---|---|---|---|---|---|---|
| `base` (old stack) | 16 | **28** | 0* | 12/16 | 1.10 | **0.33** | 280.1 | `halfdoor`: 17 touch, 110.3 s stall; `people`: 11 touch, 41.8 s; `legs`: **7.0% vis, 277.1 s stall**; `trap`: **9.0% vis, 280.1 s stall**; `labchairs`: 0.79 m SLAM err |
| `a1` | 12 | 0 | 0* | 8/12 | 0.73 | 0.02 | 281.1 | `trap`: 9.0% vis, 281.1 s stall; `labchairs`: ret 0/2 |
| `a2` | 16 | 17 | 0* | 13/16 | 0.59 | 0.02 | 214.3 | `doors`: 3 touch, ret 0/2, 155.8 s stall; `people`: 14 touch, 104.0 s stall |
| `a3` | 24 | 26 | 0* | 22/24 | 0.39 | 0.02 | 214.3 | `doors`: 10 touch, ret 1/3, 108.2 s stall; `people`: 12 touch |
| `a5` | 24 | 17 | 0* | 23/24 | 0.15 | 0.01 | 125.3 | `trap`: 12 touch, 68.8 s stall; `people`: 5 touch |
| `b` | 21 | 17 | 55 | 19/21 | 0.41 | 0.01 | 276.1 | `halfdoor`: 13 touch, ret 1/3; `trap`: 168.6 s stall (max 276.1 s) |
| `f1` | 32 | 6 | 98 | 30/32 | 0.17 | 0.01 | 44.1 | **0 touch on all 7 static scenarios**; `trap`: ret 2/4, 96.0% vis; `people`: 6 touch, 98 `wi` |
| **`f3`** (largest WIP) | **40** | **7** | **153** | **37/40** | 0.34 | **0.01** | 85.5 | **0 touch on 35/35 static runs** (`doors` 5/5, `halfdoor` 5/5, `lab` 5/5, `labchairs` 5/5, `legs` 5/5 93.2% vis, `side_doors` 5/5, `trap` 4/5 94.4% vis); **`people` (n=5): 7 touch, 153 `wi`, ret 3/5, home 1.73 m, stall 34.4 s (max 85.5 s)** |
| `h1` | 24 | 2 | 61 | 22/24 | 0.30 | 0.02 | 97.9 | Static 0 touch; `legs`: ret 2/3; `people`: 2 touch, 61 `wi`, 70.2 s stall |
| **`h3`** (static 7×4) | **28** | **0** | 0 | **27/28** | **0.17** | **0.01** | **27.0** | **0 touch across all 7 static scenarios** (`doors`, `halfdoor`, `lab`, `labchairs`, `legs`, `side_doors`, `trap`, 4 each); only non-return: `limo_trap_0` (`home_m = 0.54`) |
| `r1.0` / `r1.2` / `r1.5` | 20 each | 2 / 0 / 0 | 0* | 20/20 each | 0.12–0.13 | 0.01 | 12.4–13.7 | Static-only radius sweep (`doors` 2 touch at `1.0`; **0 touch at `1.2`/`1.5`**) |
| `t1` (`people`+`trap`) | 10 | 8 | 133 | 8/10 | 0.64 | 0.02 | 288.1 | `trap`: 4 touch, 227.1 s stall; `people`: 4 touch, 133 `wi`, 38.1 s stall |
| `t2` (`people`+`trap`) | 12 | 10 | 165 | 8/12 | 0.35 | 0.02 | 112.4 | `trap`: 0 touch, 95.7% vis, ret 3/6; `people`: 10 touch, 165 `wi`, ret 5/6, 43.0 s stall |
| *(Small: `a4`, `c1.2`, `c1.5`, `f2`, `h2`)* | 1/1/1/4/8 | 0/0/0/0/13 | 0/0/0/0/219 | 1/1/1/4/7 | 0.11–0.30 | 0.00–0.02 | 7.5–77.3 | `h2` = 8× `people` runs (13 touch, 219 `wi`, ret 7/8); others static spot checks |

*\*Note:* `walked_into` (moving person hitting a standing/non-culpable robot) was separated from `touches` after sweeps `base`, `a1`–`a5`, and `r1.0`–`r1.5` (hence `0*`). Across *all* sweeps, **`lab` / `labchairs` `visited_pct` plateaus at ~40–42%** in 300 s at `0.15 m/s` (large 96–98 m² area), and **`people` remains the dominant unsolved failure mode** (reactive TTL/stop cannot prevent moving-person collisions or long blocking stalls).

### What Our Experiments Genuinely Establish vs. Do Not Establish
**Established (strong evidence):**
1. **O5 speedup worked on hardware:** Between `6c723b9` (`153006`/`155309`) and `c3b6ab9`/`1e58a0c` (`162335`/`163000`/`163527`/`20261221_111233`), `FrontierAgent` `p95` dropped from **`273.7–422.3 ms` → `22.0–51.7 ms`**, `PlanningAgent` `p95` from **`53.2–216.4 ms` → `6.7–53.4 ms`**, and overall control-loop `p95` from **`122.5–306.9 ms` → `39.3–52.6 ms`** (zero agent errors, zero stale sensor steps).
2. **Narrow-FOV depth-slice SLAM dominance over tuned 360° 2D baselines** on identical simulated recordings (`12.0 cm` vs. `149.6 / 213.4 cm`), *subject to the Scene 1 Manhattan-prior and Scene 2 gyro-calibration caveats above*.
3. **Submap matching + stand-still gyro calibration are the dominant accuracy levers** in the simulation ablation (`131.8 → 11.7 cm` and `178.0 → 11.0 cm`).
4. **Glossy-tile floor-plane acceptance directly causes severe real-robot lockup (with a second, independent stall cause):** All 5 Dec 18 runs rejected `0.201–0.236 m` fits and fell back to `0.186 m`; **4 of 5 Dec 18 runs** (`153006`, `155309`, `162335`, `163527`) stayed at `17.4–27.8 s` max stall, whereas **`163000` still stalled `155.2 s` (`1,086` stops, `3,126` `turns_edged_clear`, `12` escapes, `11` recoveries) despite rejecting the plane** (pointing to a separate local-rule/turn-veto deadlock). Loosening tolerances in `1e58a0c` accepted `0.246 m / +4.7 deg / 10.5 mm` in `20261221_111233` and produced `233.8 s` stall + `1251` stops.
5. **In non-physics raster simulation (`runs/sim/`), the WIP stack (`f3`) eliminates static collisions (`0/35` static runs) and rescues `legs`/`trap`/`halfdoor`, but fails to solve dynamic `people` (`7` touches, `153` `walked_into`, `ret=3/5`).**

**NOT Established (needs further evidence):**
1. **Real-robot map accuracy or localization ATE** (no tape-measured floorplan comparison, no AprilTag/mocap GT, no `slam_toolbox` / Cartographer bag replay comparison).
2. **Reliable return-to-start** (`returned_to_start = False` in **14 of 23** hardware bag runs [9 `True`, 14 `False`] and **5 of 6** Dec 18–21 runs; and `162335`'s `True` uses the drifting pose estimate!).
3. **Stall-free operation** (target `< 10 s`; actual Dec 18–21 range: **`17.4–233.8 s`**, *zero* runs met the `< 10 s` target!).
4. **Zero-contact doorway traversal on hardware** (owner touch count not logged in `summary.json`; doorway crossing not verified against measured room sketches).
5. **Hardware validation of uncommitted WIP (`ScanMapEstimator`, `local_motion.py`, `CoverageAgent`, `_raycast_lidar`, tightened `depth.py`)** and **statistical repeatability** (`n = 1` per configuration/scenario in both final CoppeliaSim and Dec 16–21 robot runs).

---

## 8. Limitations, Threats to Validity, and Unresolved Questions

- **Internal validity:** `uncommitted_changes: true` in final sim and robot runs prevents exact commit reproduction; `setObjectOrientation` removes turning physics; `ROUTE_REACHED_M` uses estimated pose (causing K1); `fit_floor()` accepted bad planes (`1e58a0c`); `limo_20261218_163000` still stalled `155.2 s` *even with rejected floor fit* (pointing to local-rule deadlock / thin obstacles / turn-veto oscillation, motivating `local_motion.py`).
- **External validity:** Quadruped-sim vs. wheeled-real mismatch; Scene 1's Manhattan prior (`manhattan_gain > 0`) hurts non-rectilinear spaces (Scene 2, TUM Pioneer); static-only simulation vs. moving people & glossy floors indoors; pure-Python CPU-only performance may not match Jetson Orin Nano GPU-accelerated stacks (`2603.28890`).
- **Construct validity:** "Returned home" is judged by the robot's *own drifting pose*; "free area mapped" (`free_area_m2`) rises even with doubled/drifting walls (e.g., `65.0 m²` mapped while driving only `5.42 m` in `20261221_111233`!); `loop_closures = 0` in **4 of 6** Dec 18–21 runs (**11 of 23** hardware bag runs) prevents correcting long-run drift, and even when closures fire, `robust_pgo_closure()` (`core/slam.py:497-541`) is **2-DOF translation-only fixed-yaw**, so it cannot fix accumulated heading error.
- **Conclusion validity:** High run-to-run variance (`16.5–49.1 cm` across 5 Scene 1 runs; `17.4–233.8 s` stall across Dec 18–21 runs) makes single-run comparisons statistically meaningless.
- **Unresolved questions:**
  1. How accurate are `slam_toolbox` and Cartographer **offline on our 6 Dec 18–21 LIMO ros2 bags** (`bag_0.db3`) compared to `ICPPoseEstimator` and uncommitted `ScanMapEstimator`?
  2. What are the actual **HI226 gyro bias drift & scale-factor error** and **wheel-vs-gyro slip gap** on the LIMO Pro?
  3. Does uncommitted `local_motion.py` + `scan_map.py` + `coverage_agent.py` + tightened `depth.py` (`rms <= 5 mm, camera_max_range_m = 1.1 m`) resolve both `163000` (`155.2 s` stall) and `20261221_111233` (`233.8 s` stall) **on the real robot**, without increasing contacts?
  4. Why did Scene 1 best run 34 (`11.7 cm`) become non-reproducible from the shifted start heading (`-1.268` vs `-1.304 rad`)?

---

## 9. Specific Experiments & Metrics Needed to Strengthen a Publication

### Priority P0 — Must Complete Before Any Paper Submission
1. **Fix documentation & pin exact code:** Correct K1–K6, K9 in `docs/report_phase2/Phase2_Report.tex` and slides; commit Scene 2 `.ttt`; enforce **zero uncommitted changes** (`git status` clean) for every reported run.
2. **Eliminate the platform-mismatch framing (offline + wheeled sim):**
   - Run **`evaluation/limo_sim.py`** (or Gazebo LIMO URDF) with realistic noise, missing ToF pixels, turn smear, and wall-clock latency injection (`50–150 ms`) across **≥5 seeds** per scenario (`open`, `wall`, `doors`, `halfdoor`, `labchairs`, `people`). Report mean ± SD and worst-case.
   - Replay **existing 6 Dec 18–21 LIMO `ros2` bags** offline through: (a) wheel odom + gyro, (b) `ICPPoseEstimator` (current), (c) `ScanMapEstimator` (uncommitted), (d) **`slam_toolbox` (ROS 2 Foxy)**, and (e) **Cartographer (ROS 2 Foxy)**. Measure **loop-closure error, wall-thickness sharpness (entropy / double-wall ratio), ICP/scan acceptance %, and CPU p95**.
3. **Hardware calibration & no-mocap ground truth (cheap, <2 h):**
   - **UMBmark square test** (CW/CCW) + **gyro 5×360° scale test** + **60 s static Allan-variance / bias log** on LIMO Pro.
   - Tape-measured floorplan reference (**room widths, doorway widths 65/75/95 cm**) and **start cross + heading protractor** (or wall **AprilTag** for scoring only — never fed to planner!).
4. **Clean real-robot campaign (S1–S6, `n ≥ 3` runs per scenario per arm):**
   - Scenarios: S1 open start, S2 0.25–0.4 m beside wall, S3 table edge, S4 multi-room doors (65/75/95 cm), S5 dense chair clutter, S6 slow moving person.
   - **Ablation arms on hardware:** (i) Old `1e58a0c` baseline vs. (ii) tightened `depth.py` + `scan_map.py` + `local_motion.py` + `coverage_agent.py` (ablate one module at a time in `limo_sim.py`!).
   - **Required metrics per run (mean, min–max, no single best run):**
     - Physical touches (observer-logged + video), longest stall (s), total idle/spin time (s), `turn_reversals`, `uturns`, `rotation_per_m` (rad/m).
     - **True home error (m & deg, tape/AprilTag)** vs estimated home error (revealing estimator optimism gap!).
     - Wall-to-wall map dimension error (cm), doorway width accuracy (cm), **% of reachable rooms entered**, **% of measured floor area covered at T = 60, 120, 180, 300 s**.
     - Deadline compliance (`arrival_s <= max_time`, reserve slack `s`), `loop_ms_p50/p95`, `overrun %`, `agent_ms_p95`.

### Priority P1 — High-Value Scientific Additions
5. **Re-run narrow-FOV benchmark on *real* narrow-FOV data:** Evaluate our `ICPPoseEstimator` vs. Cartographer vs. BreezySLAM vs. `slam_toolbox` on **TUM Pioneer bags** AND on **cropped 60° FOV slices of our real LIMO bags** (using full 220° `slam_toolbox` output as pseudo-reference, clearly labeled!). This eliminates the "sim-only" critique of our strongest result.
6. **Multi-seed simulation statistics:** Run ≥5 seeds (perturbed initial heading/pose) for Scene 1 and Scene 2 comparing `ours` vs. `nearest-frontier` (also fix `ROUTE_REACHED_M` to verify against true path in `truth_eval.py`, and report `return_to_start` success rate).
7. **Close O2 & O3 formally:** Implement start-keyframe correlative relocalization (Olson 2009) for home verification (log match score/RMSE + correction) and geodesic budget-feasible frontier/coverage scoring (inspired by FIG-OP `2203.06316` & Er et al. `2603.22507`), comparing coverage vs. a `--no-return` upper bound (target ≥85% coverage with 100% on-time return).

### Priority P2 — Optional Strengthening (Higher Effort)
8. **Dynamic obstacle layer (LV-DOT-lite):** Add velocity/persistence classification for moving people instead of static 30 s TTL.
9. **Active SLAM loop-closure retracing:** Incorporate Lighthouse-style (`2306.10463`) or junction-retracing (`2503.17005`) triggers when estimated uncertainty grows across long low-feature spans.
10. **True-platform parity:** Either add a real quadruped validation (e.g., Unitree Go2 / GrandTour `2602.18164` benchmark) or scope the paper strictly to wheeled indoor robotics.

---

## 10. Verified Bibliography & Audit of Prior Repo Citations

### Core Verified Citations
- Agarwal, P., Tipaldi, G. D., Spinello, L., Stachniss, C., & Burgard, W. (2013). *Robust Map Optimization Using Dynamic Covariance Scaling*. ICRA. DOI: `10.1109/ICRA.2013.6630557`.
- Borenstein, J., & Feng, L. (1996a). *Gyrodometry: A New Method for Combining Data from Gyros and Odometry in Mobile Robots*. ICRA. DOI: `10.1109/ROBOT.1996.503813`.
- Borenstein, J., & Feng, L. (1996b). *Measurement and Correction of Systematic Odometry Errors in Mobile Robots*. IEEE T-RA. DOI: `10.1109/70.544770`.
- Cao, Y., Ni, J., & Huang, Y. (2025). *DPCR-SLAM: A Dual-Point-Cloud-Registration SLAM Based on Line Features for Mapping an Indoor Mobile Robot*. Sensors, 25(17), 5561. DOI: `10.3390/s25175561`.
- Censi, A. (2008). *An ICP Variant Using a Point-to-Line Metric*. ICRA. DOI: `10.1109/ROBOT.2008.4543181`.
- Chen, J., & Dellaert, F. (2022). *A1 SLAM: Quadruped SLAM using the A1's Onboard Sensors*. `arXiv:2211.14432`.
- Corlito, R., Schmidt, F., Seibert, N., Enzweiler, M., Valada, A., & Roennau, A. (2026). *Sensor Configuration Matters: A Systematic Evaluation of Multimodal SLAM on Quadruped Robots*. `arXiv:2606.19067`.
- Deshpande, M., Kim, R., Kumar, D., Park, J. J., & Zamiska, J. (2023). *Lighthouses and Global Graph Stabilization: Active SLAM for Low-Compute, Narrow-FoV Robots*. ICRA / `arXiv:2306.10463`.
- Elfes, A. (1989). *Using Occupancy Grids for Mobile Robot Perception and Navigation*. Computer, 22(6), 46–57. DOI: `10.1109/2.30720`.
- Er, C. İ., Juttu, S., & Yazicioglu, Y. (2026). *Energy-Aware Collaborative Exploration for a UAV-UGV Team*. IROS 2026 (accepted) / `arXiv:2603.22507`.
- Fox, D., Burgard, W., & Thrun, S. (1997). *The Dynamic Window Approach to Collision Avoidance*. IEEE RAM. DOI: `10.1109/100.580977`.
- Grisetti, G., Kümmerle, R., Stachniss, C., & Burgard, W. (2010). *A Tutorial on Graph-Based SLAM*. IEEE ITS Mag., 2(4), 31–43. DOI: `10.1109/MITS.2010.939925`.
- Gu, Y., Zhang, X., Wang, S., Cheng, S., & Zhang, W. (2026). *Local-Minimum Escaper: Programmatic Subgoal Generation for Robust Navigation in Unknown Environments*. `arXiv:2609.38928`.
- Gupta, S., Guadagnino, T., Mersch, B., Trekel, N., Malladi, M. V. R., & Stachniss, C. (2025/2026). *Efficiently Closing Loops in LiDAR-Based SLAM Using Point Cloud Density Maps*. The International Journal of Robotics Research (IJRR, accepted Apr 14, 2026; ext. of ICRA 2024). DOI: `10.1177/02783649261449269` / `arXiv:2501.07399`.
- Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016). *Real-Time Loop Closure in 2D LIDAR SLAM*. ICRA. DOI: `10.1109/ICRA.2016.7487258`.
- Hughes, N., Chang, Y., & Carlone, L. (2022). *Hydra: A Real-Time Spatial Perception System for 3D Scene Graph Construction and Optimization*. RSS. DOI: `10.15607/RSS.2022.XVIII.050`.
- Jiang, F., Wang, W., Wang, S., et al. (2024). *TS-LCD: Two-Stage Loop-Closure Detection Based on Heterogeneous Data Fusion*. Sensors, 24(12), 3702. DOI: `10.3390/s24123702`.
- Kadian, A., Truong, J., Gokaslan, A., Clegg, A., Wijmans, E., Lee, S., Savva, M., Chernova, S., & Batra, D. (2020). *Sim2Real Predictivity: Does Evaluation in Simulation Predict Real-World Performance?* IEEE RA-L. DOI: `10.1109/LRA.2020.3013848`.
- Kulkarni, M., Dharmadhikari, M., Tranzatto, M., et al. (2022). *Autonomous Teamed Exploration of Subterranean Environments using Legged and Aerial Robots* (GBPlanner2). ICRA. DOI: `10.1109/ICRA46639.2022.9812401`.
- Kümmerle, R., Steder, B., Dornhege, C., Ruhnke, M., Grisetti, G., Stachniss, C., & Kleiner, A. (2009). *On Measuring the Accuracy of SLAM Algorithms*. Autonomous Robots, 27(4), 387–407. DOI: `10.1007/s10514-009-9155-6`.
- Lei, M., Cai, H., et al. (2025). *RoboMemory: A Brain-inspired Multi-memory Agentic Framework for Interactive Environmental Learning in Physical Embodied Systems*. `arXiv:2508.01415`.
- Li, Z., et al. (2023). *Autonomous Exploration and Mapping for Mobile Robots via Cumulative Curriculum Reinforcement Learning*. `arXiv:2302.13025`.
- Liao, S., et al. (2026). *FARE: Fast-Slow Agentic Robotic Exploration*. `arXiv:2601.14681`.
- Lu, D. V., Hershberger, D., & Smart, W. D. (2014). *Layered Costmaps for Context-Sensitive Navigation*. IROS. DOI: `10.1109/IROS.2014.6942636`.
- Macenski, S., & Jambrecic, I. (2021). *SLAM Toolbox: SLAM for the Dynamic World*. JOSS. DOI: `10.21105/joss.02783`.
- Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022). *Robot Operating System 2: Design, Architecture, and Uses in the Wild*. Science Robotics. DOI: `10.1126/scirobotics.abm6074`.
- Maheshwari, M., Rabiee, S., Yin, H., Labrie, M., Liu, H., & Madhivanan, R. (2025). *Region Based SLAM-Aware Exploration: Efficient and Robust Autonomous Mapping Strategy That Can Scale*. `arXiv:2504.10416`.
- Mandow, A., Martínez, J. L., Morales, J., Blanco, J. L., García-Cerezo, A., & González, J. (2007). *Experimental Kinematics for Wheeled Skid-Steer Mobile Robots*. IROS. DOI: `10.1109/IROS.2007.4399139`.
- Merzlyakov, A., & Macenski, S. (2021). *A Comparison of Modern General-Purpose Visual SLAM Approaches*. IROS / `arXiv:2107.07589`.
- Minguez, J., & Montano, L. (2004). *Nearness Diagram (ND) Navigation: Collision Avoidance in Troublesome Scenarios*. IEEE T-RA. DOI: `10.1109/TRA.2003.820849`.
- Okawara, T., Koide, K., Oishi, S., et al. (2024). *Tightly-Coupled LiDAR-IMU-Wheel Odometry with Online Calibration of a Kinematic Model for Skid-Steering Robots*. `arXiv:2404.02515`.
- Okawara, T., Koide, K., Oishi, S., et al. (2025). *Tightly-Coupled LiDAR-IMU-Wheel Odometry with an Online Neural Kinematic Model Learning via Factor Graph Optimization*. `arXiv:2407.08907`; Robotics and Autonomous Systems, 187, 104929. DOI: `10.1016/j.robot.2025.104929`.
- Olson, E. (2009). *Real-Time Correlative Scan Matching*. ICRA. DOI: `10.1109/ROBOT.2009.5152375`.
- Peltzer, O., Bouman, A., Kim, S.-K., Senanayake, R., Ott, J., Delecki, H., Sobue, M., Kochenderfer, M. J., Schwager, M., Burdick, J., & Agha-mohammadi, A.-A. (2022). *FIG-OP: Exploring Large-Scale Unknown Environments on a Fixed Time Budget*. IROS, pp. 8754–8761. DOI: `10.1109/IROS47612.2022.9981271` / `arXiv:2203.06316`.
- Placed, J. A., Strader, J., Carrillo, H., Atanasov, N., Indelman, V., Carlone, L., & Castellanos, J. A. (2023). *A Survey on Active Simultaneous Localization and Mapping: State of the Art and New Frontiers*. IEEE T-RO, 39(3), 1686–1705. DOI: `10.1109/TRO.2023.3248510`.
- Pushparaju, N., et al. (2026). *Bootstrap Perception Under Hardware Depth Failure for Indoor Robot Navigation*. `arXiv:2603.28890`.
- Rasheed, A. H., & Kabtoul, M. (2026). *eMEM: A Hybrid Spatio-Temporal Memory System For Embodied Agents*. `arXiv:2606.03374`.
- Steux, B., & El Hamzaoui, O. (2010). *tinySLAM: A SLAM Algorithm in Less Than 200 Lines C-Language Program*. ICARCV. DOI: `10.1109/ICARCV.2010.5707402`.
- Sturm, J., Engelhard, N., Endres, F., Burgard, W., & Cremers, D. (2012). *A Benchmark for the Evaluation of RGB-D SLAM Systems*. IROS. DOI: `10.1109/IROS.2012.6385773`.
- Tran, N., Tran, T. T. T., Phan, H., Luu, T., Nguyen, T. D., Beksi, W. J., & Dang, T. (2026). *HP2-SLAM: Adaptive Hybrid ICP for Robust and Efficient LiDAR SLAM*. `arXiv:2608.14996`.
- Tuna, T., Frey, J., Fu, L. F. T., Patterson, K., Xu, T., Fallon, M., Cadena, C., & Hutter, M. (2026). *GrandTour: A Legged Robotics Dataset in the Wild for Multi-Modal Perception and State Estimation*. `arXiv:2602.18164`.
- Ulrich, I., & Borenstein, J. (1998). *VFH+: Reliable Obstacle Avoidance for Fast Mobile Robots*. ICRA. DOI: `10.1109/ROBOT.1998.677362`.
- Vizzo, I., Guadagnino, T., Mersch, B., Wiesmann, L., Behley, J., & Stachniss, C. (2023). *KISS-ICP: In Defense of Point-to-Point ICP – Simple, Accurate, and Robust Registration If Done the Right Way*. IEEE RA-L. DOI: `10.1109/LRA.2023.3236571`.
- Wang, Q., Gao, Y., Wang, Y., Zhao, X., Sun, Y., & Kong, X. (2025). *DART: Dual-level Autonomous Robotic Topology for Efficient Exploration in Unknown Environments*. `arXiv:2503.12782`.
- Wu, T., Guo, H., Lan, X., et al. (2026). *Toward Reliable Sim-to-Real Predictability for MoE-based Robust Quadrupedal Locomotion* (RoboGauge). `arXiv:2602.00678`.
- Xu, B., et al. (2024). *MakeWay: Object-Aware Costmaps for Proactive Indoor Navigation Using LiDAR*. `arXiv:2408.17034`.
- Xu, Z., Shen, H., Han, X., Jin, H., Ye, K., & Shimada, K. (2025). *LV-DOT: LiDAR-Visual Dynamic Obstacle Detection and Tracking for Autonomous Robot Navigation*. `arXiv:2502.20607`.
- Yamauchi, B. (1997). *A Frontier-Based Approach for Autonomous Exploration*. IEEE CIRA. DOI: `10.1109/CIRA.1997.613851`.
- Yi, J., Wang, H., Zhang, J., Song, D., Jayasuriya, S., & Liu, J. (2009). *Kinematic Modeling and Analysis of Skid-Steered Mobile Robots With Applications to Low-Cost Inertial-Measurement-Unit-Based Motion Estimation*. IEEE T-RO. DOI: `10.1109/TRO.2009.2026506`.
- Yin, Y., Feng, D., Chen, H., & Qi, Y. (2025). *PUL-SLAM: Path-Uncertainty Co-Optimization with Lightweight Stagnation Detection for Efficient Robotic Exploration*. `arXiv:2511.04180`.
- Zhang, B., et al. (2024a). *2DLIW-SLAM: 2D LiDAR-Inertial-Wheel Odometry with Real-Time Loop Closure*. Meas. Sci. Technol. DOI: `10.1088/1361-6501/ad3ea3` / `arXiv:2404.07644`.
- Zhang, B., et al. (2024b). *OTO Planner: An Efficient Only Travelling Once Exploration Planner for Complex and Unknown Environments*. `arXiv:2406.07294`.
- Zhang, M., Ma, L., Wu, Y., Shen, K., Sun, Y., & Leung, H. (2025). *Autonomous Exploration-Based Precise Mapping for Mobile Robots through Stepwise and Consistent Motions*. `arXiv:2503.17005`.
- Zheng, C., Xu, W., Zou, Z., et al. (2024/2025). *FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry*. IEEE T-RO. DOI: `10.1109/TRO.2024.3502198`.
- Zheng, H., Chen, Z., Fu, Y., Yang, M., & Qin, T. (2026). *SCAN-Planner: Spatial Collision-Aware Local Planning for Route-Guided Long-Range Quadruped Navigation*. `arXiv:2606.19555`.

### Audit Notes on Earlier Citations Inside `docs/project/RESEARCH.md` and `docs/research/02`
- **`MapClosures` (`arXiv:2501.07399`):** Verified accepted in ***The International Journal of Robotics Research (IJRR)*, April 14, 2026**, DOI `10.1177/02783649261449269` (extension of ICRA 2024; authors: Gupta, Guadagnino, Mersch, Trekel, Malladi, Stachniss).
- **`FIG-OP` (`arXiv:2203.06316`):** Prior note (`02_exploration_under_time_budget.md`) stated *"no peer-reviewed venue shown"*. Verified on DBLP (`conf/iros/PeltzerBKSODSKS22`) as **IROS 2022, pp. 8754–8761**, DOI `10.1109/IROS47612.2022.9981271`.
- **`eMEM` (`arXiv:2606.03374`), `PUL-SLAM` (`arXiv:2511.04180`), `DART` (`arXiv:2503.12782`), `Er et al.` (`arXiv:2603.22507`, *IROS 2026*), and `Local-Minimum Escaper` (`arXiv:2609.38928`):** All verified via live search/arXiv listings in this revision (previously flagged or missing author lists).
- **Full-text reading caveat:** Several 2025–2026 arXiv papers (`2603.28890`, `2606.19067`, `2606.19555`, `2608.14996`, `2609.38928`, `2601.14681`, `2504.10416`, `2503.17005`, `2503.12782`, `2511.04180`, `2606.03374`, `2603.22507`) were verified via arXiv/DBLP/publisher metadata and abstracts; quantitative ablation claims beyond their abstracts should be verified against PDFs before submission.

---

## 11. Remaining Questions & Gaps for Next Investigator
1. **Offline replay of the 6 Dec 18–21 (and 17 earlier Dec 16–17) LIMO `ros2` bags** (`bag_0.db3`) through `slam_toolbox`, Cartographer, `ICPPoseEstimator`, and uncommitted `ScanMapEstimator` was not executed (read-only study; requires WSL ROS 2 Foxy runtime).
2. **Exact numerical table extraction from `arXiv:2606.19067` (Corlito et al.)** PDF was not performed to cross-check every single digit copied in `docs/results/benchmarks_published.md` (`10.5 cm`, `241.3 cm`, `821.4 cm`).
3. **Prior unverified citations remaining in `docs/project/RESEARCH.md`** (`RoboOS-NeXT` `2510.26536`, `2611.07663`, `Tang et al. 2026`, `Zhu et al. 2026`, `Liu et al. 2025`, `AllGaits` `2411.04787`, `2610.36537`) were outside the core navigation/SLAM gap focus and remain unverified here.
4. **Owner visual confirmation / video timestamps** for physical touches and doorway crossings in all 23 Dec 16–21 runs (and the missing `limo_20261216_170020` folder) were not stored inside `summary.json`, so real-robot zero-contact and room-entry counts remain unknown.
5. **Exact `numba` cold-start timing on Jetson** (`ros2_main.py:235` estimates *"about a minute"* after code updates; unbenchmarked with exact timestamps).
