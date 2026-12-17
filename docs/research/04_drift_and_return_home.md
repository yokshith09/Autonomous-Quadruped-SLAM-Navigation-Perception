# 04. Drift when turning, and returning home (LIMO Pro, 2D lidar)

Research only. No code changed. Date: 2026-12-17. Sources were checked on Crossref, arXiv API, and official repos
(see "Source check"). Anything I could not open is marked UNVERIFIED. Numbers marked (calc) are my own arithmetic from
our run files, not from papers.

## 0. What our own data says (run `limo_20261216_163003`)

- 111 s, 1271 steps, so 11.4 steps/s, not 20. 997 of 1271 steps overran. Loop p50 56 ms, p95 153 ms.
- Odometry path 11.57 m. SLAM end pose 0.455 m from start. Owner saw about 1 m. Wheel odometry alone ended about 2.2 m off.
- Our yaw comes from the integrated gyro (`core/limo.py` `take_gyro_dyaw`: sum of `angular_velocity.z * dt`). Wheel
  odometry gives forward distance only. So heading drift = gyro bias + gyro scale error + scan-match corrections.
- "Home" = estimate within 0.5 m of (0,0). This test uses the same drifting estimate. It does not look at the real world.
- Scan smear (calc): one scan takes 0.1 s. At a 0.8 rad/s turn the robot turns 4.6 deg during one scan. A wall 3 m
  away moves about 0.24 m along the sweep. This alone can make a wall look doubled or bent.
- Latency (calc): if gyro yaw and scan are paired 50-150 ms apart (our loop p95 is 153 ms), a 0.8 rad/s turn gives
  2.3-6.9 deg heading mismatch for that scan.

## 1. Why wheeled robots drift most when turning on the spot

Facts from literature:
1. Skid-steer robots turn by dragging wheels sideways. The real turning centre is not the geometric centre. Wheel
   encoders then over-report or under-report rotation, and the error depends on floor, load and speed.
   - Mandow, Martinez, Morales et al. 2007, "Experimental kinematics for wheeled skid-steer mobile robots", IROS.
     DOI 10.1109/IROS.2007.4399139. (Existence verified. I did not re-read the full text; the slip/turning-centre
     point is the paper's topic by title.)
   - Yi, Wang, Zhang et al. 2009, "Kinematic Modeling and Analysis of Skid-Steered Mobile Robots With Applications to
     Low-Cost Inertial-Measurement-Unit-Based Motion Estimation", IEEE T-RO. DOI 10.1109/TRO.2009.2026506.
2. Wheel yaw is the weakest part of odometry. Borenstein and Feng: gyro is far better for heading, and odometry
   should be trusted less while turning.
   - Borenstein & Feng 1996, "Gyrodometry: a new method for combining data from gyros and odometry in mobile robots",
     ICRA. DOI 10.1109/ROBOT.1996.503813.
   - Borenstein & Feng 1996, "Measurement and correction of systematic odometry errors in mobile robots", IEEE T-RA.
     DOI 10.1109/70.544770 (UMBmark: drive a square clockwise and counter-clockwise, measure return error).
3. Scan matching on a turn is hard: when the robot rotates, far points move a lot and near points move little, the scan
   is smeared by robot motion, and 2D lidar in a plain room has few features. Motion distortion is a known lidar problem.
   - Zhang & Singh 2014, "LOAM: Lidar Odometry and Mapping in Real-time", RSS. DOI 10.15607/RSS.2014.X.007
     (they correct motion distortion inside a sweep; written for 3D, same idea applies to 2D).
   - Zhang, Kaess, Singh 2016, "On degeneracy of optimization-based state estimation problems", ICRA.
     DOI 10.1109/ICRA.2016.7487211. Note: our DECISIONS C rejected "degeneracy-aware closures (F55)" in the simulator.
     I do not propose it again. The point here is only to know that rooms with few features are weakly constrained.
4. Gyro: MEMS gyro has bias (we calibrate 5 s, which is short; sim notes in KNOWN_ISSUES say 0.01 deg/s leftover
   gives about 30 cm over a run) and scale-factor error (a 1 % scale error is 3.6 deg per 360 deg turn; calc).
   Our run had about 1450 deg of rotation, so 1 % scale error alone is about 14.5 deg (calc). Nobody has measured the
   LIMO IMU scale yet. This is cheap to measure (section 6).
5. A stop-and-go style is used in recent work: "Autonomous Exploration-Based Precise Mapping for Mobile Robots through
   Stepwise and Consistent Motions", M. Zhang et al., arXiv 2503.17005 (2025). Abstract: robot drives straight on line
   segments and rotates in place at junctions; this decoupled motion "improves scan-matching stability and mitigates map
   drift"; it also retraces waypoints on purpose to trigger loop closure. Note: they still rotate in place, but only at
   chosen points, and their robot does not twitch between small turns. Our robot has 21 "turns edged clear" and
   51 safety stops in one 111 s run, so it turns often and in small steps.

Symptom mapping: doubled walls = heading error + smear + latency. Final estimate off by 0.45-1 m = yaw error carried into
translation during the many turns.

## 2. Fusing wheel odometry + IMU + lidar

### 2.1 robot_localization EKF/UKF
- What: Moore & Stouch 2014, "A Generalized Extended Kalman Filter Implementation for the Robot Operating System",
  IAS-13 (Springer AISC, DOI 10.1007/978-3-319-08338-4_25). Package `robot_localization` 3.1.2 is in the Foxy
  distribution file (checked in `ros/rosdistro foxy/distribution.yaml`).
- Verified from its Foxy docs: `two_d_mode` fuses zeros for z/roll/pitch; per-sensor config vector chooses which
  variables to use; `_differential` turns absolute yaw into a velocity but then the yaw variance grows without bound unless
  another absolute yaw exists; rule: with one yaw source keep `differential: false`; `process_noise_covariance` Q is
  hard to tune but matters.
- Use for us: odom0 = forward velocity (vx) only, with large yaw/vyaw variance; imu0 = yaw rate (vyaw) from gyro.
  This gives the same gyro-dominant heading we already have, plus a proper covariance and a standard `/odometry/filtered`.
- Addresses: weakly, heading is already gyro. Does not fix scale error or smear.
- Effort: low-medium (YAML + launch on Foxy). CPU: low (EKF 30-50 Hz is cheap, C++). Risk: another 20 ms-level node
  and tf tree changes; tuning Q takes time; gain is small over what we have. I would not do it first.

### 2.2 Gyro-dominant heading + slip-aware wheel weight (gyrodometry idea)
- What: heading from gyro only. Wheel translation is trusted less when commanded or measured yaw rate is high (turning),
  because wheels slip most then. Borenstein & Feng 1996 (above) use a threshold on gyro-vs-odometry disagreement to
  switch.
- Addresses: translation error that builds up during spins (odometry ended 2.2 m off; much of that is likely turns).
- Effort: small. CPU: negligible. Risk: needs a rule for the translation during a spin (assume 0 while turning in place).
- Online calibration, newer: Okawara et al. 2024, "Tightly-Coupled LiDAR-IMU-Wheel Odometry with Online Calibration of a
  Kinematic Model for Skid-Steering Robots", arXiv 2404.02515. Same group, "...with an Online Neural Kinematic Model
  Learning via Factor Graph Optimization", arXiv 2407.08907, Robotics and Autonomous Systems vol. 187, 104929, 2025.
  Both are 3D-lidar systems for outdoor tunnels; abstracts say skid-steer kinematics change with slip and terrain and
  they learn or calibrate them online. Idea is useful, code is not drop-in (3D, GPU/heavier). Not for us now.

### 2.3 Slip detection
- Simple check, no paper needed: compare wheel yaw rate (from left/right speeds) with gyro yaw rate. A large gap
  means slip. Log it in the bags first. (This is an engineering suggestion, not a cited method.) Effort small, CPU nil.

## 3. Getting home without GPS

Our problem has two parts: (a) the estimate is wrong; (b) the "home" test trusts the wrong estimate. Part (b) is the
easy and important one. Fix idea: confirm home with the world, not with the estimate.

### 3.1 Start reference scan + relocalise at the end (recommended)
- What: at t=0 save 1-3 scans (or a small submap) as the "home keyframe", with the (0,0,0) pose. On the way back, when the
  estimate says "near home" (say within 1.5-2 m), match the live scan against the home keyframe with a global-ish matcher.
  The result is a pose of the robot relative to home. Use it to (i) correct the estimate as a loop closure, (ii) steer the last
  metre, (iii) declare "home" only if the match score is good.
- Matchers:
  - PL-ICP: Censi 2008, "An ICP variant using a point-to-line metric", ICRA. DOI 10.1109/ROBOT.2008.4543181. Fast, needs
    a start guess within roughly 0.3-0.5 m and 20-30 deg. We already use a point-to-line ICP in `core/slam.py`.
  - Correlative scan matching: Olson 2009, "Real-time correlative scan matching", ICRA. DOI 10.1109/ROBOT.2009.5152375.
    Brute-force search over x, y, yaw in a window on a likelihood grid. No start guess needed inside the window. It is
    the fallback when ICP has a bad guess. Window +-1 m, +-30 deg at 5 cm / 1 deg is a few million poses; use a
    coarse-to-fine grid (Cartographer does this, see 4.2). Python/Numpy cost: tens to hundreds of ms once at the end. OK.
  - Generalized-ICP: Segal, Haehnel, Thrun 2009, RSS. DOI 10.15607/RSS.2009.V.021. Not needed in 2D.
  - Review: Pomerleau, Colas, Siegwart 2015, "A Review of Point Cloud Registration Algorithms for Mobile Robotics",
    Foundations and Trends in Robotics. DOI 10.1561/9781680830255 (Crossref).
- Caveat: lidar is blind behind (220 deg front). When the robot comes home facing a different way than it left, it may not
  see what it saw at the start. Mitigation: save the home scan after a slow on-spot sweep at the start (it covers the
  front 220 deg in 2 headings, so almost all around), or turn around at the end and match.
- Addresses: "assumes current point is start", ends 0.45-1 m off, false "home".
- Effort: medium (about 100-200 lines + a test on the bags). CPU: low (one match). Risk: symmetric rooms and long
  corridors give a wrong match; so require a score gate and agreement with the estimate within a limit; if it fails, say
  "not confirmed" and keep looking, do not declare home. Related to DECISIONS C "closures against the oldest keyframe"
  (rejected in scene 2 in the simulator); here the purpose is different: a one-time final verification with a score gate,
  on real data with the 2D 220-deg lidar instead of a 60-deg camera. Test on bags before live.

### 3.2 Place recognition (Scan Context etc.)
- Kim & Kim 2018, "Scan Context: Egocentric Spatial Descriptor for Place Recognition Within 3D Point Cloud Map",
  IROS. DOI 10.1109/IROS.2018.8593953. Scan Context++ (Kim, Choi, Kim, T-RO 2022, DOI 10.1109/TRO.2021.3116424).
  Both are for 3D lidar.
- 2D lidar scans carry little information for place recognition; Millane et al. 2019, "Free-Space Features: Global
  Localization in 2D Laser SLAM Using Distance Function Maps", arXiv 1908.01863 say so in the abstract and propose a
  2D feature method. In a small area with one start place, we already know which place we want. So we do not need
  place recognition, we need verification (3.1). Rank low.

### 3.3 AMCL-style particle localisation on our own map
- AMCL = Monte Carlo localisation: Dellaert, Fox, Burgard, Thrun 1999, ICRA, DOI 10.1109/ROBOT.1999.772544; Thrun, Fox,
  Burgard, Dellaert 2001, "Robust Monte Carlo localization for mobile robots", Artificial Intelligence, DOI
  10.1016/S0004-3702(01)00069-8. Nav2 `nav2_amcl` is in Foxy (navigation2 present in the distribution file).
- Use: freeze the map built so far, then localise on the way home. It helps when the map is good but the pose is lost.
  But our map has doubled walls; AMCL against a smeared map is not better than the scan-to-map matching we already do.
  Effort medium-high. CPU medium (particles x beams in Python is heavy; Nav2 AMCL in C++ is fine). Rank low-medium.

### 3.4 Snapshot / visual homing
- Idea: remember a view at home and steer to match it. With a front-only 2D lidar the "view" is the start scan, which is
  3.1 again. A camera exists on LIMO Pro but we reject cameras here (DECISIONS C: camera ORB loop check gave no gain).
  Do not do.

### 3.5 Fiducial at home (AprilTag) -- for measuring, optionally for homing
- Olson 2011, "AprilTag: A robust and flexible visual fiducial system", ICRA. DOI 10.1109/ICRA.2011.5979561.
- A tag on the wall at the start gives an independent "am I home" signal. Use first for MEASUREMENT (section 6). As
  navigation help it is a different, simpler system and may be seen as a cheat for the project; owner to decide.

## 4. Established 2D SLAM for comparison

Check against DECISIONS C: those rejected items are about our own SLAM tuning in the simulator. Replacing the whole front
end for a comparison was not tried and is allowed by the "different front end" lesson (DECISIONS C last lines).

| Package | Drift / loop closure | CPU | ROS 2 Foxy |
|---|---|---|---|
| slam_toolbox (Macenski & Jambrecic 2021, JOSS, DOI 10.21105/joss.02783) | Karto-style scan matching + pose graph, loop closure on/off (`do_loop_closing`), Ceres solver (SPARSE_NORMAL_CHOLESKY), correlation search window, `minimum_travel_distance/heading` | README says it maps very large spaces with reasonable CPU on a low-power 7th-gen i7; Jetson numbers UNVERIFIED | Yes: 2.4.1-1 in Foxy distribution file |
| Cartographer (Hess, Kohler, Rapp, Andor 2016, ICRA, DOI 10.1109/ICRA.2016.7487258) | Local scan-to-submap matching (Ceres), branch-and-bound loop closure, optional online correlative matching, odometry + IMU weights | Heavier; real-time on laptop-class CPU; Jetson numbers UNVERIFIED | Yes: cartographer 1.0.9001-1, cartographer_ros 1.0.9003-1 |
| GMapping (Grisetti, Stachniss, Burgard 2007, T-RO, DOI 10.1109/TRO.2006.889486) | Rao-Blackwellised particle filter, no explicit loop closure; relies on odometry | CPU grows with particles | No `gmapping` in the Foxy distribution file (I grepped it). Community port UNVERIFIED |
| Hector SLAM (Kohlbrecher et al. 2011, SSRR, DOI 10.1109/SSRR.2011.6106777) | Scan-to-map matching only, no odometry, no loop closure; assumes high-rate lidar, slow motion | Light | Not in Foxy distribution file. Port UNVERIFIED |

Notes:
- slam_toolbox in localization mode can take an initial pose, and its README (checked) says "Start By Dock" matches
  the first scan against the first node: close to our "home keyframe" idea (3.1).
- Slam_toolbox docs state localisation "needs high quality odometry" and tuning. Same dependence as ours.
- Hector assumes fast scans (the paper used 40 Hz Hokuyo, from memory, UNVERIFIED) and no turning faster than the
  scan rate allows. Our 10 Hz lidar is a bad fit.
- Recent 2D lidar-inertial-wheel system for comparison: 2DLIW-SLAM, Zhang et al. 2024, arXiv 2404.07644. Abstract:
  tightly coupled 2D lidar + IMU + wheel front end, line features, global feature-point loop closure; says lower trajectory
  error than Cartographer and better in degenerate cases. Code availability UNVERIFIED.
- How to compare without risk: run slam_toolbox/Cartographer OFFLINE on the recorded bags (`runs/limo_*/bag`), on a
  laptop/WSL with ROS 2 Foxy, and measure the same return error. If one gets about 0.2 m where ours gets 0.45-1 m, then
  consider replacing the front end. If they also fail, the cause is the data (spinning, gyro), not our code.
- Risk: this is not "our system" (LIMO_ROS2_PORT.md said replacing our stack with Nav2/Cartographer is not
  recommended). So use only as a reference and a yardstick.

## 5. Control-loop latency and dropped scans

- Our loop: p95 153 ms, 997 overruns out of 1271 steps, 10 Hz lidar. If a step takes 150 ms, one scan is skipped or two
  are used at once. SLAM then matches scans 0.2 s apart. At 0.5 rad/s that is 5.7 deg of extra rotation per match (calc),
  larger than most ICP gates and bigger than the 3 deg yaw-disagreement gate listed in ARCHITECTURE.md.
- Good practice (general ROS practice, not one paper):
  1. Use the message header stamp, not "now". Pair each scan with the gyro/odom value at the SAME stamp (interpolate
     between IMU samples). We currently sum the gyro between loop steps (`take_gyro_dyaw`), so scan-to-yaw pairing is only
     as good as the loop.
  2. Process every scan: queue them in order in a SLAM thread. Do not let planning or recording block it.
  3. Put recording (bag, PNG, JSON) in a separate process or thread. The bag was recorded in the same Python run (`--record`).
     The p95 90-206 ms with recording on points at this.
  4. Python threads share the GIL. For CPU-heavy parts use numpy/Numba (already used in grid) or a separate process.
  5. Deskew: for each scan, rotate its points by the yaw change over the sweep (use gyro). Simple in 2D.
  6. Slow down turning: cap angular speed (we cap at 0.8 rad/s); lower to about 0.3-0.4 rad/s during scans that are
     used for matching, or skip matching while |w| is high. This is the cheapest test.
- ROS 2 design background: Macenski, Foote, Gerkey, Lalancette, Woodall 2022, "Robot Operating System 2: Design,
  architecture, and uses in the wild", Science Robotics, DOI 10.1126/scirobotics.abm6074. (Authors beyond the first
  three not shown in my Crossref check.) Response-time of ROS 2 chains: UNVERIFIED, no source opened.
- Effort: threading/recording split medium; deskew small; slow turns small. CPU: removing contention helps CPU. Risk:
  threading bugs; do with tests.

## 6. How to measure drift properly next time

1. Return error (primary metric): mark the start with tape (a cross plus an arrow for heading). After the run, measure
   the robot centre offset (x, y) and heading offset with a tape measure and a protractor. Repeat 5 times per scenario.
   Report mean and worst, not one run. (UMBmark idea: Borenstein & Feng 1996, DOI 10.1109/70.544770.)
2. Gyro scale test: put the robot on a marked line, command exactly N full turns in place slowly, check the final
   heading by the mark. Compare with the integrated gyro. Also log 60 s still to see bias.
3. Wheel yaw vs gyro yaw: in the bag, plot both. The gap is the slip.
4. Ground truth along the way: 4-6 tape marks on the floor at known spots (3 m apart). Pause at each; log the time; later
   compare with the estimate. Gives drift vs distance and vs turns.
5. AprilTag on the wall behind or beside the start (Olson 2011) plus a phone/camera on a tripod, or the robot camera. A tag
   gives pose to about centimetres at short range (the accuracy figure is my memory, UNVERIFIED). Use it only for scoring.
6. Metrics: absolute trajectory error and relative pose error (Sturm et al. 2012, "A benchmark for the evaluation of
   RGB-D SLAM systems", IROS, DOI 10.1109/IROS.2012.6385773); Kuemmerle et al. 2009, "On measuring the accuracy of SLAM
   algorithms", Autonomous Robots, DOI 10.1007/s10514-009-9155-6 (relative error between poses, no ground-truth map needed).
   For us: return error + RPE per metre + RPE per 90 deg turn.
7. Offline replay: our bags exist. Build a replay tool that feeds `/scan`, `/odom`, `/imu` with their stamps into the
   same agents (like `slam_replay` in the simulator, which the repo already has) and run: gyro-only yaw, gyro + scan,
   with/without deskew, with/without home verification. Multiple seeds are not needed (real data is fixed). Compare
   packages (slam_toolbox, Cartographer) on the same bags. CAUTION: replay will not show closed-loop effects such as the
   robot's motion changing; it is for the estimator only.
8. Log extra items next run: scan stamp vs receive time, IMU stamp, loop step times, commanded v/w, bumper stops, SLAM
   correction size per match (to see jumps), and the home-test decision with its distance.

## 7. Recent research (2023-2026), verified on arXiv API

All entries below were found in the arXiv API this session; abstracts read. I could not find many 2023-2026 papers
on 2D-lidar place recognition (queries returned only Millane 2019). I did not invent any.

| Paper | Why relevant | Use for us |
|---|---|---|
| B. Zhang et al., "2DLIW-SLAM: 2D LiDAR-Inertial-Wheel Odometry with Real-Time Loop Closure", arXiv 2404.07644 (2024) | Exactly our sensor set; tight coupling; loop closure by global feature matching; claims lower error than Cartographer | Reference design. Read for ideas on fusing wheel+IMU in a 2D front end. Code UNVERIFIED |
| T. Okawara et al., "Tightly-Coupled LiDAR-IMU-Wheel Odometry with Online Calibration of a Kinematic Model for Skid-Steering Robots", arXiv 2404.02515 (2024) | Skid-steer slip handled by online kinematic calibration | Idea only (3D) |
| T. Okawara et al., "...with an Online Neural Kinematic Model Learning via Factor Graph Optimization", arXiv 2407.08907; Robotics and Autonomous Systems 187:104929 (2025) | Learns skid-steer model errors online | Idea only; too heavy |
| M. Zhang et al., "Autonomous Exploration-Based Precise Mapping for Mobile Robots through Stepwise and Consistent Motions", arXiv 2503.17005 (2025) | Same task as ours: explore + precise map. Drive straight, rotate in place at junctions, retrace waypoints to trigger loop closure | Motion-style idea (section 1.5, 7.1) |
| M. A. Gonzalez-Santamarta et al., "VAULT: A Mobile Mapping System for ROS 2-based Autonomous Robots", arXiv 2506.09583 (2025) | ROS 2 EKF + sensors | Little for us (3D, GNSS) |
| A. Millane et al., arXiv 1908.01863 (2019, older) | 2D scans are poor for place recognition; free-space features | Explains why we verify against the start instead |

Suggested reading order: 2503.17005, then 2404.07644.
Search gaps: no verified 2023-2026 paper on "2D lidar motion distortion on rotation" or "return-to-start with scan
snapshot" was found. Possible keywords for the owner to try on Semantic Scholar / Google Scholar: "return to home 2D
lidar", "teach and repeat 2D lidar", "scan-to-keyframe relocalization". Teach-and-repeat (follow a route back using the
recorded map) is a related research area; I did not verify specific papers, so none are listed.

## 8. Ranked shortlist

Rank by (benefit on symptoms) / (effort). All need bag replay first, then a short live test.

1. **Measure first (section 6)**: gyro scale test, wheel-vs-gyro yaw gap, tape-mark return error, richer logging.
   Effort: 1-2 h, no code risk. Tells us which of the causes below is true.
2. **Do not trust the home test; verify with a start keyframe (3.1)**. PL-ICP then correlative fallback, score gate,
   "home confirmed" only on a good match. Fixes false "home" and gives the final correction. Effort medium, CPU low.
3. **Calmer turning and scan hygiene (sec. 1.5, 5)**: lower angular speed while scan-matching, avoid many tiny turns,
   deskew scans using gyro, pair gyro to scan stamp. Effort small-medium, CPU nil. Direct answer to doubled walls.
4. **Move recording and SLAM off the control loop (sec. 5)**: separate thread/process, process every scan. Effort medium.
   Reduces the 997 overruns. Risk: threading.
5. **Slip-aware translation (2.2)**: gyro-only heading (already), wheel translation weight down or zero during spins.
   Effort small. Helps the 2.2 m odometry error, which matters if SLAM falls back to odometry.
6. **Offline comparison with slam_toolbox, then Cartographer on the bags (sec. 4)**: yardstick only. Effort 0.5-1 day
   including Foxy setup on a laptop. CPU on Jetson UNVERIFIED.
7. **robot_localization EKF (2.1)**: standard, cheap, small gain. Do after 2-5 if we want covariances.
8. **AMCL on a frozen map (3.3)**: only if the map becomes clean. Low.
9. **Scan Context / other place recognition (3.2)**: not needed in a small space. Skip.
10. **Skid-steer learned kinematics (Okawara)**: research ideas, skip.

## Source check (how verified)
- Crossref API (title, authors, venue, year, DOI) for: Olson 2009; Kim & Kim 2018; Kim, Choi, Kim 2022; Hess 2016;
  Macenski & Jambrecic 2021; Mandow 2007; Yi 2009; Borenstein & Feng 1996 (two papers); Kuemmerle 2009; Grisetti 2007;
  Kohlbrecher 2011; Pomerleau 2015; Thrun et al. 2001; Dellaert et al. 1999; Macenski et al. 2022; Olson 2011; Sturm 2012;
  Segal 2009; Zhang, Kaess, Singh 2016; Censi 2008 (PL-ICP); Moore & Stouch; Zhang & Singh 2014 (LOAM).
- Not found on Crossref (429 rate limit): Konolige et al. 2010 SPA; I did not list it as a source.
- arXiv API (abstracts read): 2404.07644, 2404.02515, 2407.08907, 2503.17005, 1908.01863, 2506.09583.
- ROS facts: `ros/rosdistro` foxy `distribution.yaml` (slam_toolbox 2.4.1-1, cartographer 1.0.9001-1, cartographer_ros
  1.0.9003-1, robot_localization 3.1.2-1, navigation2 present; no gmapping or hector entries found by grep);
  slam_toolbox foxy-devel README; robot_localization foxy-devel docs; Cartographer configuration docs.
- Not read in full: all paper bodies except abstracts. Claims about paper content are limited to abstracts and titles.
- Pomerleau review: Crossref DOI shown as 10.1561/9781680830255 (book form); journal DOI 10.1561/2300000035 is from my
  memory, UNVERIFIED. Use the Crossref one.
