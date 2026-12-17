# 03 - Never get stuck: local planning, recovery, costmaps, narrow starts

Research only. No code changed. Date: 2026-12-17. Robot: AgileX LIMO Pro (322 x 220 mm, 220 deg front lidar, blind rear).
Source check: papers checked by Crossref / arXiv API on 2026-12-17; Nav2 pages read at docs.nav2.org/rolling.
Anything I could not check is marked UNVERIFIED. No performance numbers are invented. "CPU cost" is a rough guess, not measured.

## 0. The owner's idea, in one line

A driver looks left, right, front. If front is blocked, the driver turns, looks, maybe reverses a little, then picks a new way.
The robot must always have a next action that is safe and that gives new information. "Freeze" or "spin with no new view" must never be an end state.

## 1. What we think is going wrong (from PROGRESS.md and the 16 Dec run note)

| # | Failure seen | Likely root (hypothesis, not proven on data) |
|---|---|---|
| F1 | Freezes in front of a wall: forward refused, turns refused | Safety gates (bumper stop, turn check) can all say "no" at once, and no gate owns an "escape" action. |
| F2 | Spins left/right 80+ s (run 170020) | No dither detection and no memory of what was already tried; spin gives no new information. Bad camera fit made stops go 14 -> 330. |
| F3 | Start 0.4 m from wall: all targets unreachable | Hard 0.30 m (0.25 fallback) circular margin shuts the passage; the start cell may itself be inside the margin. |
| F4 | Stale marks box the robot in (people, cells too close to clear) | Marks are only removed by a ray that passes through them; cells inside sensor min range or behind the blind rear are never seen again. |
| F5 | Frontier says 0.48 m, A* says unreachable | Two different "passable" definitions (different margin, start handling, driven-floor rule or snapping). |

Note: the 0.30 m margin is a circle. The body is 0.22 m wide, so a straight drive along a wall needs only about 0.11 m + safety
on the wall side. The circle (0.195 m) is needed only when spinning on the spot. Using the worst case for everything is the biggest single cause of F3.

## 2. Q1 - Local planners / reactive layers

| Method | What it is | Fit for us | Addresses | Effort | CPU (Jetson, Python) | Risk |
|---|---|---|---|---|---|---|
| DWA | Sample (v, w) pairs inside the speed window the motors can reach; simulate short arcs; score by goal heading, clearance, speed. Fox, Burgard, Thrun 1997. | Good. Simple. Includes v=0 with w!=0 (spin) and can score each arc with the true rectangle. | F1, F2 | medium | low if arcs are few (tens) and footprint cells are precomputed | Local minima at concave walls; needs a global path or goal; our slow speed (0.15 m/s) means short horizon is enough |
| TEB | Elastic band of timed poses optimised as a sparse graph (Rosmann et al.). Has an oscillation-recovery option in the ROS package. | Strong on paper, but heavy (g2o-style solver, C++). Not practical in pure Python. | F2 | high | high | Porting cost; tuning |
| MPPI (Nav2 controller) | Sample thousands of noisy control sequences, weight by cost (critics), average. Williams et al. 2016/2017. | Best quality, but sampling count drives CPU. On CPU-only Jetson with Python it is too heavy. Nav2 has it in C++ (needs ROS 2 Nav2 stack). | F1, F2 | high | high | Not needed at 0.15 m/s |
| VFH / VFH+ | Polar histogram of obstacle density; choose a free sector near the goal direction. Borenstein & Koren 1991; Ulrich & Borenstein 1998. | Good fit for a 2D lidar. Cheap. Gives "which sectors are free" directly - this is the driver's "look left/right/front". Blind rear = sectors marked UNKNOWN. | F1, F5 | low-medium | very low | Can oscillate between two valleys; needs hysteresis |
| ND (Nearness Diagram) | Classifies the situation (e.g. free gap, narrow gap, no gap) and applies a rule per situation; built for "troublesome scenarios" - narrow, cluttered. Minguez & Montano 2004. | Best conceptual match for "close to a wall / narrow start". Rule-based = easy to read and debug. | F1, F3 | medium | very low | Less documented than DWA; still needs a global goal |
| Bug algorithms | Go to goal; on contact follow the wall; leave when closer. Lumelsky & Stepanov (Bug1/Bug2). | As a last-resort "wall-follow escape" only. Complete in theory for a point robot with exact sensing; in practice noisy. | F1, F2 | low | very low | Slow; loops in noisy maps |
| Potential fields | Goal attracts, obstacles repel. Koren & Borenstein 1991 show inherent limits: local minima, no passage between close obstacles, oscillation in narrow corridors. | Do NOT use as the main layer. Exactly our F2 and F3. | - | - | - | Known to fail in our failure modes |

Pick for a slow CPU-only diff-drive with a blind rear: **VFH+/ND-style sector reasoning as the reactive layer + a tiny DWA-style arc scorer**, both using the rectangle. Skip TEB and MPPI.
Reason: the 20 Hz loop already hits p95 90-206 ms on the robot with `--record` (run note), so anything heavy is risky.

## 3. Q2 - Recovery and escape behaviours

### 3.1 What Nav2 does (read on docs.nav2.org, rolling)
- Behavior tree with recovery nodes. The "Navigate To Pose" tree retries the whole task several times (the page says 6) and has sub-tree recoveries:
  planner fails -> clear global costmap; controller fails -> clear local costmap; then system-level recovery (spin, wait, back up).
  URL: https://docs.nav2.org/rolling/getting_started/nav2_behavior_trees/trees/nav_to_pose_recovery/
- `ClearCostmapAroundRobot`: clears a square around the robot (default side 1.0 m); rest kept.
  URL: .../configuration_guide/core_servers/bt_plugins/actions/ClearCostmapAroundRobot/
- `Spin` (default 1.57 rad, 10 s allowance), `BackUp` (default 0.15 m at 0.025 m/s, 10 s allowance), `IsStuck` condition ("robot is not progressing").
- Progress checker: robot must move `required_movement_radius` (default 0.5 m) within `movement_time_allowance` (default 10 s), else the controller fails and recovery starts.
  URL: .../controller_server/controller_server_plugins/simple_progress_checker/
- Collision Monitor: a separate safety node that bypasses the costmap and planner; polygons around the robot trigger stop / slow down; fed directly by sensors.
  URL: .../core_servers/collision_monitor/
- Our `core/recovery.py` (clear nearby lidar marks -> spin 360 -> return home) is already the Nav2 pattern. What Nav2 adds that we lack: (a) a **stuck condition that is separate from a goal**, (b) **BackUp**, (c) **retry count with different actions each time**, (d) the safety monitor is separate from planning (so a stop does not erase the plan).

### 3.2 Stuck and dither detection (ideas)
- Progress must be measured as **useful change**: moved >= X m, OR new free area seen, OR heading changed and a new sector became free. Spinning in place with no new area = no progress. (Idea; not from a paper.)
- Dither (left-right-left): count sign flips of angular command in a window; 3 or more flips in about 10 s means "commit": hold one direction for a minimum time (hysteresis). TEB has an `oscillation_recovery` switch for the same problem
  (checked in `teb_local_planner` cfg file on GitHub, melodic-devel: it exists; details of its algorithm: UNVERIFIED).
- Keep a **ledger of tried actions** per stall episode (cleared marks, spun, turned left, turned right, retraced). Never repeat the same action twice without a change in the map hash or pose by more than 0.25 m. Escalate through the ladder.

### 3.3 Reversing with a blind rear
Current code forbids reversing (correct after the walking-person touches). Better options, in order of safety:
1. **Turn to look first.** Spin 90-180 deg (after the turn check) so the lidar's 220 deg front field covers the old rear. Then drive forward. This is the owner's "turn back and check". It makes the rear no longer blind. Effort low (the spin machinery exists).
2. **Retrace the driven corridor.** The robot's own breadcrumb path is a known-safe strip at the time it drove it. Allow a short, slow reverse (<= 0.3 m per move, slow speed) only inside that strip, only if nothing new has appeared in the rear map since, and always followed by a look-around spin. Effort medium. Risk: person walked in behind (this is what touched the mock). Mitigate with a hard cap on distance and time, and the bumper.
3. Never plain reverse into unknown cells.
Nav2's BackUp uses a very small speed (0.025 m/s default) and short distance (0.15 m) - same spirit: tiny, bounded.

## 4. Q3 - Costmap design

- Layered costmaps (Lu, Hershberger, Smart 2014): static layer + obstacle layer + inflation layer, each updates its own bounds and a master merges. Lets us keep the camera layer separate from the lidar layer, with different clearing rules. We already have this idea ("camera layer").
- **Inflation with graded cost vs hard margin.** Nav2 inflation: lethal inside the inscribed radius, then exponential decay with `cost_scaling_factor` (default 10.0); the planner prefers the middle but is **not forbidden** to go near. Page says it places lethal cost within the robot's fully inscribed radius "even if a robot is non-circular".
  URL: .../costmap_plugins/inflation/
  For us: lethal = footprint collision (hard). Everything between 0.11 and ~0.40 m = cost, not wall. Then a start 0.4 m from a wall is simply "a bit expensive", never "unreachable". (Addresses F3, effort low-medium, CPU: same as now.)
- **Clearing.** Nav2 obstacle layer: raytrace clearing with `raytrace_max_range` (default 3.0 m) and `raytrace_min_range`, and `footprint_clearing_enabled` (default true) which clears occupied cells under the robot footprint. We did the footprint idea (driven floor passable).
  `observation_persistence` (default 0.0 s): buffer length of observations.
  URL: .../costmap_plugins/obstacle/
- **Stale marks (F4).** Ideas:
  1. Confidence per cell: a mark needs 2-3 hits before it blocks; each miss (ray passes through) reduces it. Log-odds style is standard in occupancy grids. Effort low.
  2. **Time-to-live for marks that cannot be re-observed**: cells inside lidar min range, camera min range (~0.25 m), or the blind rear. After TTL (e.g. tens of seconds, tune on data) they fall to "unknown-but-not-blocking" for planning, yet still count as blocking for the bumper/turn check if the bumper or the live scan sees them. Risk: forgetting a real chair leg. Use only where the sensor is blind AND the robot has moved away from the mark.
  3. **Dynamic obstacle handling.** A mark that appears and disappears within seconds, or moves between scans (person), should be a "moving" flag and decay fast; a wait action (stand still 3-5 s) is often enough. Nav2 BT text says retries allow "crowding from people" to pass. (Wait-and-retry idea is verified in the tree page text; our decay constants are design choices, not from a paper.)
  4. Camera layer: only marks seen in the valid range (>= min range) are added; when the robot's current pose would put the cell inside min range, do not let that cell block spin/escape planning unless the bumper confirms it.
- Which obstacles block what: separate three classes - hard (bumper/contact or high confidence), soft (graded cost), forgotten (TTL). One class for all is how we got boxed in.

## 5. Q4 - One truth for "reachable" (F5)

Best practice (Nav2 and move_base alike): there is **one costmap**; planner, controller and goal checking read the same grid, and goal tolerance is explicit (Smac has `tolerance`, default 0.25).
For us:
1. Build ONE function: `traversable_grid = f(map, camera layer, driven floor, margin policy)`, called once per planning cycle.
2. Run ONE Dijkstra/wavefront from the robot over that grid, with a **start-snap rule** (if the start cell is blocked, start from the nearest passable cell within ~0.3 m, same rule everywhere).
3. Frontier "GeoDist" = that field value. The path to a target = descent on that same field (A* is not needed for the path, only for speed).
   Then "GeoDist 0.48 m but unreachable" cannot happen: both read the same field.
4. Add a runtime assert / log line: if the frontier agent proposes a target and the path from the same field is empty, log the two masks' difference. Free debugging.
Effort: medium (touches `frontier_agent.py` and `planner.py`). CPU: lower than now (one field instead of two searches). Risk: moves old behaviour; test on the saved bag of run 164745.
To find the current difference, diff the two masks on the saved map of 164745 at t=35-40 s (candidates: margin 0.30 vs 0.25, PASSABLE driven floor, start snapping, unknown handling).

## 6. Q5 - Narrow passages, starts next to a wall

- **Footprint-aware checking.** Instead of a circle, test the rectangle at the heading. Precompute, for ~16 headings, the list of grid cell offsets the 0.322 x 0.220 rectangle covers. A pose is valid if no occupied cell hits those offsets. Cheap in numpy.
  Note the isotropic-inflation problem is recognised in current work: SCAN-Planner (2026, see section 8) says local planners that use isotropic inflation are conservative in tight spaces and uses a yaw-aware footprint.
- **Two radii.** Plan translation with the small radius (half width 0.11 m + about 0.05 safety). Require the big radius (0.195 m spin circle) only at cells where the path asks for a turn on the spot, and let the turn be done at the nearest cell that has it. This alone should open the 0.41 m wall start. Effort low-medium. Risk: need to be sure heading while driving stays aligned to the path.
- **SE(2) planning (x, y, theta).** Hybrid A* (Dolgov, Thrun et al. 2009; Nav2 Smac Hybrid) and state lattices (Pivtoraiko, Knepper, Kelly 2009; Nav2 Smac Lattice) check the rectangle per heading. For a diff-drive that can rotate in place, a simple 3D A* with turn-in-place edges is enough; Reeds-Shepp / curvature limits are for car-like robots. Nav2 Smac Hybrid page: "cost-aware Hybrid-A* ... motion primitives"; `minimum_turning_radius` default 0.4, `allow_unknown` default true, `tolerance` default 0.25.
  Whether Smac checks the footprint per heading: I believe yes (Macenski et al. 2023 survey) - UNVERIFIED in the text I read.
  Effort high in Python; CPU medium-high (grid x 16 headings). Only if two radii is not enough.
- **Escape mode when the start is inside inflation.** Compute the distance transform of obstacles. If the robot cell is below the hard margin, do not plan to a goal first: move along the **gradient of increasing clearance** to the nearest cell above the margin (or to the best nearby cell), at low speed, with the rectangle check. Then plan normally. Nav2 has no special rule: Smac fails if the start is lethal, and relies on the recovery tree (clear costmap, back up). So this is our own design, not a published method. Effort low-medium.
- Quick evidence we should compute before any change: for runs 164553, 164745, 164921 compute the distance to the nearest mark at the start cell and the reachable area at margins 0.20 / 0.25 / 0.30. If at 0.20 the area opens, the margin is the cause.

## 7. Ranked shortlist mapped to failures

Rank by (benefit / effort), highest first.

| Rank | Idea | Fixes | Effort | CPU | Why first |
|---|---|---|---|---|---|
| 1 | One shared traversable grid + one field for frontier and A*, same start-snap (Q4) | F5, helps F3 | medium | down | Removes a class of "unreachable" bugs; easy to assert |
| 2 | Two radii (travel 0.11 + margin, spin 0.195 only at turn spots) and graded cost instead of hard 0.30 (Q3, Q5) | F3, F1 | low-medium | same | Direct cause of wall starts |
| 3 | Escape-from-inflation step at start and whenever pose is below hard margin (Q5) | F3, F1 | low-medium | very low | Gives the robot a legal move when everything is "too close" |
| 4 | Stuck ledger + dither hysteresis + "progress = new info" (Q2) | F2 | low | very low | Stops 80 s spins |
| 5 | Turn-to-look (spin to uncover blind rear) before any reverse; short retrace only inside driven corridor (Q2) | F1, F4 | low (look), medium (retrace) | low | Matches the car-driver model |
| 6 | Mark confidence + TTL for unobservable cells + moving-mark decay + wait-and-retry (Q3) | F4 | medium | low | Needs tuning on bags; risk of forgetting real obstacle |
| 7 | VFH+/ND-style sector reasoning as reactive layer (look left/right/front, gap choice by clearance) (Q1) | F1, F2 | medium | very low | Gives the "never no answer" structure |
| 8 | Bug-style wall-follow as last resort before "return home" (Q1) | F1, F2 | low | very low | Cheap net under everything |
| 9 | DWA arc scorer with rectangle | F1, F2 | medium | low | Only if 7 is not enough |
| 10 | SE(2) 3D A* / Smac-style | F3 | high | medium-high | Only if 2 is not enough |
| - | TEB, MPPI, potential fields | - | - | - | Not suited (CPU, or known local-minima failure) |

Per failure: F1 -> 3, 5, 7, 8. F2 -> 4, 5, 8. F3 -> 2, 3, 1. F4 -> 6, 5. F5 -> 1.

## 8. Recent research (2023-2026)

Checked on arXiv API on 2026-12-17 (title, authors, year, id from the API; I read the abstract only, not the full papers). Relevance notes are mine.
Honest limit: arXiv queries for "limited field of view" navigation in 2023+ returned nothing useful; the only hit was 2021 (out of range). So that topic is the thinnest below.

Local planning in clutter / many local minima
1. O. de Groot, L. Ferranti (+co-authors), "Globally Guided Trajectory Planning in Dynamic Environments", 2023, arXiv:2303.07751. https://arxiv.org/abs/2303.07751
   Receding-horizon local planners get stuck in one of the left/right passing behaviours; they find several locally optimal trajectories by topology. Relevance: our dither (F2) is a "which side" problem; idea = keep both options and commit with hysteresis.
2. O. de Groot, L. Ferranti (+co-authors), "Topology-Driven Parallel Trajectory Optimization in Dynamic Environments", 2024, arXiv:2401.06021. https://arxiv.org/abs/2401.06021
   Says nonconvex local optimisers frequently switch between local minima, causing inefficient and unsafe motion; plans multiple distinct trajectories in parallel. Relevance: same as above, explains left-right switching.
3. F. Rastgar, H. Masnavi (+co-authors), "PRIEST: Projection Guided Sampling-Based Optimization For Autonomous Navigation", 2023, arXiv:2309.08235. https://arxiv.org/abs/2309.08235
   Says local planners get trapped in poor minima when no feasible global path guides them; explores several homotopies, gradient-free. Relevance: confirms that a guide path is needed; heavy for us.
4. H. Zheng, Z. Chen (+co-authors), "SCAN-Planner: Spatial Collision-Aware Local Planning for Route-Guided Long-Range Quadruped Navigation", 2026, arXiv:2606.19555. https://arxiv.org/abs/2606.19555
   Says isotropic inflation makes local planners conservative in tight spaces; uses a yaw-aware twin-cylinder footprint for the elongated body. Relevance: supports our "two radii / rectangle" point (Q5). It is a quadruped 3D system, not directly portable.

Deadlock / local-minimum escape
5. Y. Gu, X. Zhang (+co-authors), "Local-Minimum Escaper: Programmatic Subgoal Generation for Robust Navigation in Unknown Environments", 2026, arXiv:2609.38928. https://arxiv.org/abs/2609.38928
   Explicit hierarchical framework that generates and reasons about subgoals to leave local-minimum regions; contrasts with DRL that learns recovery implicitly. Relevance: closest to our "escape" need; a rule-based subgoal idea we could copy in spirit (pick a subgoal beyond the trap using the known map). I read only the abstract.
6. R. Zheng, S. Li (+co-authors), "Deadlock-Free Collision Avoidance for Nonholonomic Robots", 2023, arXiv:2305.04511. https://arxiv.org/abs/2305.04511
   Multi-robot, QP based; introduces "heading oscillation avoidance for differential-drive robots". Relevance: only the oscillation part (F2); the multi-robot method itself is not our setting.

Limited field of view
7. No verified 2023-2026 paper found by my queries. Older: "DRQN-based 3D Obstacle Avoidance with a Limited Field of View", 2021, arXiv:2108.05962 (out of range, deep RL, not a fit for CPU-only). Treat any claim like "FOV-aware planners keep a memory map of the blind area" as general practice, UNVERIFIED as a cited method.

Also verified but older (context): Macenski et al., "The Marathon 2: A Navigation System", 2020, arXiv:2003.00368 (https://arxiv.org/abs/2003.00368);
Macenski, Moore, Lu, Merzlyakov, Ferguson, "From the Desks of ROS Maintainers: A Survey of Modern & Capable Mobile Robotics Algorithms in the Robot Operating System 2", 2023, arXiv:2307.15236 (https://arxiv.org/abs/2307.15236).
The survey is the best single place to read Nav2 planner/controller/recovery choices; I confirmed it exists and its title, not its contents.

## 9. "Car driver" decision loop (description only)

Runs every cycle, always returns an action. Order = safest first. Any step that finds the way clear ends the loop for this cycle.

1. **Look.** Build free/blocked sectors in front (VFH-style) from the live scan and camera. Mark the blind rear as UNKNOWN (remembered map only). Check pose: is the robot already below the hard margin? If yes, go to step 6 first.
2. **Go forward** along the planned path if the sector toward the next waypoint is free for the stopping distance and the rectangle check passes.
3. **Nudge.** If forward is blocked but a side gap is free: turn toward the side with more clearance (ND-style choice), with hysteresis so we do not flip every cycle. Move only the corner that moves away from the wall (directional turn check).
4. **Look around.** If no side gap: turn on the spot in the safe direction to reveal the blind rear and new sectors. This is the driver's "turn back and check". Record what became visible. If nothing new is seen, count it as no progress.
5. **Re-plan with a softer map.** Same single traversable grid, but graded cost instead of hard margin; marks that cannot be re-observed use their TTL; moving marks are ignored and we wait a few seconds. Pick the next-best frontier, not the same blacklisted one.
6. **Escape.** If still blocked or too close: move up the clearance gradient to the nearest cell above the hard margin. If the only way is backward, retrace the driven corridor a short, slow distance (<= 0.3 m), then do step 4.
7. **Wall-follow.** If steps 1-6 fail twice: follow the nearest wall (Bug-style) on the side we came from, then leave when the goal direction is free.
8. **Return home / stop safely.** If the ledger shows all of the above tried and no progress for the allowance, return along breadcrumbs; if that fails too, stop and report why (which gate refused what).

Always on, in parallel:
- **Progress ledger:** time, distance moved, new area seen, actions tried. Same action not repeated without a changed state.
- **Dither guard:** 3 sign flips of turn command in about 10 s -> hold one direction for a minimum time.
- **Safety monitor** (separate from planning, Collision-Monitor style): can stop motion but never erases the plan or the ledger, and always leaves at least one legal motion (turn away from the blocked corner) so the robot is never frozen by safety alone.
- **Explainable refusal:** every refusal logs which gate and which cells, so the next run can be debugged from the bag.

## 10. What to measure before building (data from the bags)

1. For the three wall-start runs: distance to nearest mark at the start; reachable area at margins 0.20 / 0.25 / 0.30 (settles F3).
2. Diff the frontier mask and planner mask at run 164745, t=35-40 s (settles F5).
3. For run 170020 and 160340: which gate refused each cycle (bumper, turn check, camera marks) and the age of the marks that blocked (settles F1, F4).
4. Count turn-direction sign flips in 170020 (settles F2).
5. Loop timing: p95 90-206 ms vs 50 ms step. Cost any new check against this before adding it.

## 11. Sources list (all checked unless stated)

- Fox, Burgard, Thrun, "The dynamic window approach to collision avoidance", IEEE Robotics & Automation Magazine, 1997. doi:10.1109/100.580977
- Borenstein, Koren, "The vector field histogram - fast obstacle avoidance for mobile robots", IEEE Trans. Robotics and Automation, 1991. doi:10.1109/70.88137
- Ulrich, Borenstein, "VFH+: reliable obstacle avoidance for fast mobile robots", IEEE ICRA 1998. doi:10.1109/robot.1998.677362
- Minguez, Montano, "Nearness Diagram (ND) Navigation: Collision Avoidance in Troublesome Scenarios", IEEE Trans. Robotics and Automation, 2004. doi:10.1109/tra.2003.820849
- Koren, Borenstein, "Potential field methods and their inherent limitations for mobile robot navigation", IEEE ICRA 1991. doi:10.1109/robot.1991.131810
- Lumelsky, Stepanov, "Path-Planning Strategies for a Point Mobile Automaton Moving Amidst Unknown Obstacles of Arbitrary Shape", in Autonomous Robot Vehicles, Springer 1990 (Crossref listing). doi:10.1007/978-1-4613-8997-2_27
- Rosmann, Feiten, Wosch, Hoffmann, "Efficient trajectory optimization using a sparse model", ECMR 2013. doi:10.1109/ecmr.2013.6698833. (The original TEB paper, ROBOTIK 2012, I did not find in Crossref: UNVERIFIED.)
- Williams, Drews, Goldfain, Rehg, Theodorou, "Aggressive driving with model predictive path integral control", IEEE ICRA 2016. doi:10.1109/icra.2016.7487277
- Williams, Wagener, Goldfain, Drews, "Information theoretic MPC for model-based reinforcement learning", IEEE ICRA 2017. doi:10.1109/icra.2017.7989202
- Lu, Hershberger, Smart, "Layered costmaps for context-sensitive navigation", IEEE/RSJ IROS 2014. doi:10.1109/iros.2014.6942636
- Dolgov, Thrun, Montemerlo, Diebel, "Path Planning for Autonomous Driving in Unknown Environments", Springer Tracts in Advanced Robotics, 2009 (Crossref; the well-known Hybrid-A* paper is Dolgov et al. 2010 IJRR "Path planning for autonomous vehicles in unknown semi-structured environments": UNVERIFIED here). doi:10.1007/978-3-642-00196-3_8
- Pivtoraiko, Knepper, Kelly, "Differentially constrained mobile robot motion planning in state lattices", J. Field Robotics, 2009. doi:10.1002/rob.20285
- Macenski et al., "The Marathon 2: A Navigation System", arXiv:2003.00368, 2020 (IROS 2020: venue UNVERIFIED)
- Macenski, Moore, Lu, Merzlyakov, Ferguson, arXiv:2307.15236, 2023 (title confirmed; author list and venue from memory: UNVERIFIED)
- Nav2 docs (rolling), pages named in sections 3-6: https://docs.nav2.org/rolling/
- teb_local_planner config (oscillation_recovery exists): https://github.com/rst-tu-dortmund/teb_local_planner (melodic-devel, cfg/TebLocalPlannerReconfigure.cfg)
- Recent arXiv items 2303.07751, 2401.06021, 2309.08235, 2606.19555, 2609.38928, 2305.04511 (section 8; abstracts read, full texts not).
