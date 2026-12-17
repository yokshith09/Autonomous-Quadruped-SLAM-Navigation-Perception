# 02. Exploration under a time budget: when to return, why exploration ends early

Research only. No code was changed. Date: 2026-12-17.
Scope: LIMO Pro, 180 s missions, `agents/frontier_agent.py`, `core/planner.py`, `ros2_main.py`.

## 0. What our code does today (read from the repo)

- Return rule (`ros2_main.py` ~L543-550): `need = 20 s + dist_home / (0.6 * MAX_V)`. When `t > max_time - need`, set `frontier.force_return = True`.
  Distance is straight-line from the SLAM pose to the start.
- At `--max-speed 0.15`, 0.6*v = 0.09 m/s. At 5 m from home, need = 20 + 55 = 75 s. In a 180 s mission the robot is told to go home at t = 105 s.
  At 8 m from home, need = 109 s, return starts at t = 71 s. So the return is not "dominating" by a bug. The formula is simply very pessimistic at low speed (0.15 m/s).
  (My own arithmetic from the formula above, not a measured number.)
- Second ending: `MISSION_COMPLETE` when no candidate frontier is reachable (`frontier_agent.py` ~L624-627, "N frontier(s) left, none reachable").
  This needs more than 400 finite cells in `view_map`. Then the robot goes home.
- Failed frontiers are retired: after 2 failures within 0.6 m (`FAIL_RADIUS_M`), a place is retired (`_retire_committed(limit=2)`, `_is_blacklisted`).
  In the code I read I found no expiry for retired places. Only the recovery step "failed targets forgiven" clears them. Please confirm in `SpatialMemory`.
- Simulator loop (`main_agentic.py` ~L412) prints "No reachable frontiers left; continuing until max_time". The robot loop (`ros2_main.py`) does not. They differ.
- Run table `docs/results/limo_robot_runs_2026-12-16.md`:
  - 164553: ended 57.3 s, 1.99 m driven. 164745: "no candidate left" at 68.0 s, 3.15 m. 164921: 73.5 s, 2.07 m.
  - All three started with a wall 0.39-0.41 m beside the robot. Almost all frontiers had `GeoDist: infm` from the first seconds.
  - Note: in these runs the early end was NOT the time-budget return. It was "none reachable" plus recoveries (clear, spin, return). So the owner's feeling "return dominates" has two different causes. Separate them.
  - Open places (163003, 164048, 165055) ran 111-166 s, drove 11-19 m, and ended "back at start" before 180 s. Here the budget rule or "explored" did end it. 165055 ended at 147.7 s.

Plain summary of the two causes:
1. Early end in tight starts = reachability bug/limit (clearance margin, blacklist, planner/frontier mismatch). Not a budget problem.
2. Early return in open places = our return rule is conservative, and exploration stops once the frontier list is empty.

## 1. How published planners decide WHEN to return

Verified sources are listed in section 7. Where I could not open a paper, I say so.

### 1.1 Most of the famous planners do not return at all (important finding)
- FUEL (Zhou et al., 2020, arXiv 2010.11561): I read the ar5iv text. Exploration ends when no frontier remains. It does not handle return to start.
  Its global tour is open-loop: the cost back to the current viewpoint is set to zero. Frontier cost is a time lower bound (path length / v_max, or yaw change / max yaw rate), plus a motion-consistency penalty.
- explore_lite (ROS, m-explore): the ROS 2 port README mentions `return_to_init` (go back to the initial pose after exploration). I could not read the other parameters; the wiki gave "Access Denied". Parameter names `potential_scale`, `gain_scale`, `min_frontier_size`, `progress_timeout` are from my memory: UNVERIFIED. Check `explore/config/params.yaml`.
  Idea from memory (UNVERIFIED): frontier cost = potential_scale * distance - gain_scale * size. It also blacklists frontiers that make no progress for `progress_timeout`.
- So the common pattern is: explore until done, then return as a separate last phase. This matches our "(b)" and is simple.

### 1.2 Budget-aware formulations (relevant to us)
- FIG-OP (Peltzer et al., 2022, arXiv 2203.06316): exploration on a FIXED TIME BUDGET as an orienteering problem. Path cost must satisfy sum of action costs <= a_max. It replans in receding horizon.
  Key trick: each node's reward is `F(a) * IG`, with `F(a) = 1 + k1 * S((a - k2)/k3)`, S = sigmoid. Information gain close in time is inflated up to about 2x, so new area is found early and not postponed.
  Settings used: k1 = 1, k2 = 50, k3 = 10. Results (5 simulated runs): FIG-OP 4577 m2 in 30 min (maze); greedy 4646; OP 3822. In the subway scene FIG-OP reached 95 % coverage fastest (12.07 min vs greedy 14.64).
  So greedy is nearly as good in a maze. The gain is not huge, and the paper has no return-to-start constraint (I checked the text; the only return is a field-test note about lost communication).
  Why it fits: it is the closest match to "use the whole time budget, explore more area". Effort to apply: medium (we do not need the full orienteering solver; see 1.4).
- GBPlanner / GBPlanner2 (Dang, Alexis et al., Journal of Field Robotics 2020; later Field Robotics/IROS): from memory, they have a "return to home" mode that triggers on battery/time and plans back through the stored graph, with exploration done in local graph + global graph re-positioning. I could not open any paper page (Wiley gave 403, arXiv search found nothing). Treat as UNVERIFIED, including the DOI guess 10.1002/rob.21887 which I did not confirm. Do not cite until checked.
- TARE (Cao, Zhu, Choset, Zhang, RSS 2021, "TARE: A Hierarchical Framework for Efficiently Exploring Complex 3D Environments"; title, authors, venue verified at roboticsproceedings.org/rss17/p018.html). The PDF text could not be read by my tool. From memory (UNVERIFIED): a global coarse tour (TSP-like) over sub-spaces plus a local detailed path, and it ends when nothing is left; return is done as the final step.
- NBVP / RH-NBVP (Bircher et al., ICRA 2016, "Receding Horizon 'Next-Best-View' Planner for 3D Exploration"): UNVERIFIED (could not open). From memory: sample a tree of poses, pick the branch with best gain, execute only the first edge, replan. Gain is discounted by cost: `gain * exp(-lambda * cost)`. No explicit return rule. The arXiv search for "receding horizon next-best-view" returned only newer unrelated papers (leaf reconstruction 2607.28995, occluded targets 2610.19082), and one on 2D sampling-based NBV: Tran et al. 2023, arXiv 2305.04576 (verified listing only, not read).
- Cost-utility frontier selection: Gonzalez-Banos and Latombe, "Navigation strategies for exploring indoor environments", Int. J. Robotics Research, 2002 (from memory, UNVERIFIED; Semantic Scholar was rate-limited). Idea: choose the next-best view by utility = expected new area visible, discounted by path cost.
  Burgard, Moors, Stachniss, Schneider, "Coordinated multi-robot exploration", IEEE Trans. Robotics, 2005 (UNVERIFIED): utility of a target = gain-based term minus cost, with `U = U_max - beta * cost` and reducing the utility of targets near others. Yamauchi, "A frontier-based approach for autonomous exploration", CIRA 1997 (UNVERIFIED): nearest frontier.
  The general form "utility = gain - lambda * cost" is standard and easy to put in our code.

### 1.3 The three return-trigger styles found
| Style | Rule | Used by | Good | Bad |
|---|---|---|---|---|
| A. Explore, then return | return when no frontier left | FUEL (no return), explore_lite `return_to_init`, TARE (memory) | simple | uses whole budget only by luck; fails if exploration ends early or never |
| B. Reserve-time trigger | return when remaining time < estimated time home (+ margin) | ours, GBPlanner (memory) | safe | margin and speed factor decide everything; ours uses 0.6*v_max and 20 s |
| C. Budget in the objective | every candidate path must fit in budget, and must keep a path back; reward front-loaded | FIG-OP (budget only), orienteering with depot (general idea) | uses full time, explores on the way | needs a good time-to-home estimate for each candidate |

### 1.4 Practical way to do C for us (idea, not implemented)
For each candidate frontier f, with robot position r and home h:
- `t_go = d(r, f) / v_eff`, `t_back = d(f, h) / v_eff` (use the geodesic distance field from home, which we can compute once per map update).
- Feasible only if `t_now + t_go + t_explore(f) + t_back + margin <= max_time`.
- Utility: `U(f) = gain(f) * F(t_now + t_go) - lambda * t_go`, where F is the FIG-OP sigmoid.
- When no feasible frontier remains: return home. Meanwhile, use leftover time to explore the nearest feasible frontier (not idle).
This replaces the single global "return at max_time - need" trigger with a per-target check. Effort: medium. CPU: one extra distance field from home per map update; our code already has a geodesic field, so low risk on Jetson.

## 2. Why exploration ends too early (known causes and remedies)

Mapped to our run table. I have not re-checked bags; these are hypotheses to test.

1. **Clearance margin hides narrow passages.** Hard margin 0.30 m (0.25 fallback) with a wall 0.39-0.41 m beside the robot: the free corridor beside the robot has almost no cells that keep 0.30 m clearance, so every frontier looks `GeoDist: inf`.
   Remedies: (a) graded inflation (cost layer instead of a hard wall): cells within the margin are passable with a high cost, as in the ROS costmap_2d "inflation_layer" with `cost_scaling_factor` (from memory, UNVERIFIED), and only the robot's footprint radius is lethal; (b) multi-pass planning: try 0.30, then 0.25, then footprint + 0.05 m, and accept slow speed in the tight zone; (c) always keep the robot's own start cell neighbourhood free.
   Effort: low-medium (planner already has a fallback margin; extend to a ladder). Risk: closer to walls means more safety stops; lidar is blind behind, so use only for forward motion.
2. **Permanent blacklist.** Two failures retire a place for the whole run. In a tight start, the first failures happen because of the margin, not because the frontier is bad, and they are never retried after the robot moves to a better spot.
   Remedies: expiry (retire for N seconds), retire only if the map around the frontier is unchanged, "retry once when no candidates are left" (a second-chance pass before declaring MISSION_COMPLETE), and clear retirements when the robot has moved >1-2 m or the map changed a lot. explore_lite style: blacklist only after a progress timeout (from memory).
   Effort: low. Risk: oscillation; keep a retry cap per place (e.g. 3 total).
3. **"None reachable" declared while frontiers exist.** Code says `N frontier(s) left, none reachable` when view_map has >400 finite cells. In 164745 frontier agent showed GeoDist 0.48 m while the planner said unreachable five times. The two modules disagree on passable cells.
   Remedy: one shared passability/clearance function used by both; and before MISSION_COMPLETE, run a "relaxed" check (smaller margin, unknown cells allowed). If frontiers exist but are unreachable, report "STUCK" and trigger recovery/relax, not "COMPLETE". Effort: low-medium.
4. **Frontier size and visibility filters.** `MIN_VISIBLE_UNKNOWN` and standoff reject frontiers that cannot be viewed from a safe standoff. In small or narrow areas, valid frontiers are dropped. Remedy: lower thresholds when few candidates remain (adaptive filter), cluster frontier cells (FUEL-style clusters with sampled viewpoints) instead of single medoid cells.
5. **Optimistic planning through unknown.** Allow the planner to path through unknown cells to a frontier (treat unknown as passable with a cost). Used widely (e.g. move_base `allow_unknown`, from memory UNVERIFIED). It helps with the narrow first view. Risk: bumping into unseen obstacles; our lidar front FOV 220 deg is OK but the back is blind.
6. **Viewpoint sampling instead of frontier cells (FUEL, NBVP).** Sample poses around a frontier cluster; pick those reachable at the relaxed margin; pick yaw to see most frontier cells. This directly fixes "frontier cell itself is inside inflated area". Effort: medium-high. CPU: FUEL keeps at most 15 viewpoints per cluster; cheap if done in 2D.
7. **Conservative return formula (open-place runs).** Using 0.6*v_max, +20 s and straight-line distance makes `need` large at low speed. Remedy: use measured mean speed of the last 30 s, path distance (geodesic from home) not straight-line, and a smaller fixed reserve plus a percentage margin (e.g. 15 %). Then re-evaluate every second. Effort: low.

## 3. Metrics for a fair comparison

Use all of these. Always from `trajectory.csv` / ground truth in mock, tape measure on the real robot (as the repo rules say).
- **Area-vs-time curve**: free+occupied explored area (m2) sampled every 5 s; report area at T = 60, 120, 180 s. FIG-OP uses coverage rate (m2/min), coverage at fixed time, and time to 95 % coverage; all three are easy for us.
- **Coverage at time T** (final explored area / reachable area of the test layout; in mock the reachable area is known).
- **Exploration efficiency** = explored area / path length (m2/m). Report with path length so it is not gamed by driving little.
- **Time used fraction** = time of last new area / max_time. Detects early ending (our symptom).
- **Return success rate** over N runs, and **final distance to home** (true, not own estimate). Pass if < 0.5 m (choose and fix before the test).
- **Time margin at return** (max_time - arrival time). Negative = failed.
- **Stall/idle time** (longest stall s, already logged), safety stops, recoveries count, contacts (mock).
- Report mean +/- std over at least 5 seeds in mock; real robot gives one sample per run, so show per-run tables, not averages. Do not round into claims.

## 4. Experiment design (describe only)

Question: does "explore without return" vs "return with current budget" vs "return with budget-aware utility" change coverage and return success?

Arms (same code base, only the end-of-mission rule changes):
- **(a) No return**: ignore the return rule and run to max_time (180 s). Gives the upper bound of coverage in the time and shows how much return costs. Mock only. On the real robot do it only in a space where the robot can be picked up and stay inside the area (no stairs), with the owner watching.
- **(b) Current budget**: existing rule `need = 20 + d/(0.6 v)`. Baseline.
- **(c) Budget-aware utility**: per-candidate feasibility check and front-loaded utility from 1.4; return only when no feasible frontier remains or remaining time = geodesic time home + margin.
Optional (d): (b) with less pessimistic `need` (measured speed, geodesic path). This isolates "formula too pessimistic" from "utility helps". Cheap and probably the quickest win.

Mock (`evaluation/limo_mock.py`):
- Layouts: at least 3 (open room, room with chairs and walking person already in mock, tight start with a wall 0.40 m beside the robot to copy runs 164553/164745/164921).
- Seeds: 5 per layout x 3-4 arms = 45-60 runs of 180 s. Report the table in section 3.
- Also run each arm with max_time 120 s and 300 s: a good budget-aware rule should keep scaling, the old rule will plateau.
- Control: same start poses, same random seeds across arms (paired comparison; compare differences per seed).

Real robot:
- 3 places that worked (A, B, E) and 2 tight places (C, D). Arms (b) and (c) only, 3 repeats each. Mark start pose with tape, measure final pose with tape. Speed `--max-speed 0.15`, `--max-time 180`, `--record`.
- Check the control loop first (p95 90-206 ms in the last session, against the 50 ms step): slow loop can itself reduce coverage and bias the comparison. Fix or log it, and report it with the result.

Success criteria fixed in advance: (c) shows >= X % more area at 180 s than (b) with return success not lower. Choose X after seeing mock variance (do not invent it now).

## 5. Risks on Jetson (CPU only)
- Extra geodesic field from home: one BFS/Dijkstra per map update, same cost class as the existing field. Low risk. Run it at 1-2 Hz, not 20 Hz.
- Viewpoint sampling and orienteering solvers: can be heavy. Use greedy with feasibility check (no GLS solver). FIG-OP's own solver is Guided Local Search; do not port it.
- Relaxed margins mean more near-wall driving. The lidar is blind behind: allow only forward motion in relaxed zones; no reverse (current rule).

## 6. Ranked shortlist (tied to symptoms)

| Rank | Option | Symptom it fixes | Effort | Risk |
|---|---|---|---|---|
| 1 | Make "none reachable" mean "relax and retry" before MISSION_COMPLETE: shared passability for frontier agent and planner, margin ladder 0.30 -> 0.25 -> footprint+0.05, retry blacklisted places once | Early end after 57-73 s with 2-3 m driven in wall-beside-start runs (164553, 164745, 164921) | low-medium | closer to walls; only forward motion |
| 2 | Blacklist with expiry and a "second chance" pass; clear when robot moved >1-2 m or map changed | Frontiers lost for the whole run after 2 early failures | low | oscillation (cap retries) |
| 3 | Better return time estimate: geodesic distance home, measured speed, small reserve + % margin, re-evaluated every second (arm d) | Early return in open places (e.g. 165055 ended at 147.7 s; return starts at 105 s in a 180 s mission at 5 m) | low | too tight a margin: 170020 ended "time over while returning"; keep a margin and test |
| 4 | Budget-aware utility: per-frontier feasibility (go + back <= remaining) and FIG-OP style time-front-loaded gain; no global trigger | Robot should use whole budget yet still get home | medium | needs trusted time-to-home; start with arm (c) in mock |
| 5 | Frontier clustering with sampled viewpoints (FUEL style) | Frontier cell inside inflated zone, small/visibility filters dropping valid frontiers | medium-high | CPU; do only if 1-3 are not enough |

Answer to the owner's question: run arm (a) first in mock. It shows the maximum coverage in 180 s without any return. Then compare it with (b). If (a) is much higher than (b) in open places, the formula is the cause (rank 3, 4). If (a) is also low in tight starts, the cause is reachability (rank 1, 2), and no return rule will help.

## 6b. Recent research (2023-2026)

Found with the arXiv API in this session. Only the listing (title, authors, date, id) and, where marked "abstract read", the abstract were checked. I did not read the full papers. Several 2026 ids are newer than my own knowledge, so I rely only on what the arXiv page returned.

Budget / energy / return:
- C. I. Er, S. Juttu, Y. Yazicioglu. "Energy-Aware Collaborative Exploration for a UAV-UGV Team". arXiv 2603.22507, 2026-03-23 (abstract read). UAV energy limit modelled as max flight time; exploration tours chosen as coupled orienteering problems maximising information gain under a rendezvous (return) constraint. Fits us: "budgeted tour + must meet/return in time" is exactly arm (c). Effort to copy the idea: medium (we need only a one-robot version).
- J. Elskamp, M. Shi, L. Bauersfeld, et al. "EAAE: Energy-Aware Autonomous Exploration for UAVs in Unknown 3D Environments". arXiv 2603.15604, 2026-03-16 (abstract read). Frontier-based, clusters frontiers, predicts energy of each candidate path, picks lowest energy while still progressing. Less relevant (UAV power model), but the "cost term per candidate" is the same shape as our utility.
- Y. Zhang, M. Guo. "Online Planning of Uncertain MDPs under Temporal Tasks and Safe-Return Constraints". arXiv 2302.05152, 2023-02-10 (listing only). Safe-return constraint inside the planner. Theory-heavy; low value for us now. Not read.
- O. Peltzer et al., FIG-OP, arXiv 2203.06316 (2022, section 7 item 2) is still the closest published "fixed time budget" exploration paper I could verify. I did not find a verified 2023-2026 paper on ground-robot exploration with a return-home constraint. The "battery + return" arXiv query returned 0 results. This is a gap, not proof that none exists.

Frontier / viewpoint exploration, ground robots:
- S. Wang, S. Shao, T. Wang, et al. "TASG-Explore: Traversability-Aware Sector-Guided Exploration for Ground Robot on Uneven Terrain". arXiv 2609.08512, 2026-09-08 (abstract read). Topological roadmap of frontier viewpoints, sector-guided targets, claims 51 % better exploration efficiency than six planners (authors' claim, not checked). Idea for us: sector/region targets to avoid dithering. Effort: high. Terrain part not needed.
- Y. Zhang, J. Li, Y. Gao, et al. "Beyond Memory Limits: A Hierarchical Spatio-Temporal Map Representation for Large-Scale 3D Autonomous Exploration". arXiv 2611.11489, 2026-11-08 (listing only). 3D, large scale; not needed for 180 s indoor runs.
- E. A. Ozaslan, T. Ozaslan. "H-TRIP: Exact Many-to-Many Distance Index for Multi-Robot Exploration". arXiv 2611.08139, 2026-11-05 (listing only). Fast many-to-many distances between frontiers; relevant only if our geodesic queries become slow.
- T. Kim, R. H. Kumar, A. D. Menon, et al. "SEAMLiS: Visibility-Aware Safety for Perception-Limited Multi-Robot Exploration". arXiv 2607.09959, 2026-07-10 (listing only). Perception-limited (limited FOV) safety. Same issue as our blind rear lidar, but multi-robot. Not read.
- D. H. Q. Tran et al. 2D sampling-based exploration with modified NBV. arXiv 2305.04576, 2023-05-08 (listing only).
- Older but useful for viewpoint/primitive planning: M. Dharmadhikari, T. Dang, K. Alexis. "Appendix for the Motion Primitives-based Path Planning for Fast and Agile Exploration Method". arXiv 2012.03228, 2020 (listing only).
- Informative path planning with a budget (adjacent field): learned IPP, for example R. Zhao, X. Zhang, Y. Cao, et al. "Attention-based Learning for 3D Informative Path Planning". arXiv 2506.08434, 2025-06-10 (listing only). Learned planners are not for our CPU-only Jetson now.

Takeaway: recent work mostly adds an explicit energy/time term to the candidate score (EAAE) or plans tours under a rendezvous/return deadline (UAV-UGV). Both support the same plan as section 1.4. No recent paper I verified contradicts it. I could not verify any 2023-2026 paper on "unreachable frontier blacklist expiry" or "graded inflation for narrow starts"; those remedies in section 2 rest on standard practice, not on a verified recent source.

## 7. Sources

Verified by opening the page or arXiv API in this session:
1. B. Zhou, Y. Zhang, X. Chen, S. Shen. "FUEL: Fast UAV Exploration using Incremental Frontier Structure and Hierarchical Planning". arXiv 2010.11561, 2020 (later IEEE RA-L 2021, venue from memory). https://arxiv.org/abs/2010.11561 (text read via ar5iv).
2. O. Peltzer, A. Bouman, S.-K. Kim, R. Senanayake, J. Ott, H. Delecki, M. Sobue, M. Kochenderfer, M. Schwager, J. Burdick, A. Agha-mohammadi. "FIG-OP: Exploring Large-Scale Unknown Environments on a Fixed Time Budget". arXiv 2203.06316, 2022 (arXiv preprint; no peer-reviewed venue shown on the page). https://arxiv.org/abs/2203.06316 (text read via ar5iv).
3. C. Cao, H. Zhu, H. Choset, J. Zhang. "TARE: A Hierarchical Framework for Efficiently Exploring Complex 3D Environments". RSS XVII, 2021. https://www.roboticsproceedings.org/rss17/p018.html (title/authors/venue verified; content not read, so TARE details above are UNVERIFIED).
4. robo-friends/m-explore-ros2 README (`return_to_init` parameter). https://github.com/robo-friends/m-explore-ros2 (only that parameter verified).
5. D. H. Q. Tran et al. "An Enhanced Sampling-Based Method With Modified Next-Best View Strategy For 2D Autonomous Robot Exploration". arXiv 2305.04576, 2023 (listing verified, paper not read).

UNVERIFIED (cited from memory, could not open; do not quote numbers from them):
6. A. Bircher, M. Kamel, K. Alexis, H. Oleynikova, R. Siegwart. "Receding Horizon 'Next-Best-View' Planner for 3D Exploration". ICRA 2016.
7. T. Dang, F. Mascarich, S. Khattak, C. Papachristos, K. Alexis. "Graph-based subterranean exploration path planning using aerial and legged robots". Journal of Field Robotics, 2020 (GBPlanner). GBPlanner2 is a later paper by the same group; details not checked.
8. H. H. Gonzalez-Banos, J.-C. Latombe. "Navigation strategies for exploring indoor environments". Int. J. Robotics Research, 2002.
9. W. Burgard, M. Moors, C. Stachniss, F. Schneider. "Coordinated multi-robot exploration". IEEE Trans. Robotics, 2005.
10. B. Yamauchi. "A frontier-based approach for autonomous exploration". IEEE CIRA 1997.
11. explore_lite wiki parameters (potential_scale, gain_scale, min_frontier_size, progress_timeout) and costmap_2d inflation layer: from memory; wiki.ros.org returned "Access Denied".

Tool notes: Semantic Scholar returned HTTP 429; the arXiv API worked through the fetch tool but not through curl in bash. Several arXiv exact-phrase queries returned 0 results (GBPlanner, battery-return exploration), so I found no verified arXiv paper on exploration with a return-home battery constraint. A further search (for example Google Scholar, "return-to-home" + "exploration" + "battery") is still open.
