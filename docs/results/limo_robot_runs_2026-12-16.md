# LIMO Pro real-robot runs, 16 Dec 2026 (code 6b7cab1, `--max-speed 0.15 --max-time 180 --record`)

Numbers copied from the terminal summary lines the owner pasted. Run folders (with `bag/`) are on the robot in
`~/agentic/runs/`; only `limo_20261216_163003` was on the PC when this note was written. True end position was not
tape-measured except where stated.

| Run | Place | Ended | Duration s | Driven m | Free area m2 | Longest stall s | Recoveries | Safety stops | loop p95 ms |
|---|---|---|---|---|---|---|---|---|---|
| 163003 | lab, place A | "back at start" (own estimate) | 111.3 | 11.57 | 62.9 | 12.0 | none | 51 | 153.0 |
| 164048 | place B | "back at start" | 166.1 | 18.69 | 83.7 | 9.7 | none | 62 | 206.1 |
| 164553 | place C (wall 0.41 m right of start) | "back at start" after 3 recoveries | 57.3 | 1.99 | 23.2 | 46.2 | clear, spin, return | 11 | 90.1 |
| 164745 | place C/D (wall 0.39 m left of start) | "no candidate left" | 68.0 | 3.15 | 44.8 | 38.8 | clear, spin | 26 | 125.6 |
| 164921 | place D (wall 0.41 m left of start) | "back at start" after 4 recoveries | 73.5 | 2.07 | 41.7 | 22.0 | clear, clear, spin, return | 73 | 100.6 |
| 165055 | place E | "back at start" | 147.7 | 18.19 | 29.5 | 9.3 | none | 13 | 113.8 |
| 170020 | place F | time over while returning | 180.0 | 11.71 | 42.3 | 84.6 | clear, spin, return x2 | 330 | 139.5 |

All runs: `agent_errors` empty. No contact reported by the owner for 163003; not reported for the others.
Run 163003: owner saw the robot stop about **1 m** from the start mark (own estimate 0.45 m); wheel odometry alone
ends 2.16 m off (computed from `trajectory.csv`).

## Observations for research (not yet analysed on data)

1. **Open places work** (163003, 164048, 165055): 11-19 m driven, no recovery needed, longest stall 9-12 s.
2. **Starts next to a wall fail** (164553, 164745, 164921): the start pose had a wall 0.39-0.41 m beside the robot.
   Almost every frontier was `GeoDist: infm` from the first seconds; the robot drove 2-3 m and ended early. Suspect:
   the 0.30 m (fallback 0.25 m) clearance margin closes the passage beside the wall, so the frontier field sees
   nothing reachable. To check on the bags.
3. **Frontier and planner disagree** (164745, t=35-40 s): target (-0.27, -0.47) has `GeoDist: 0.48m` from the
   frontier agent, yet the planner reports it unreachable, five times in a row. Both should use the same clearance
   and passable rules; find which differs.
4. **"Back at start" is the robot's own estimate.** Drift ~1 m in 163003. Planned fix: match the current scan
   against the scan saved at the start before declaring home.
5. **Control loop too slow on the robot with `--record`:** p95 90-206 ms against a 50 ms step. Earlier robot runs
   without recording: ~30 ms. Cause not proven (recording, new turn/map checks, or both).
6. **Camera floor fit** across runs: 0.177-0.193 m height, tilt -1.7 to +2.1 deg, rms 2-11 mm (consistent),
   except **170020: 0.288 m, +9.4 deg** (impossible for the bolted camera). From t=81 s camera obstacles sat
   0.14-0.21 m from the robot in every direction, forward was refused (stops 14 -> 330) and the robot turned left
   and right on the spot for 80 s. Fixed after the session: a fit more than 4 cm / 5 deg from the mounting is
   rejected and the profile values (now 0.186 m, 0 deg, the median of the 8 good fits) are used.

## To do at home
- Copy all run folders from the robot (`scp -r agilex@<ip>:~/agentic/runs/limo_20261216_* ...`).
- Replay the bags in WSL ROS 2 Foxy through `ros2_main.py --no-drive` to reproduce 2, 3 and 5.
- Build and test the start-scan relocalisation (4).
