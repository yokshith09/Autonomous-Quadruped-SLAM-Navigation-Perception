# Published comparison candidates (29 Dec 2026)

**Checked against the sources on 29 Dec: see `comparisons_verified_2026-12-29.md` (45 verified, 4 mismatches, all in
the DEEP Robotics X30 market entry, now corrected; 2 not checked).** Explore-Bench section IV-A: T_topo is the time to
90 % exploration ratio, T_total to 99 %, so the label below was right after all.

Found by a web search on 29 Dec. Each number must be checked against its source table before it is used in
`evaluation/benchmarks.py` or the report. None of them uses a 60 deg depth-only scan like ours: state the sensor
difference next to every comparison.

| # | Source | Table | What it gives | Like-for-like? |
|---|---|---|---|---|
| 1 | Holz, Basilico, Amigoni, Behnke, "Evaluating the Efficiency of Frontier-based Exploration Strategies" (ais.uni-bonn.de/papers/ISR_Robotik_2010_Holz_Exploration.pdf) | 1-3 | Path length to full coverage, closest frontier vs variants, 3 maps | Same nearest-frontier baseline: compare % saved |
| 2 | Trejos et al., Sensors 2022, 22(18):6903, doi:10.3390/s22186903 | 11-13 | Gazebo apartment, 2D SLAM (Cartographer, Gmapping, Hector, Karto, RTAB-Map): pose error, map error (cm), CPU % | Simulated indoor 2D; pose error is a mean distance, not RMSE ATE |
| 3 | Labbe, Michaud, RTAB-Map, arXiv:2403.06341 | 9 | MIT Stata, short-range lidar (5.6 m): ATE end/max for 5 systems | Only if we replay the same bag |
| 4 | Yang et al., Cerberus, arXiv:2209.07654 | II | Quadruped odometry drift, % of distance | Real hardware, more sensors: context only |
| 5 | Hess et al., Real-Time Loop Closure in 2D LIDAR SLAM (Cartographer paper) | II, V | Relative error and wall-clock time on public datasets | Runtime reference; different error metric |
| 6 | Xu et al., Explore-Bench, arXiv:2202.11931 | III | Time to 90 / 99 % coverage, frontier exploration | Coverage-vs-time pattern only |
| 7 | Farias et al., arXiv:2608.02571 | 1 | Gazebo quadruped, nearest frontier vs theirs: completion, time, path | Closest application; no SLAM accuracy |

Numbers as reported by the search are in the session notes; copy them here only after checking the source.

## Checked against the source

| # | Checked on | Result |
|---|---|---|
| 6 | 29 Dec, arxiv.org/html/2202.11931v1, Table III | Numbers match (cost-based frontier, T_topo / T_total s: loop 124 / 145, corridor 162 / 169, corner 210 / 426, room 159 / 210, comb1 169 / 175, comb2 230 / 537). **The search had labelled them "time to 90 / 99 % coverage"; the table's columns are T_topo and T_total** (definitions in its section IV-A, still to read before use). Abstract page: ICRA 2022 stated in the arXiv comment |
