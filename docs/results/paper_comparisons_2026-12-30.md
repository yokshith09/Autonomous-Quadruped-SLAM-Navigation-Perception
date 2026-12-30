# Comparisons for the paper: what is like-for-like, and which sources are checked (30 Dec 2026)

Every published number below was read again in the source on 30 Dec 2026 (arXiv full text; venue from the arXiv
record). Our numbers come from run folders, replays or the JSON files named here.

## Verdict per comparison

| # | Comparison | Same data? | Same metric? | Source checked | Venue | Use in the paper |
|---|---|---|---|---|---|---|
| 1 | TUM RGB-D Pioneer: ours vs RTAB-Map / OpenVSLAM / ORB-SLAM3 [MM] | **Yes**, same 4 sequences | ATE RMSE after rigid Horn alignment; **ours 2D (x-y), theirs 3D SE(3)** | Table IV matches (1.059 / 2.118 / 1.709 / 1.992 ... m) | IROS 2021 (peer-reviewed) | **Main table**, with the 4 caveats below |
| 2 | Our recordings: ours vs odometry, BreezySLAM, Cartographer (run by us) | **Yes**, same recordings | Same: ATE RMSE, no alignment | Our own runs (`FINAL_RESULTS_2026-12-30.md` section 3) | - | **Main table**, say the other methods use default settings made for 360 deg lidar |
| 3 | Ours vs nearest-frontier (Yamauchi) in the same scenes | **Yes**, same code and sensor | Same: floor mapped, path, contacts, ATE | Our own runs (`FINAL_RESULTS` section 4) | - | **Main table**; one run each |
| 4 | A1 SLAM vs Cartographer, Unitree A1 [A1] | No: real 2D lidar, ~5 m paths in a 5 x 5 m area | RMSE APE after alignment (evo); our sim ATE is **unaligned over 117-140 m** | Table 2 matches (0.040 / 0.962 / 1.397 / 0.134 m) | **arXiv preprint only** | Related work only, not in a results table |
| 5 | Explore-Bench time to 90 / 99 % explored [EB] | No: their maps, 360 deg 7 m lidar | Different (time to a coverage threshold) | Table III checked 29 Dec | ICRA 2022 (accepted, arXiv comment) | Related work only |
| 6 | Holz et al. path to full coverage [HO] | No: their maps, 180 deg lidar | Path length | Tables 1-3 checked 29 Dec | ISR/ROBOTIK 2010 | Related work: the saving of their strategies over nearest-frontier is a pattern, not a number to compare |
| 7 | Wall precision / recall / F1 at 10 cm | - | No published source uses it | - | - | Our own metric; define it, do not compare |

## Main table candidate: TUM RGB-D Pioneer (ATE RMSE, cm)

| System | Input | 360 | slam | slam2 | slam3 | Average |
|---|---|---|---|---|---|---|
| ORB-SLAM3 (RGB-D) [MM] | RGB-D images | 105.9 | 211.8 | 170.9 | 199.2 | 172.0 |
| OpenVSLAM (RGB-D) [MM] | RGB-D images | 4.8 | 18.8 | 122.4 | 10.6 | 39.2 |
| RTAB-Map (RGB-D) [MM] | RGB-D images | 3.8 | 35.1 | 4.4 | 71.6 | 28.7 |
| Wheel odometry only (scored by us) | wheel odometry | 16.3 | 19.0 | 58.5 | 21.0 | 28.7 |
| Ours, scene-1 settings | depth scan + wheel odometry | 17.8 | 19.2 | 38.3 | 21.7 | 24.3 |
| Ours, scene-2 settings | depth scan + wheel odometry | 15.2 | 23.1 | 33.2 | 20.4 | 23.0 |

Ours: code `5376648`, `python -m evaluation.tum_pioneer E:/project_phase1/datasets/tum [--set ...]`, saved in
`tum_pioneer_2026-12-30.json`. The older table (`benchmarks_tum_pioneer.md`, 40.5 / 25.9 cm) is from before F86; on
`pioneer_slam` the old code gives 69.5 cm and the current code 19.2 cm (zero-odometry updates; the Pioneer has no gyro).

Caveats that must be printed with the table:
1. **Inputs differ.** Ours fuses the Pioneer's wheel odometry; the visual systems use images only. The fair baseline
   for ours is the wheel-odometry row: ours is 15 / 20 % lower on average (24.3 / 23.0 vs 28.7 cm). Per sequence it is
   clearly better only on `slam2` (38.3 / 33.2 vs 58.5 cm); on the other three it is within 2 cm of odometry or worse
   (`360` 17.8 vs 16.3, `slam` 23.1 vs 19.0 cm).
2. **2D vs 3D.** Ours is aligned and scored in the floor plane; [MM] aligns full 3D poses (SE(3)). A 3D score of the
   visual systems also counts height and tilt error, so the comparison slightly favours ours.
3. **Runs.** [MM] give the mean of 10 executions per sequence (with st.dev.); ours is one deterministic replay.
4. **Per sequence, RTAB-Map is better on 2 of 4** (`360` 3.8 vs 15.2-17.8 cm, `slam2` 4.4 vs 33.2-38.3 cm). Our lower
   average comes from never failing badly (worst 38.3 cm) while RTAB-Map fails on `slam3` (71.6 cm). Write it this
   way, not "ours beats RTAB-Map".
5. Both of our settings are shown; neither was tuned on TUM. Do not report only the better row.

## Do not mix in one table

- Simulation ATE (unaligned, from the true start pose, 117-240 m paths) and TUM ATE (aligned). They answer different
  questions.
- Simulation results are from code `3ee8edf` (final runs); TUM results from `5376648`. Name the commit for each.

## Sources

- [MM] A. Merzlyakov, S. Macenski, "A Comparison of Modern General-Purpose Visual SLAM Approaches", IROS 2021,
  arXiv:2107.07589, Table IV; method: Section III (RMSE ATE, Horn alignment, SE(3) for RGB-D, mean of 10 runs).
- [A1] J. Chen, F. Dellaert, "A1 SLAM: Quadruped SLAM using the A1's Onboard Sensors", arXiv:2211.14432 (2022),
  Table 2; method: Section 5.1 (APE with evo after alignment, 10 Hz).
- [EB] Y. Xu et al., "Explore-Bench", ICRA 2022, arXiv:2202.11931, Table III.
- [HO] D. Holz, N. Basilico, F. Amigoni, S. Behnke, "Evaluating the Efficiency of Frontier-Based Exploration
  Strategies", ISR/ROBOTIK 2010, Tables 1-3.
- TUM RGB-D: J. Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems", IROS 2012 (dataset; citation
  not re-checked on 30 Dec).
- Other checked sources and their limits: `comparisons_verified_2026-12-29.md`.
