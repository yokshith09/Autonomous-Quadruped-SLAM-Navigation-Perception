# Did run 14 (runs/20261114_045740) cross the damaged building? YES (true path)

Source: trajectory.csv, gt_x_m / gt_y_m only. Scene truth: scene_truth_searchrescuescene_grid.npy (5 cm).

## Building geometry used (metres)
- Footprint: x -4.12..4.02, y 0.08..4.03 (outer faces of west wall, east wall, north wall).
- North opening: x about 0.57..1.52 at y 3.6..4.03 (between the two north wall blocks).
- South side has no wall. It is rubble with gaps. The gap used is about x -0.77..0.53 at y 1.75.
- Inner room point from K1: (0.86, 2.70).
- Because the south side has no wall, the test was done twice: south line y=0.08 and strict y=1.8.

## Run 14 windows inside the footprint
| south line | time s | in | out |
|---|---|---|---|
| 0.08 | 613.9-692.6 | south (-0.09, 0.08) | north (1.33, 4.03) |
| 0.08 | 704.4-787.4 | north (1.38, 4.03) | south (-0.53, 0.08) |
| 0.08 | 849.3-855.1 | south (-3.02, 0.08) | south (-3.22, 0.08) (edge touch, west) |
| 1.8 | 647.1-692.6 | south (0.28, 1.80) | north (1.33, 4.03) |
| 1.8 | 704.4-751.9 | north (1.38, 4.03) | south (0.29, 1.80) |

So it crossed south to north (613.9-692.6 s) and then back north to south (704.4-787.4 s).
True path: (-0.04,0.93) 630 s, (0.39,1.93) 650 s, (0.84,2.92) 670 s, (1.26,3.90) 690 s, (1.52,4.23) 700 s.
Closest to inner room point: 0.08 m at 666 s. Smallest gap from path point to a truth obstacle cell while
crossing: 0.14-0.18 m (centre of robot to cell; not a contact check).

## Run facts
- Command: main_agentic.py --headless --max-time 1800
- Git: 26f4f88 WITH uncommitted changes (exact code not known)
- Duration 1800.0 s, true path length 101.2 m
- ATE (RMSE, unaligned, recomputed): 19.00 cm (mean 16.88, max 39.31). Error during crossing 0.05-0.19 m.
- Route waypoints: no. The scene config at 26f4f88 has no "route"; the route feature was committed later
  (8bfec69, 2026-11-14 13:03; run started 04:57). Small doubt only because of the uncommitted changes.

## Sanity check, run 20261115_022940 (git cd3205e + uncommitted, 2400 s, ATE 28.81 cm, used route)
| time s | in | out |
|---|---|---|
| 176.7-304.6 | south (-1.61, 0.08) | south (-1.72, 0.08) |
| 593.9-673.1 | north (1.41, 4.03) | north (0.98, 4.03) |

Other windows are short visits to the edges (103.8-131.5 south/south; 420.2-443.7 south in, east out near y 0.6;
530.1-544.0 east in, north out at the NE corner y 3.9-4.0). No south-to-north crossing. Inner room at 640.1 s.
This matches K1 (times differ by a few seconds because K1's boundary lines are not recorded).

## Files to note
- The old claim "run 14 crossed the building" (RESCUE_RESULTS.md, BEST_RESULTS_ALL_ENVIRONMENTS.md,
  TODO_RESCUE_ROUTE.md) is supported by the true path.
- One run only. Rubble layout: the crossing is through the middle gap of the building, not through a doorway
  on the south side.
