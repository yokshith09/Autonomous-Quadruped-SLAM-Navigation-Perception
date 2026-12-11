# Project overview

_Last checked against the code and run folders: 2026-12-11._

## Purpose

A four-legged robot is dropped into an unknown building (simulated in CoppeliaSim), explores it on its own, builds a 2D
map, knows where it is in that map and returns to its start point. Sensing is one Kinect-style depth camera, a gyro and
leg odometry; computing is a laptop CPU with no GPU and no ROS.

The intended use is **first response**: a small robot goes into a crime scene, hostage site or collapsed building before
people do, without GPS, a prior map or an operator steering it.

## Course context

- **23CSE498 Phase II, team G040** (this repository): the navigation half, plus a measurement framework.
- It is the *Sense* and *Navigate* part of a **seven-stage first-response pipeline** planned in course project 23CSE399:
  Sense -> Navigate -> Trigger -> Perceive -> Decide -> Store -> Sync. Only Sense and Navigate are in this repository.
- Scene understanding from colour video (crime or not, emergency type, crime type) lives in a **separate repository**
  (`vijaykrishnaaa/VideoMamba-HorNet-Crime-Recognition`, evaluated on recorded surveillance video). It is **not
  integrated** with this simulator pipeline.

## Users

- **End users (intended):** first responders, police and rescue teams who need a map and a view inside before entering.
- **Current users:** the student team and the review panel; the system runs only in simulation.

## Requirements

IDs and wording are from the Phase II report (`docs/report_phase2/Phase2_Report.tex:107-127`); status is this
repository's.

| ID | Requirement (short) | Status in this repo |
|---|---|---|
| FR-01 | Explore without operator steering until no reachable frontier is left, then return to the start (or an operator point) | Exploration done. Return to start implemented and unit-tested, **not yet in a recorded live run** (`KNOWN_ISSUES.md`) |
| FR-02 | Pose estimate and 2D occupancy map (5 cm) from depth, gyro, leg odometry | Done |
| FR-03 | Follow an operator search route, then free exploration | Done (scene 2) |
| FR-04 | Plan through narrow gaps; skip unreachable targets | Done |
| FR-05 | Detect stalls and floor edges and recover | Done |
| FR-06, FR-07 | Crime / emergency / crime-type recognition from video | **Not in this repo** (separate repository, not integrated) |
| NFR-01 | Real-time navigation, whole control step at 20 Hz; report states "median 29 ms" | Median fits (33.8 / 22.5 ms per scene; 29 ms is their rounded mean), 95th percentile does not (140 / 160 ms) |
| NFR-02 | Recognition clip in 58 ms on a V100 | Not in this repo |
| NFR-03 | Zero collisions; same code everywhere, only a scene profile differs | Met in both final runs |
| NFR-04 | Fair measurement of recognition | Not in this repo; navigation-side measurement rules are in `OBJECTIVES.md` |

Also required by the course plan and met: CPU only, no GPU, no ROS.

Measurement requirements R1-R15 and their status are in `OBJECTIVES.md` (written for the October baseline).

## Features: implemented, partial, not implemented

| Area | State |
|---|---|
| Seven agents on a publish/subscribe bus (Perception, SLAM, Mapping, Frontier, Planning, Locomotion, Supervisor) | Implemented |
| Point-to-line ICP against a keyframe submap, odometry gate, degeneracy filter, stand-still gyro calibration, robust (DCS) loop closure | Implemented |
| Log-odds occupancy grid, room segmentation, doorways | Implemented |
| Operator route with required waypoints, frontier viewpoints, nearest-frontier baseline, optimistic planning through unknown floor | Implemented |
| A* with 0.20 m clearance, narrow-gap mode 0.15 m | Implemented |
| Trot gait, stall watchdog, recovery turn, drop detection, tipped detection | Implemented (heading set directly: simulation shortcut) |
| Return to start after exploration | Implemented and unit-tested; not yet in a recorded live run |
| Knowledge graph and timeline | Implemented; objects are obstacle blobs with placeholder labels |
| Evaluation: telemetry, truth scoring, replay, ablation, noise injection, BreezySLAM, Cartographer, TUM Pioneer, nearest-frontier comparison | Implemented |
| Object/scene recognition in the robot loop | Not implemented (separate repo, not integrated) |
| Event trigger, decision, tamper-evident logging, cloud sync, battery-aware return | Not implemented |
| Real-robot operation | Not done |

## Environments

| Scene | File | Size | Profile |
|---|---|---|---|
| Scene 1: building with rooms | `scene/robot_working.ttt` | 10 x 10 m | code defaults |
| Scene 2: rescue field, rubble, damaged building | `scene/SearchRescueScene (1).ttt` (**untracked in git**) | 16 x 16 m | `config/scenes/searchrescuescene.json` |

## Headline results (final runs, current code family)

Scene 1 `runs/20261115_001709` (30 min), scene 2 `runs/20261115_022940` (40 min):
ATE 14.8 / 28.8 cm (average 21.8), map F1 88.8 / 67.1 %, floor mapped 94.2 / 85.8 %, 0 collisions, 1 / 5 stuck events.
Best per-scene recordings replayed against baselines: ours 12.0 cm average vs odometry 153.6, BreezySLAM 149.6,
Cartographer 213.4 cm. Full tables: `README.md` section 11 and `docs/results/`.

## Where to read more

- `ARCHITECTURE.md` — modules, scheduling, data flow.
- `DECISIONS.md` — why it is built this way and what was rejected.
- `PROGRESS.md` — dated history; `TASKS.md` — what is open; `KNOWN_ISSUES.md` — bugs, limits, debt.
- `PANEL_GUIDE.md` — plain-language walkthrough for the review panel.
- `docs/report_phase2/` — Phase II report and slides (LaTeX + PDF).
