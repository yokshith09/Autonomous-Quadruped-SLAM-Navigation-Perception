<div align="center">

# Autonomous Quadruped Multi-Agent SLAM and Exploration

**A four-legged robot that explores an unknown building on its own, builds a map of it and returns to where it started, using one depth camera, a gyro and its own leg motion, on a laptop CPU with no GPU.**

![Python](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)
![Simulator](https://img.shields.io/badge/simulator-CoppeliaSim%20EDU%204.5%2B-5B6770)
![Tests](https://img.shields.io/badge/tests-91%20passing-2EA44F)
![Position error](https://img.shields.io/badge/position%20error-21.8%20cm%2C%202%20scenes-A4123F)
![Collisions](https://img.shields.io/badge/collisions-0-2EA44F)
![Status](https://img.shields.io/badge/status-simulation%20only-F59E0B)

[Demo video](https://drive.google.com/drive/folders/1RFVeb2BIp0LSHniS7wZZZ_BLYbO-NkT-?usp=sharing) ·
[Phase II report (PDF)](docs/report_phase2/Phase2_Report.pdf) ·
[Results and benchmarks](docs/results/) ·
[Panel guide](docs/project/PANEL_GUIDE.md) ·
[References](docs/project/REFERENCES.md)

</div>

---

## Table of contents

1. [Overview](#1-overview)
2. [Status: what is built and what is not](#2-status-what-is-built-and-what-is-not)
3. [Key features](#3-key-features)
4. [System architecture](#4-system-architecture)
5. [Technology stack](#5-technology-stack)
6. [Directory structure](#6-directory-structure)
7. [Installation and setup](#7-installation-and-setup)
8. [Usage](#8-usage)
9. [Implementation details](#9-implementation-details)
10. [How the system is measured](#10-how-the-system-is-measured)
11. [Results and benchmarks](#11-results-and-benchmarks)
12. [Screenshots and demonstrations](#12-screenshots-and-demonstrations)
13. [Limitations](#13-limitations)
14. [Future scope](#14-future-scope)
15. [Documentation index](#15-documentation-index)

---

## 1. Overview

### Problem

Before responders enter a crime scene, a hostage site or a collapsed building, they usually have no map of the inside, cannot see behind walls and doors, and do not know what they will find. Sending people in first puts them, and the evidence, at risk. A small robot can go first, but it has to work **without GPS, without a prior map and without an operator steering it**, on a small low-power computer.

### Solution

This repository is the **navigation half** of a first-response robot. A quadruped robot is dropped into an unknown place and, on its own:

1. **Looks** with a depth camera and turns each frame into a 2D outline of the obstacles around it.
2. **Works out where it is** (SLAM, *simultaneous localization and mapping*) by matching each new outline with recent ones, combined with its leg odometry and gyro.
3. **Builds a 2D occupancy map** (5 cm cells: free, wall, unknown) and finds rooms and doorways.
4. **Chooses where to go next**: the next point of an operator-drawn search route if one is given, otherwise the most useful edge of unexplored space.
5. **Plans a safe path** (A*) and **walks it** with a trot gait, recovering when it gets stuck and stopping before floor edges.
6. **Returns to its start point** when nothing reachable is left, bringing the map back.

It is built as **seven cooperating software agents** that exchange messages over a publish/subscribe bus instead of calling each other.

The repository also contains a **measurement framework**: every number below is computed from a recorded run and scored against the simulator's ground truth, which is used for scoring only and never for driving.

> Course project 23CSE498 (Phase II), team G040. It is the *Sense and Navigate* part of a seven-stage first-response pipeline from course project 23CSE399 (see [section 2](#2-status-what-is-built-and-what-is-not)).

---

## 2. Status: what is built and what is not

| Area | Status | Evidence |
|---|---|---|
| Seven navigation agents on a message bus | **Implemented**, tested in simulation | `agents/`, `main_agentic.py` |
| SLAM, occupancy mapping, frontier exploration, A* planning, trot-gait locomotion | **Implemented**, tested in simulation | `core/`, [final runs](#11-results-and-benchmarks) |
| Return to the start point after exploration | **Implemented**, unit-tested only: added after the November final runs, not yet shown in a recorded live run | `agents/frontier_agent.py`, `main_agentic.py`, `test_returns_to_start_point_after_exploration` |
| Measurement framework (scoring, replay, ablation, baselines, noise injection, TUM, Cartographer) | **Implemented** | `evaluation/`, `tests/` (91 tests) |
| Scene understanding from colour video (crime or not, kind of emergency, crime type) | **Separate repository**, evaluated on recorded surveillance video; **not integrated into this simulator pipeline** | [VideoMamba-HorNet-Crime-Recognition](https://github.com/vijaykrishnaaa/VideoMamba-HorNet-Crime-Recognition); numbers in the [Phase II report](docs/report_phase2/Phase2_Report.pdf) |
| Tamper-evident logging (hash of map log, region-of-interest clips) and cloud sync | **Not implemented** | no code in this repository |
| Event trigger and decision stages, battery-aware return | **Not implemented** | no code in this repository |
| Real-robot operation | **Not done**; all navigation results are from CoppeliaSim | see [limitations](#13-limitations) |

---

## 3. Key features

- **No lidar, no GPU, no ROS.** One Kinect-style depth camera, a gyro and leg odometry; pure Python (NumPy, Numba, OpenCV) on a CPU.
- **Scan-to-submap SLAM** with point-to-line ICP against a keyframe submap, a gate that rejects matches disagreeing with odometry, a degeneracy filter, stand-still gyro calibration and robust pose-graph loop closure.
- **Exploration that follows an operator's route** (optional; scene 2 runs without it since D38) and otherwise picks frontier viewpoints by information gain and distance; returns to the start when done (unit-tested; not yet shown in a recorded live run).
- **Failure recovery**: stall watchdog with turn-away recovery, floor-edge (drop) detection, retirement of goals and doorways that failed, optimistic planning through unseen floor, narrow-gap mode.
- **Honest evaluation by design**: ground truth only for scoring, an automatic audit that checks no ground truth leaks into the estimator, offline replay that reproduces live runs exactly, seeded sensor-noise injection.
- **Benchmarks on identical data**: odometry only, BreezySLAM and Cartographer replayed on the same recordings, a nearest-frontier exploration baseline, and the public TUM RGB-D Pioneer sequences.

---

## 4. System architecture

### 4.1 Agents on a message bus

The agents run in **one Python process and one thread**. A single loop steps every 0.05 s (20 Hz) and calls each agent by step count, so the rates that run are 20/20/20/2/4/20/2 Hz (the declared constructor rates 10/10/10/1/5/20/2 Hz are not enforced; `docs/project/ARCHITECTURE.md` section 2). They never call each other: each publishes its result on a topic and reads the **latest** message on the topics it needs, so a slow agent never blocks a fast one and any agent can be replaced alone.

```mermaid
flowchart LR
    subgraph SIM["CoppeliaSim"]
        CAM["Kinect<br/>depth + colour"]
        JNT["6 leg joints"]
    end

    PER["Perception<br/>20 Hz"]
    SLAM["SLAM<br/>20 Hz"]
    MAP["Mapping<br/>20 Hz"]
    FRO["Frontier<br/>2 Hz"]
    PLAN["Planning<br/>4 Hz"]
    LOCO["Locomotion<br/>20 Hz"]
    SUP["Supervisor<br/>2 Hz"]

    BUS(("MESSAGE BUS<br/>publish / subscribe"))

    CAM --> PER
    LOCO --> JNT
    PER <--> BUS
    SLAM <--> BUS
    MAP <--> BUS
    FRO <--> BUS
    PLAN <--> BUS
    LOCO <--> BUS
    SUP <--> BUS
```

| Agent | Rate | Reads | Publishes | Job |
|---|---|---|---|---|
| **Perception** | 20 Hz | Kinect depth + colour | `sensor/rgbd`, `sensor/scan` | Depth frame to a 2D obstacle scan |
| **SLAM** | 20 Hz | `sensor/scan`, `control/actuation` | `pose/slam`, `pose/state` | Robot position and heading, loop closure |
| **Mapping** | 20 Hz | `sensor/scan`, pose | `map/grid`, `mission/event` | Occupancy grid, rooms, doorways |
| **Frontier** | 2 Hz | `map/grid`, pose | `frontier/target` | Next goal: route point or frontier viewpoint; end of mission |
| **Planning** | 4 Hz | `map/grid`, `frontier/target` | `plan/path` | Shortest safe A* path |
| **Locomotion** | 20 Hz | `plan/path`, `pose/state`, `sensor/scan` | `control/actuation` | Walks the path, stall and edge handling; reports leg odometry and gyro |
| **Supervisor** | 2 Hz | `mission/event`, `pose/state`, `map/grid` | mission state | Knowledge graph of rooms, doorways and objects; event timeline; mission report |

### 4.2 Data flow from input to output

```mermaid
flowchart TD
    A["Depth frame<br/>(Kinect, 60 deg field of view)"] --> B["Perception<br/>back-project to 3D, keep an obstacle band<br/>4 to 20 cm above the body, drop the robot's own body"]
    B --> C["2D scan<br/>about 600 points"]
    G["Leg odometry + gyro<br/>(from Locomotion)"] --> D
    C --> D["SLAM<br/>predict from odometry, correct with ICP<br/>against a keyframe submap, loop closure"]
    D --> E["Robot pose<br/>x, y, heading"]
    C --> F["Mapping<br/>log-odds occupancy grid, 5 cm cells<br/>rooms and doorways"]
    E --> F
    F --> H["Frontier<br/>route waypoint, else frontier viewpoint<br/>0.5 m from unknown space"]
    E --> H
    H --> I["Planning<br/>A* on inflated grid, 0.20 m clearance"]
    I --> J["Locomotion<br/>trot gait, watchdog, drop check"]
    J --> K["6 joint commands"]
    K -. "robot moves, new view" .-> A
    J --> G
```

### 4.3 One exploration mission

```mermaid
flowchart TD
    S(["Start"]) --> L["Load scene profile<br/>(config/scenes/NAME.json, else defaults)"]
    L --> CAL["Stand still: calibrate gyro bias<br/>(scene 2 profile)"]
    CAL --> LOOP["Every 20 Hz tick:<br/>read sensors, localise, update map"]
    LOOP --> Q1{"Route waypoint<br/>left?"}
    Q1 -- yes --> T1["Goal = next route waypoint"]
    Q1 -- no --> Q2{"Reachable frontier<br/>left?"}
    Q2 -- yes --> T2["Goal = best frontier viewpoint"]
    Q2 -- no --> DONE["Exploration complete"]
    T1 --> P["Plan A* path"]
    T2 --> P
    P --> W["Walk the path<br/>collision and floor-edge checks"]
    W --> Q3{"Making<br/>progress?"}
    Q3 -- yes --> LOOP
    Q3 -- no --> WD["Watchdog: turn away,<br/>retire the goal"]
    WD --> LOOP
    DONE --> HOME["Return to the start point<br/>(or the profile's return point)"]
    HOME --> E(["End: map and run report saved"])
```

### 4.4 Evaluation pipeline

```mermaid
flowchart LR
    R["Live run<br/>main_agentic.py"] --> REC[("recording.npz<br/>every scan, odometry step,<br/>gyro increment")]
    R --> GT[("True path and scene geometry<br/>scoring only")]
    REC --> M1["Ours (replay)"]
    REC --> M2["Odometry only"]
    REC --> M3["BreezySLAM"]
    REC --> M4["Cartographer"]
    M1 --> ATE["ATE RMSE<br/>vs true path"]
    M2 --> ATE
    M3 --> ATE
    M4 --> ATE
    GT --> ATE
```

---

## 5. Technology stack

| Layer | Technology |
|---|---|
| Language | Python 3.12 |
| Numerics and vision | NumPy, Numba, SciPy, OpenCV |
| Simulation | CoppeliaSim EDU 4.5+ through the ZMQ remote API (`coppeliasim-zmqremoteapi-client`) |
| Reporting | Matplotlib, PyMuPDF, python-docx, psutil |
| Tests | pytest |
| Benchmark baselines (optional, not in `requirements.txt`) | BreezySLAM (built from source), Cartographer (ROS 2 Humble in Docker), `rosbags` (to read the TUM ROS bags) |

The system uses **no ROS** at run time. Agents are plain Python modules.

---

## 6. Directory structure

```text
.
├── main_agentic.py            entry point: runs a mission and records the run
├── requirements.txt
├── agents/                    the seven agents and their support code
│   ├── bus.py                 publish/subscribe bus and message types
│   ├── perception_agent.py    depth frame -> 2D scan, drop-ahead detection
│   ├── slam_agent.py          scan matching, loop closure, pose
│   ├── mapping_agent.py       occupancy grid, rooms, doorways
│   ├── frontier_agent.py      route following, frontier choice, return to start
│   ├── planning_agent.py      A* path
│   ├── locomotion_agent.py    gait, steering, stall watchdog, recovery
│   ├── supervisor_agent.py    mission state, knowledge graph, timeline
│   ├── knowledge_graph.py     rooms, doorways, objects and their links
│   ├── spatial_memory.py      remembered failed places
│   └── episodic_memory.py     timestamped event log
├── core/                      algorithms and the simulator interface
│   ├── slam.py                point-to-line ICP, keyframes, pose graph
│   ├── grid.py                log-odds occupancy grid, frontier detection
│   ├── planner.py             A* with clearance margin and smoothing
│   ├── robot.py               trot gait, steering, calibrated odometry, gyro
│   ├── sensors.py             camera model and depth back-projection
│   ├── loop_verify.py         loop-closure verification
│   └── viz.py                 live map window
├── config/scenes/             per-scene settings (e.g. searchrescuescene.json)
├── scene/                     CoppeliaSim scenes (.ttt)
├── evaluation/                scoring, replay, ablation, benchmarks, reports
│   ├── truth_eval.py          scores a run against the real scene geometry
│   ├── slam_replay.py         re-runs SLAM on a recording
│   ├── ablate.py              removes one SLAM part at a time
│   ├── baselines.py           odometry-only and BreezySLAM on a recording
│   ├── cartographer_bench.py  Cartographer on a recording (Docker)
│   ├── tum_pioneer.py         runs our SLAM on the TUM RGB-D Pioneer bags
│   ├── noise_stage.py         seeded sensor noise on a recording
│   ├── exploration_compare.py ours vs nearest-frontier
│   ├── audit.py               checks no ground truth reaches the estimator
│   └── data/                  scene geometry (used for scoring only)
├── tests/                     91 automated tests
├── runs/                      one folder per run: REPORT.md, metrics, trajectory
│                              (recording.npz stays local, it is git-ignored)
└── docs/
    ├── project/               panel guide, references, progress, objectives
    ├── results/               benchmark notes and result tables
    └── report_phase2/         Phase II report, slides, figures
```

---

## 7. Installation and setup

**Prerequisites**

- Python 3.12 (the version the recorded runs used)
- [CoppeliaSim EDU 4.5 or newer](https://www.coppeliarobotics.com/) installed on the same machine (the project talks to it on port 23000)
- Windows 11 was used for all recorded runs; no GPU is needed

**Install**

```bash
git clone https://github.com/yokshith09/Autonomous-Quadruped-SLAM-Navigation-Perception.git
cd Autonomous-Quadruped-SLAM-Navigation-Perception
pip install -r requirements.txt
pip install pytest
```

**Check the installation (no simulator needed)**

```bash
python -m pytest -q tests
python main_agentic.py --help
```

`pytest` should report `91 passed`.

---

## 8. Usage

### 8.1 Run a mission

1. Start **CoppeliaSim** and load a scene from the `scene/` folder. **Do not press play**: the script starts the simulation.
2. From the repository root:

| Scene | File | Command used for the final run |
|---|---|---|
| Scene 1: 10 x 10 m building with rooms | `scene/robot_working.ttt` | `python main_agentic.py --headless --max-time 1800` |
| Scene 2: 16 x 16 m rescue field with rubble and a damaged building | `scene/SearchRescueScene (1).ttt` | `python main_agentic.py --headless --max-time 2400` |

> The scene 2 file is not yet committed to this repository. Place it in `scene/` before running scene 2.

The scene's **file name selects its settings**: for `SearchRescueScene (1).ttt` the program reads `config/scenes/searchrescuescene.json` (leg-odometry calibration, gyro calibration time, map size, operator route, required waypoints). A scene without a file uses the defaults.

Each run writes `runs/<run_id>/` with `REPORT.md`, `metrics.json`, `truth_eval.json`, `trajectory.csv`, `agents.csv`, `progress.csv`, `manifest.json`, `artifacts/` (occupancy grid, knowledge graph, mission timeline) and `recording.npz` (git-ignored).

### 8.2 Options of `main_agentic.py`

| Option | Meaning |
|---|---|
| `--headless` | no live map window |
| `--max-time S` | mission length in simulated seconds (default 3000) |
| `--max-steps N` | stop after N simulation steps |
| `--stop-on-complete` | end the run as soon as no reachable frontier is left (default: run the full time) |
| `--frontier-strategy {ours,nearest}` | `nearest` = the classic nearest-frontier baseline (ignores the route) |
| `--narrow-gaps` | allow a 0.15 m clearance when no path exists at 0.20 m |
| `--odom-scale X` | floor calibration of leg odometry (default: from the scene profile, else 1.0) |
| `--show-estimate` | draw the estimated pose in the live window |
| `--record FILE` / `--no-record` | where to save the SLAM input recording, or skip it |
| `--ground-truth-nav` | drive with the true pose (for ablation only) |

### 8.3 Evaluate and benchmark

The commands below work on a run folder. Replay and benchmark commands need that run's local `recording.npz`, so they only work on runs you produced yourself.

| Task | Command |
|---|---|
| Replay SLAM on a recording | `python -m evaluation.slam_replay runs/<run_id>/recording.npz` |
| Ablation (remove one part at a time) | `python -m evaluation.ablate runs/<run_id>` |
| Odometry only and BreezySLAM on the same recording | `python -m evaluation.baselines runs/<run_id>/recording.npz --method odom breezy` |
| Cartographer on the same recording (Docker) | `python -m evaluation.cartographer_bench runs/<run_id>/recording.npz` |
| Add seeded sensor noise to a recording | `python -m evaluation.noise_stage runs/<run_id>/recording.npz out.npz --seed 1 --odom-noise 0.05` |
| Our SLAM on the TUM Pioneer sequences | `python -m evaluation.tum_pioneer <folder with the TUM bags>` |
| Ours vs nearest-frontier | `python -m evaluation.exploration_compare <scene_truth.json> <ours_run> <baseline_run> out.png "title"` |
| Operator route from a drawing | `python -m evaluation.route_from_drawing drawing.png out_plan.png` |
| Load a scene into the running simulator | `python -m evaluation.load_scene <file.ttt>` |
| Shareable results PDF | `python -m evaluation.results_pdf runs/<run_id>` |

> Command syntax was checked with `--help` or the script's documented usage. The simulator-dependent runs were not repeated while writing this README.

---

## 9. Implementation details

### Perception
Converts each depth pixel to a 3D point using the camera's focal length (`f = (image width / 2) / tan(FOV / 2)`, field of view 60 degrees). A full 3D cloud is too heavy to match 10 times a second on a CPU, so only a **slice** is kept: points between 4 cm and 20 cm above the body origin, with points on the robot's own body removed (22 cm radius). The robot is about 7 cm tall, so tabletops are not obstacles and it can walk under them. The result is a 2D scan of about 600 points. The agent also looks at the floor ahead to detect a **drop** (floor edge).

### SLAM
1. **Predict** the new pose from leg odometry (scaled by a per-scene floor calibration) and the gyro. The gyro bias is measured while the robot stands still at the start (scene 2 profile).
2. **Correct** by **point-to-line ICP** of the new scan against a **submap of recent keyframes** (8 in scene 1, 16 in scene 2).
3. **Gate**: a correction is used only if it **agrees with odometry**, and scans with too little structure (degenerate, such as long open floor) are skipped. In scene 2's open rubble field about 26% of scans pass; the rest rely on the legs.
4. **Loop closure** when a place is revisited, solved in a pose graph with a robust (DCS) cost so a wrong closure cannot bend the map.
5. Scene 1 additionally uses a Manhattan heading prior (walls at right angles to the start heading). Scene 2 does not, because rubble is not rectilinear.

### Mapping
A **log-odds occupancy grid** of 5 cm cells: each scan point raycasts free cells along the ray and an occupied cell at its end, and repeated readings build confidence. The grid is segmented into rooms, doorways are found, and obstacle blobs are labelled.

### Frontier exploration
A **frontier** is the border between known free floor and unknown space.
- If an operator route exists, the next **route waypoint** is the goal. Waypoints marked *required* (for example the passage through a building) are never skipped as blocked; others are skipped when unreachable or when the robot makes no progress toward them for 60 s.
- Otherwise frontier cells are grouped and the robot goes to a **viewpoint 0.5 m back from the unknown space**, scored by new area revealed and walking distance.
- Places where the robot got stuck, and doorways that failed twice, are remembered and retired.
- Goals inside unseen floor are planned **optimistically** through unknown cells instead of being dropped; progress is measured as remaining **path length**, not straight-line distance.
- When nothing reachable is left, the goal becomes the **start point** (or the profile's return point).

### Planning
A* over the occupancy grid with obstacles **inflated by 0.20 m** (4 cells), then path smoothing. A narrow-gap mode (0.15 m) is tried only when no path exists at 0.20 m, and near required waypoints.

### Locomotion
A **trot gait** (diagonal legs move together) over **6 joints**: a front and a back hip joint and four leg joints. The robot steers toward a point a little ahead on the path. In the simulator the heading is set directly (a simulation shortcut; see [limitations](#13-limitations)).
- **Stall watchdog**: no progress while commanded to move, or a jump in front-hip torque (measured: at most 0.0097 normalised while walking freely, at least 0.0222 when blocked), triggers a turn-away recovery of about 70 degrees and a `ROBOT_STUCK` event.
- **Drop check**: detects a floor edge ahead and stops (in one rescue-scene run it detected the south edge 0.44 m ahead).

### Supervisor
Keeps the mission state, an event timeline and a **knowledge graph**: *Room* and *Doorway* nodes, object entities with class, position and confidence, and links such as `CONNECTS_VIA`, `LEADS_TO` and `LOCATED_IN`. It is saved with every run.

### Failure behaviour
Agents are decoupled through the bus, so an agent that is late is simply read at its last message. Perception, SLAM, Mapping, Frontier, Planning and Locomotion each catch their own errors (`handle_error`: count and traceback) and keep running. Only the Supervisor has no such wrapper; an exception there ends the run. The final runs recorded zero agent errors.

---

## 10. How the system is measured

- **Ground truth for scoring only.** The simulator gives the true robot position (the **blue** path in the figures; the robot's own estimate is **orange**) and the true scene geometry. `evaluation/audit.py` checks that none of it reaches the estimator.
- **Position error: ATE RMSE.** At every moment, the distance between true and estimated position; square, average, square root. One number in cm, lower is better.
- **Map scores** against the real scene model: precision (of the walls drawn, how many are real), recall (of the real walls, how many were drawn), F1 (their balance), and the share of the real floor mapped as free.
- **Safety:** collisions are checked by the simulator (contact time); stuck events are counted.
- **Replay.** Every run saves what SLAM received each step. Replaying it offline reproduces the live result exactly, so results can be checked and other methods can be fed the **identical** data.
- **Ablation and robustness.** One part is removed at a time; sensor faults are injected with a fixed seed.
- **Unit tests:** 91 automated tests (`tests/`).

---

## 11. Results and benchmarks

All numbers below come from the repository's run folders and [`docs/results/`](docs/results/). Position error is ATE RMSE.

### 11.1 Final runs, two environments, same code

Scene 1: [`runs/20261115_001709`](runs/20261115_001709/REPORT.md) (30 min). Scene 2: [`runs/20261115_022940`](runs/20261115_022940/REPORT.md) (40 min).

| Measure | Scene 1: building | Scene 2: rescue field | Average |
|---|---|---|---|
| Position error (ATE RMSE) | 14.8 cm | 28.8 cm | **21.8 cm** |
| Map precision / recall / F1 | 93.1 / 84.9 / 88.8 % | 67.7 / 66.4 / 67.1 % | 80.4 / 75.7 / **78.0 %** |
| Real floor mapped as free | 94.2 % | 85.8 % | **90.0 %** |
| Collisions (contact time) | 0 s | 0 s | **0** |
| Stuck events (all recovered) | 1 | 5 | 3 |
| Control step, median / 95th percentile | 34 / 140 ms | 23 / 160 ms | |
| Process CPU, mean (simulator excluded) | 52 % of one core | 66 % of one core | |

**Scene 2 and the damaged building.** The operator route (70 waypoints) was meant to cross the building from its south entry to its north doorway. The true path shows this did **not** happen as one pass. The robot went into the building's west part from the south at about 185 s and left the same way at about 297 s. At about 602 s it entered through the **north gap**, reached the inner room at about 640 s (true position 0.86, 2.70) and left through the north gap at about 669 s. It never walked south to north through the building in one go, and it came within 0.61 m of the east-room waypoint but not closer than that. This is measured from `trajectory.csv`.

### 11.2 Localisation against other methods, identical recordings

Every method replays the **same** recorded scans, leg odometry and gyro of one run per scene and is scored against the same true path. Only the method changes. Scene 1: run 34 (30 min). Scene 2: run 19 (12 min).

| Method | Scene 1 | Scene 2 | Average |
|---|---|---|---|
| Odometry only (legs + gyro) | 291.4 cm | 15.7 cm | 153.6 cm |
| BreezySLAM (best of 11 settings) | 189.7 cm | 109.5 cm | 149.6 cm |
| Cartographer (best of 8 settings) | 341.5 cm | 85.2 cm | 213.4 cm |
| **Ours** | **11.7 cm** | **12.3 cm** | **12.0 cm** |

> **Why 12.0 cm here and 21.8 cm in 11.1?** This table uses the best recording per scene (and scene 2's is a shorter 12-minute run) so all methods can be replayed on identical data. The final full runs in 11.1 are longer and score 14.8 and 28.8 cm.
>
> BreezySLAM and Cartographer are tuned for 360-degree laser scanners; our camera sees 60 degrees. With BreezySLAM's matching switched off, it reproduces the odometry row to 0.1 cm, which confirms the data conversion. Details: [`benchmarks_slam_baselines.md`](docs/results/benchmarks_slam_baselines.md), [`benchmarks_cartographer.md`](docs/results/benchmarks_cartographer.md).

### 11.3 Exploration against nearest-frontier

Same scenes, same robot, same time. Only the goal rule changes (`--frontier-strategy nearest`, the classic method of Yamauchi, 1997).

| Measure | Ours, scene 1 / 2 | Nearest-frontier, scene 1 / 2 | Average: ours vs nearest |
|---|---|---|---|
| Real floor mapped as free | 94.2 / 85.8 % | 84.9 / 72.4 % | **90.0 vs 78.7 %** |
| Stuck events | 1 / 5 | 18 / 7 | **3 vs 12.5** |
| Position error | 14.8 / 28.8 cm | 17.5 / 36.2 cm | 21.8 vs 26.9 cm |
| Map F1 | 88.8 / 67.1 % | 89.1 / 52.1 % | 78.0 vs 70.6 % |
| Reached the building's inner room (scene 2) | yes, via the north gap | no, only the south edge for about 55 s | |

In scene 1 the two maps are equally accurate (F1 88.8 vs 89.1 %); the difference there is coverage and stuck events.

### 11.4 Public real-robot data: TUM RGB-D Pioneer

A real wheeled Pioneer robot with a Kinect, four recorded sequences, true path from motion capture. Our SLAM was run on a 2D scan made from the depth images plus the robot's wheel odometry. Published values for the other systems are from Merzlyakov and Macenski, arXiv 2107.07589.

| System | Input | 360 | slam | slam2 | slam3 | Average |
|---|---|---|---|---|---|---|
| ORB-SLAM3 (RGB-D), published | images | 105.9 | 211.8 | 170.9 | 199.2 | 172.0 cm |
| OpenVSLAM (RGB-D), published | images | 4.8 | 18.8 | 122.4 | 10.6 | 39.2 cm |
| RTABMap (RGB-D), published | images | 3.8 | 35.1 | 4.4 | 71.6 | 28.7 cm |
| Wheel odometry only | wheel odometry | 16.3 | 19.0 | 58.5 | 21.0 | 28.7 cm |
| **Ours, scene-2 settings** | depth scan + wheel odometry | 15.2 | 23.1 | 33.2 | 20.4 | **23.0 cm** |
| Ours, scene-1 settings | depth scan + wheel odometry | 17.8 | 19.2 | 38.3 | 21.7 | 24.3 cm |

This is a **system-level** comparison: the visual systems use only images, ours also uses wheel odometry, and the gain over the robot's own wheel odometry is small (23.0 / 24.3 vs 28.7 cm; clearly better only on `slam2`). Ours is scored in 2D, the published values in 3D (mean of 10 runs); RTAB-Map is better on 2 of 4 sequences. Our settings were not tuned for this dataset; both existing profiles are reported. Rerun 30 Dec 2026 on code 5376648 (before the F86 fix: 25.9 / 40.5 cm). See [`benchmarks_tum_pioneer.md`](docs/results/benchmarks_tum_pioneer.md) and [`paper_comparisons_2026-12-30.md`](docs/results/paper_comparisons_2026-12-30.md).

### 11.5 Ablation: does each part matter?

Replays of recorded runs with one part removed (ATE RMSE).

| Variant | Scene 1 | Scene 2 (3-seed mean) |
|---|---|---|
| Full system | **11.7 cm** | **11.0 cm** |
| No loop closure | 25.9 cm | 12.4 cm |
| Plain least-squares closure instead of robust | 27.3 cm | 9.3 cm |
| Scan-to-scan matching instead of keyframe submap | 131.8 cm | 29.0 cm |
| Point-to-point ICP instead of point-to-line | 291.4 cm (= odometry only) | 15.9 cm (= odometry only) |
| No degeneracy filter | 16.1 cm | 10.9 cm |
| No heading prior | 295.6 cm | not used |
| No stand-still gyro calibration | not used | 178.0 cm |
| Odometry only | 291.4 cm | 15.7 cm |

The submap is the largest single gain in scene 1; in scene 2 the gyro calibration is essential. On one scene 2 recording, a smaller submap or a plain pose graph scored slightly better than the adopted settings, so that choice is not settled ([`benchmarks_ablation_robustness.md`](docs/results/benchmarks_ablation_robustness.md)).

### 11.6 Robustness to seeded sensor faults (scene 2 recording, 3 seeds)

| Fault | Ours | Odometry only |
|---|---|---|
| None | 12.3 cm | 15.7 cm |
| Depth noise 1 cm / 3 cm | 13.6 / 11.1 cm | 15.7 / 15.7 cm |
| 20 % / 50 % of depth points dropped | 10.4 / 9.7 cm | 15.7 / 15.7 cm |
| Leg odometry noise 5 % / 10 % | 9.5 / 10.0 cm | 15.9 / 16.2 cm |
| Leg odometry scale error -5 % / +5 % | 15.9 / 15.7 cm | 31.9 / 30.7 cm |
| Leftover gyro bias 0.01 / 0.03 deg/s | 29.9 / 100.5 cm | 29.6 / 98.0 cm |

The system tolerates noisy depth and odometry, but **a gyro bias left uncorrected is not tolerated**, which is why the stand-still calibration exists.

### 11.7 Why the error is what it is

In scene 2 the position error stays near 11 cm for the first 17 minutes and then grows to 28.8 cm over 40 minutes. Replays show the cause is **distance, not heading**: removing the gyro's bias drift exactly did not lower the error, while on long open stretches only about 26 % of scans find enough structure to match, so position rests on leg odometry there.

---

## 12. Screenshots and demonstrations

**Demo video:** [Google Drive folder](https://drive.google.com/drive/folders/1RFVeb2BIp0LSHniS7wZZZ_BLYbO-NkT-?usp=sharing)

**Scene 1, building, 30-minute run.** Left: the scene layout. Right: the map the robot built, with the true path (blue) and its own estimate (orange).

<p align="center"><img src="docs/report_phase2/scene1.png" width="900" alt="Scene 1: layout, and the map built by the robot with true and estimated paths"></p>

**Scene 2, rescue field, 40-minute run.** The path enters the building's inner room from the north; it does not cross the building from south to north (see [11.1](#111-final-runs-two-environments-same-code)).

<p align="center"><img src="docs/report_phase2/scene2_full.png" width="900" alt="Scene 2: layout, and the map built by the robot with true and estimated paths"></p>

**Exploration progress, ours against nearest-frontier** (scene 2; share of the map window explored over time).

<p align="center"><img src="docs/report_phase2/explore_compare_scene2.png" width="620" alt="Explored share over time, ours vs nearest-frontier, scene 2"></p>

---

## 13. Limitations

- **Simulation only.** All navigation results come from CoppeliaSim. No real-robot run exists.
- **Simulation shortcut in turning.** The robot's heading is set directly by the script; only forward walking uses the gait. A real robot would have to turn with its legs.
- **Per-scene settings.** Leg-odometry calibration, gyro calibration time, map size and (in scene 2) the operator route and required waypoints are set in a scene profile. Some choices were made by replaying recorded runs. This is a tuned system, not a plug-and-play one.
- **The building was entered, not crossed.** In scene 2 the robot reached the building's inner room through the north gap, but never made the intended south-to-north crossing of the operator route in one pass.
- **Single live runs.** Each final result is one run per scene. Variation is measured only by seeded replay, not by repeated live runs.
- **Error grows over long open floor.** The camera sees 60 degrees, so open areas give few walls to match; in scene 2 about 74 % of scans are rejected and position relies on the legs.
- **Not a hard real-time loop.** The median control step (34 and 23 ms) fits the 50 ms tick of 20 Hz, but the 95th percentile (140 and 160 ms) does not, and a simulated 30-minute run took about 52 minutes of wall-clock time including the simulator.
- **Benchmark scope.** BreezySLAM and Cartographer are designed for 360-degree laser scanners, so the gap to them partly reflects that mismatch. The TUM comparison is system-level, and our gain over wheel odometry there is small.
- **Scene 1 best result is not reproducible.** Run 34 (11.7 cm) depends on a start heading that differs by 2 degrees from today's start; the final runs (14.8 cm) are the current-code figures.
- **Fault isolation is partial.** Six of the seven agents catch their own errors and keep running; an exception in the Supervisor ends the run.

---

## 14. Future scope

Not implemented yet.

- **Real-robot tests**, and replacing the direct heading shortcut with leg-driven turning.
- **Wider field of view or visual odometry** to cut drift on open floor.
- **Repeated live runs** with confidence intervals, and a re-decision of the scene 2 submap size on all recordings together.
- **Integration of scene understanding** (crime or not, emergency type, crime type) with the robot's camera stream.
- **Evidence handling:** tamper-evident logging (hash of the map log, region-of-interest clips) and cloud sync.
- **Remaining pipeline stages:** event trigger, decision, and battery-aware return.
- **Error containment in the Supervisor** too, as the other six agents already do (T14).

---

## 15. Documentation index

| Document | What it holds |
|---|---|
| [`docs/report_phase2/Phase2_Report.pdf`](docs/report_phase2/Phase2_Report.pdf) | Phase II report: design, results, benchmarks |
| [`docs/project/PANEL_GUIDE.md`](docs/project/PANEL_GUIDE.md) | Plain-language guide to the whole project |
| [`docs/project/REFERENCES.md`](docs/project/REFERENCES.md) | The main reference papers |
| [`docs/project/PROGRESS.md`](docs/project/PROGRESS.md) | Step-by-step history of changes and decisions |
| [`docs/results/`](docs/results/) | Benchmark notes: published comparison, SLAM baselines, Cartographer, TUM, ablation and robustness, best results |
| [`docs/project/OBJECTIVES.md`](docs/project/OBJECTIVES.md) | Measurement spec and baseline definition |
| [`docs/results/PROJECT_REPORT.pdf`](docs/results/PROJECT_REPORT.pdf), [`RESULTS.pdf`](docs/results/RESULTS.pdf) | Earlier reports from the October baseline run (superseded by the numbers above) |

**Reproducibility tags:** `best-sim-v3` (scene 1 best run), `rescue-best-v1` (scene 2 best run), `final-multi-env-v2` (final results across both scenes).
