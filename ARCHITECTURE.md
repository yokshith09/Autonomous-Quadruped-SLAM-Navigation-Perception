# Agentic Pipeline Architecture Diagram

## System Overview

A single-process, seven-agent SLAM and exploration system running in CoppeliaSim (zero-GPU, CPU-only). The robot explores an unknown indoor building room-by-room, building an occupancy map, detecting frontiers, planning paths, and walking toward unexplored areas.

## Architecture Diagram (Layered Pipeline)

```
┌─────────────────────────────────────────────────────────────────────┐
│                         INPUT LAYER                                    │
│  ┌─────────────┐  depth + RGB frames  ┌─────────────────────────┐ │
│  │  CoppeliaSim│ ──────────────────▶│     Perception Agent    │ │
│  │   (ZMQ)     │                      │  (agents/perception)    │ │
│  └─────────────┘                      └─────────────────────────┘ │
│           │ depth, rgb, odometry, gyro                                     │
└───────────┴─────────────────────────────────────────────────────────────┘
                                                    │
                                                    ▼
┌─────────────────────────────────────────────────────────────────────┐
│                        CORE MODULES                                    │
│  ┌─────────────────┐  2D scan  ┌─────────────────┐  odom+gyro  ┌─────────────┐ │
│  │  Sensors        │ ──────────▶│  SLAM Agent     │ ──────────▶ │  Robot &    │ │
│  │  (core/sensors) │  raw frames │  (agents/slam)  │  core/slam  │  Gait       │ │
│  └─────────────────┘             └─────────────────┘             └─────────────┘ │
│           │                                                                │
└─────────────────────────────────────────────────────────────────────┘
                                                    │
                                                    ▼
┌─────────────────────────────────────────────────────────────────────┐
│                    MAP-BASED PROCESSING                               │
│  ┌─────────────────┐  scan data  ┌─────────────────┐  map/grid  ┌─────────────┐ │
│  │  Mapping Agent  │◄──────────│  Frontier Agent │◄──────────│  Planning   │ │
│  │  (agents/mapping)│ scan + pose │  (agents/frontier)│  (agents/plan)│ │
│  │  + core/grid    │  + pose     │  detects       │  A* search  │ │
│  │                 │             │  rooms + door- │  + smooth   │ │
│  └─────────────────┘             │  ways           │  paths      │ │
│                                  └─────────────────┘             │ │
│                                                                     │ │
│  ◄─────────────────────── Knowledge Graph + Events ────────────────► │ │
│                                                                     │ │
└─────────────────────────────────────────────────────────────────────┘
                                                    │
                                                    ▼
┌─────────────────────────────────────────────────────────────────────┐
│                        EXECUTION LAYER                                 │
│  ┌─────────────────┐  gait + heading  ┌─────────────────┐  loco. │ │
│  │  Locomotion     │◄─────────────│  Planning Agent │◄─────────│  Agent      │ │
│  │  (agents/locom) │  commands    │  (agents/planning)│   │ │
│  │  + core/robot   │              │  publishes     │  │ │
│  └─────────────────┘              │  plan/path      │  └─────────┘ │ │
│                                    │ │                    │ │ │
│                ┌───────────────────────┴───────────────────────┘ │ │
│                │  Actuation (control/actuation)  │              │ │
│                ▼                                         │              │ │
│     ┌─────────────────┐                     ┌──────────────┐ │ │
│     │  Supervisor     │                     │  Evaluation  │ │ │
│     │  (agents/super) │                     │  (eval/)      │ │ │
│     │  + episodic   │                     │  + compare   │ │ │
│     │    memory       │                     │    runs      │ │ │
│     └─────────────────┘                     └──────────────┘ │ │
│                                                           │ │ │
│              ┌───────────────────────┴───────────────────────┘ │ │
│              │  Artifacts (runs/<id>/, reports/, metrics)      │ │ │
│              ▼                                                 │ │ │
│   ┌───────────────────────┐  Run artifacts + PDF report    │ │ │
│   │  Knowledge graph JSON   │  mission_timeline.md      │ │ │
│   │  accuracy_results/      │  latest_metrics.json      │ │ │
│   └───────────────────────┘                           │ │ │
└─────────────────────────────────────────────────────────────────────┘
```

## Component Details

### Input Layer (10 Hz)
- **CoppeliaSim**: ZMQ Remote API provides depth camera (Kinect), RGB camera, robot joint states, simulated gyro
- No ground-truth pose read during estimation (audited integrity constraint)

### Core SLAM / ICP (10 Hz)
- **Point-to-Line Metric ICP** with kinematic odometry + gyro prior + loop closure PGO
- Keyframe-based loop closure detection using ORB features
- Pose estimation: (x, y, yaw) with RMSE residual tracking
- Loop closure: detects revisited places, corrects accumulated error

### Mapping (10 Hz)
- **Bayesian Occupancy Grid**: 220×220 cells @ 5 cm resolution, bounds ±5.5m
- Log-odds update via Bresenham raycasting from depth points
- Room segmentation: Watershed on distance transform
- Doorway detection: interface between adjacent free-space regions
- Semantic entity extraction: "wall" and "chair" clusters by blob size

### Frontier Agent (1 Hz)
- **Geodesic Wavefront**: 8-connected BFS distance map with inflated walls
- Monotonic angular sweep: consistent rotational clearing direction
- Room-by-room exploration: systematic intra-room sweep → doorway penetration → global exploration
- Stall detection: watchdog based on progress timeout + leg load
- Recovery: turn-away from obstacle, then resume exploration

### Planning (5 Hz)
- **A* Search**: over known free space with 15 cm safety margin
- Line-of-sight shortcut smoothing on world coordinates
- Cooldown-based replanning guard (4.0s active path, 1.0s cooldown)

### Locomotion (20 Hz)
- **Sinusoidal quadruped gait**: speed command 0.75, calibrated speed curve
- Pure-pursuit waypoint tracking with 40 cm lookahead
- Proximity safety envelope: repel from close obstacles
- Anti-stuck watchdog: detects leg load + position stagnation
- Recovery turn: turn-away from obstacle (70° heading change)

### Supervisor (2 Hz)
- **Spatial Knowledge Graph**: rooms, doorways, entities (walls, chairs)
- **Episodic Memory**: timeline of mission events (room entered, loop closure, doorway transited)
- Doorway registration and matching across re-segmentations

### Evaluation
- Ground-truth trajectory from simulator (scoring only)
- Metrics: ATE RMSE, drift, map accuracy, F1 score, explored % 
- Comparison with published systems
- Ablation studies: removing scan matching, wall-direction prior, loop closure, degeneracy filter

## Key Architectural Principles

1. **Single-threaded, one process**: All agents run cooperatively in one Python process, stepped in order each simulation tick

2. **In-process message bus**: `MessageBus` with threading lock for publish/subscribe — no parallel processes, no ROS 2

3. **Closed-loop SLAM by default**: SLAM estimate used for navigation; ground-truth nav only for ablation

4. **No simulator ground-truth in estimator**: Automatic audit confirms estimator never reads simulator pose during SLAM processing

5. **5 cm grid resolution**: 220×220 cells = ±5.5m workspace, sufficient for room-scale indoor navigation

6. **Iterative room exploration**: Systematically clear one room at a time via doorways before moving to next

7. **No GPU**: All processing on CPU; SLAM update ~10.6 ms, map update ~20.3 ms per tick

8. **Integrity-first design**: `evaluation/audit.py` checks that no ground truth leaks into the estimator; SLAM never calls simulator pose functions

## Data Flow (End-to-End)

1. **Camera → Perception**: Depth + RGB → body-frame 3D points → radial self-masking → 2D obstacle scan
2. **Scan → SLAM**: ICP pose estimation with odometry + gyro → loop closure → SLAM pose (x, y, yaw, rmse)
3. **SLAM → Mapping**: Pose + scan → Bayesian grid update → room labels + doorways
4. **Mapping → Frontier**: Grid + pose → geodesic wavefront → observable, reachable frontiers
5. **Frontier → Planning**: Best frontier → A* path → smoothed waypoints
6. **Planning → Locomotion**: Waypoints → gait commands + heading steer → motor commands
7. **Locomotion → Robot**: Motor commands → simulated joint motion → odometry + gyro (feedback loop)
8. **Robot → SLAM**: Odometry + gyro accumulate → drift correction via loop closures
9. **All → Supervisor**: Mission events → knowledge graph → timeline → evaluation metrics
10. **All → Evaluation**: Trajectory + grid metrics → accuracy scores vs. ground truth

## Failure Modes & Safeguards

- **Tipped robot**: Body tilt >45° → legs stop, report event, ignore camera
- **Leg stall**: Load ratio >0.015 for 12 steps → recovery turn away from obstacle
- **Path unreachable**: A* returns empty → publish PATH_UNREACHABLE event → replan
- **Robot stuck**: No progress toward goal for 15s → publish ROBOT_STUCK event → recovery
- **Loop closure drift**: Keyframe-based PGO correction; degeneracy filter maintains observability

## Quality Profile

- **Good** (10 metrics): Localization accuracy, mapping precision/recall, CPU efficiency
- **Improve** (12 metrics): Exploration completion, mapping accuracy, object detection
- **Poor** (16 metrics): Overall exploration coverage, speed vs. published systems