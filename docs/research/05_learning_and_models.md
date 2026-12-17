# 05 - Learning and models: can we train agents or put models inside?

Research only. No code changed. Date: 2026-12-17. Repo: `Agentic_pipeline`, branch `limo-ros2-robot`.

## 0. How to read this report

- **Verified** = I confirmed title, authors, year and arXiv id through the arXiv API on 2026-12-17.
- I read only titles and metadata. I did **not** read the full papers. What I say about their results is from general
  knowledge and is marked "(from memory)". Venue names are also "(from memory)" unless stated. No numbers are quoted.
- Our own facts come from `docs/results/limo_robot_runs_2026-12-16.md` and `docs/project/OVERVIEW.md`.

Short answer to the owner: **Yes, models can be put in. But not to fix today's three problems first.** Those problems
are mostly logic and geometry bugs (clearance rule, frontier vs planner disagree, no scan-match home check, loop too
slow). Learning on top of a wrong rule will learn the wrong rule. Fix the rule, then tune with cheap search, then
(maybe) learn one small piece.

## 1. Our problems, mapped to what learning can and cannot do

| Our problem (from 16 Dec runs) | Real cause (from our notes) | Would learning help? |
|---|---|---|
| Ends early, 2-3 m driven, wall 0.4 m beside start | 0.30 m clearance closes the gap; frontier says `GeoDist: infm` | No. It is a parameter/rule issue. Tuning helps (sec 4). |
| Frontier says reachable, planner says not | Two agents use different passable rules | No. Plain bug. |
| Spins on the spot for 80 s (run 170020) | Bad camera floor fit made fake obstacles all round | No. Sensor sanity check (already added). |
| Thinks it is home but is ~1 m away | Odometry drift, no scan match to start scan | Classical fix first (scan matching). Learned place recognition is optional, later (sec 2.5). |
| Loop p95 90-206 ms vs 50 ms step | Not proven; recording or new checks | Any model makes this worse. Measure first. |
| "Robot should keep moving, plan another path" (owner's car idea) | Recovery ladder exists but fires late | A small chooser could help (sec 4.2). |

Important: all of our 7 stage runs show failure modes of **hand-written rules at tight places**. This is where
classical methods are weak and where learning papers claim gains, but those papers train for days on GPUs (sec 3).

## 2. What learning has replaced or helped in an exploration stack

### 2.1 Learned goal / frontier selection (high-level)

| Work | What it is | Evidence level |
|---|---|---|
| Chaplot, Gandhi, Gupta, Salakhutdinov. **Learning to Explore using Active Neural SLAM.** arXiv 2004.05155 (2020). Verified. ICLR 2020 (from memory) | Modular: a learned mapper + pose estimator, a learned global policy that picks a long-term goal on the map, then a **classical planner (fast marching)** and a learned local policy. Trained with RL in Habitat/Gibson. | Reported better coverage than frontier and pure-RL baselines in sim, and sim-to-real on a robot (from memory). Uses RGB-D and GPU training. |
| Cao et al. (first author Yuhong Cao). **ARiADNE: A Reinforcement learning approach using Attention-based Deep Networks for Exploration.** arXiv 2301.11575 (2023). Verified (first author Yuhong Cao). ICRA 2023 (from memory) | Attention network over a **graph of the map's frontier-like nodes**; RL picks the next waypoint. Output goes to a classical path/controller. | Reported shorter paths than frontier/ next-best-view planners in simulated maps (from memory). Code is public (UNVERIFIED link). Trained in simulation on 2D maps, not on camera images. |
| Chen et al. **Autonomous Exploration Under Uncertainty via Deep Reinforcement Learning on Graphs.** arXiv 2007.12640 (2020). Verified (first author Fanfei Chen). | Graph neural network + RL chooses frontier-like targets with a pose-uncertainty reward. | Close to our drift problem (uncertainty-aware exploring). Simulation results (from memory). |
| Calzolari et al. **A Graph-Based Reinforcement Learning Approach with Frontier Potential Based Reward for Safe Cluttered Environment Exploration.** arXiv 2504.11907 (2025). Verified. | Graph RL with a frontier-based reward, safety focus. | Recent; I did not read it. |

Why this fits us: our "Frontier" agent already outputs a goal and the A* planner executes it. The learned part would
replace only the **goal scoring**. Same message `frontier/target`. Safety layer untouched.

What it would help: "ends early" only if the early end is due to bad goal choice. Our early ends are due to
`GeoDist: infm` (nothing reachable), so a better scorer has nothing to score. **Low value now.**

Cost: ARiADNE-style needs a 2D grid simulator that generates many random maps. We have an occupancy grid and 5 cm
maps. Training is days of CPU/GPU time to reproduce (from memory), plus our own reward design.

### 2.2 Learned local planner / end-to-end lidar to velocity

| Work | Notes |
|---|---|
| Tai, Paolo, Liu. **Virtual-to-real Deep RL: Continuous Control of Mobile Robots for Mapless Navigation.** arXiv 1703.00420 (2017). Verified. | 10 range readings + target to velocity, trained in sim, run on a real small robot. Classic reference for 2D-lidar-like input. |
| Long et al. **Towards Optimally Decentralized Multi-Robot Collision Avoidance via Deep RL.** arXiv 1709.10082 (2017). Verified. | Lidar to velocity policy, many robots; sim then real robots (from memory). |
| Chen, Everett, Liu, How. **Socially Aware Motion Planning with Deep RL.** arXiv 1703.08862 (2017). Verified (first author Yu Fan Chen). | Crowd navigation; needs pedestrian state. Not our case. |
| Xie et al. **DRL-VO.** arXiv 2301.06512 (2023). Verified. | DRL with a velocity-obstacle input for crowds on a real robot (from memory). |
| Zhang et al. **Learn to Navigate Maplessly with Varied LiDAR Configurations: A Support Point-Based Approach.** arXiv 2010.10209 (2020). Verified. | Directly about different lidar setups. Our LIMO lidar is 220 deg front only, so a policy trained on 360 deg would not transfer. |

Honest view: these policies navigate to a **given goal** and avoid obstacles. They are still known (general
literature) to fail in dead ends and to give no guarantee. They do not fix "robot is boxed in by the map". A learned
local policy would replace our pure pursuit + safety stop, which are the parts that **protect the robot**. Do not.

### 2.3 Learned traversability

Learn "is this floor safe" from camera or depth. For LIMO indoors on flat floor, we already fit a floor plane. Our
only camera failure (170020) was a bad fit, which the new range check handles. Learned traversability helps on rough
outdoor terrain (UNVERIFIED survey not searched). **Not needed.**

### 2.4 Learned stuck detection / recovery choice

I searched arXiv for papers on learned stuck recovery for mobile robots. I found no clear match (query returned
nothing relevant). I did not find a verified paper, so I cannot claim prior art. APPL family below is the closest
verified idea (learn to change planner parameters when the robot is in trouble).

### 2.5 Learned loop closure / place recognition

| Work | Notes |
|---|---|
| Arandjelovic et al. **NetVLAD.** arXiv 1511.07247 (2015). Verified (id/title seen; first author not checked). | Image place recognition. Needs camera images, GPU-trained. |
| Chen et al. **OverlapNet: Loop Closing for LiDAR-based SLAM.** arXiv 2105.11344 (2021). Verified. | For 3D lidar. We have 2D lidar. |
| Xu et al. **DiSCO: Differentiable Scan Context with Orientation.** arXiv 2010.10949 (2020). Verified. | 3D lidar descriptor. |

For our "am I home" problem, the classical answer is simpler: correlative scan matching of the current scan against
the scan saved at start, plus a position-error gate. A learned descriptor is overkill for one known place (the start).
**Skip learned loop closure.**

## 3. Hybrid design: learning proposes, classical executes

Reason this is the standard recommendation for real robots (general robotics practice; support below):

1. A learned policy has no proof it will not drive into a wall in a state it never saw. A classical layer (clearance
   check, safety stop, speed limit) can veto.
2. The learned part can be tested offline and switched off. If it fails, the robot falls back to the old logic.
3. Debugging stays possible. We already have an audit trail (`episodic_memory`, run folders).

Verified support:
- Active Neural SLAM (above) is itself a hybrid: learned goal, classical planner.
- Brunke et al. **Safe Learning in Robotics: From Learning-Based Control to Safe Reinforcement Learning.** arXiv
  2108.06266 (2021). Verified. A survey on safety layers, constraints and safe RL.
- Xiao et al. **APPL: Adaptive Planner Parameter Learning.** arXiv 2105.07620 (2021). Verified (journal version of
  APPLD, 2004.00116; also APPLR 2011.00397 and APPLI 2011.00400, all verified). The idea: keep the classical planner
  (like move_base DWA) and learn **which parameters** to use in which situation, from demonstration, from RL, or
  from human interventions. Reported better results than fixed parameters in tight spaces (from memory). **This is the
  closest match to our "tight place near wall" failures.**

Proposed shape for us (design idea only):

```
observation (map patch, clearance, stall time, recoveries so far)
        -> small chooser -> one of: {clearance 0.30, clearance 0.25, narrow mode, clear, spin, return, ...}
        -> existing planner / locomotion / safety execute it
```

The chooser outputs a **discrete label or a bounded parameter**. Safety limits stay hard-coded.

## 4. Cheap learning options that fit a course timeline

### 4.1 Parameter tuning by search (CMA-ES / Bayesian optimisation)

- **What:** treat a run as a function: parameters in, score out. Parameters: clearance margin, fallback margin,
  recovery timers, frontier utility weights, stall timeout. Score: area explored, minus stalls, minus contacts,
  plus "returned home within X cm" (true pose from simulator or mock, scoring only, as repo rules require).
- **Tools:** CMA-ES (Hansen; the `cma` Python package) or Optuna/BoTorch Bayesian optimisation. I did not verify a
  paper id for CMA-ES (UNVERIFIED); the tool names are well known. A BO review exists: Shahriari et al., "Taking the
  Human Out of the Loop" (IEEE Proc. 2016, from memory; not found on arXiv by my title query, so UNVERIFIED id).
- **Helps:** early finish at wall starts (the clearance numbers are exactly the suspect), recovery timing, frontier
  weights.
- **Data/compute:** each trial = one mock run (`evaluation/limo_mock.py`) or sim run. Mock runs are cheap (minutes,
  CPU). 100-300 trials is typical for 5-10 parameters (from memory). Needs noise handling: run each setting on
  several start poses, including wall-side starts.
- **Effort:** 2-4 days (a runner script, a scoring function, scenes with wall-side starts).
- **Risks:** overfitting to mock scenes; mock is not real (sensor noise, 153 ms loops). Mitigation: keep final values
  rounded and sanity check on the robot. Never let it tune safety limits (stop distance, max speed).
- **Verdict: best value now.** It needs no model at inference. Zero Jetson cost.

### 4.2 Contextual bandit for recovery choice

- **What:** the recovery ladder (`clear, spin, return`) is a fixed order. A bandit learns which first action works
  best given context (stall time, free cells around, wall side, distance to start). Reward: moved > 0.5 m within 10 s.
- **Helps:** repeated spinning, long stalls (runs 164553, 170020 stall 46 s and 85 s).
- **Data:** needs many stuck episodes. We have only 3-4 wall-start runs on the real robot. Mock/sim can generate more
  by random start poses near walls. A simple table or logistic model is enough. No GPU.
- **Effort:** 3-5 days including logging every recovery attempt with context and outcome.
- **Risks:** small data; the real reward is delayed; changing action order could cause new contact. Keep action set
  limited to ones already deemed safe.
- **Verdict:** good second step, after the logging exists. Offline first: replay logged episodes, compare against the
  fixed ladder, only then enable.

### 4.3 Small learned stuck predictor

- **What:** from the last 5-10 s of features (progress, rotation without translation, planner failures, GeoDist
  inf), predict "will be stuck for > 20 s". Triggers recovery earlier. Gradient-boosted trees or logistic regression
  (scikit-learn), tiny.
- **Helps:** early stalls: 12 s, 22 s, 38 s, 46 s, 85 s stalls in our table.
- **Data:** labels from run folders (`trajectory.csv`, stall events). We have about 25 recent robot/mock run folders in
  `runs/limo_2026121*`; labels can come from true motion. Small but possibly enough for a 5-feature model.
- **Risk:** a hand rule like "turned > 360 deg with < 0.3 m progress" probably gets 80% of the gain with no model
  (my judgement). Try the rule first; use the model only if the rule is not enough.
- **Verdict:** optional; a rule first.

### 4.4 Imitation learning from existing data

- Data: ros2 bags in `runs/*/bag` hold lidar + odometry + commands. Commands came from our own planner, so a cloned
  policy can at best equal the planner it copies. Gain is only if we add **human teleop** examples in tight places.
- A verified recent paper asks exactly "ready?": Selvaraj et al. **Are Learning-Based Approaches Ready for
  Real-World Indoor Navigation? A Case for Imitation Learning.** arXiv 2507.04086 (2025). Verified title; I did not
  read the conclusion. (UNVERIFIED what it concludes.)
- **Effort:** high (collect teleop, train, test). **Verdict:** later or never.

### 4.5 Offline evaluation instead of training

Cheap and useful: replay bags through `ros2_main.py --no-drive` and score "would the new rule have stalled?".
This is evaluation, not learning, but it is the same data pipeline that any later learning needs.

## 5. Training pipeline: what is realistic

| Item | Reality for us |
|---|---|
| Simulator | CoppeliaSim is what we have; its Python API is slow for RL (our run: 30-40 min simulated = about 50 min wall). That gives few samples. For RL, a fast 2D grid or lidar raycast simulator (numpy/numba) is needed, like ARiADNE style. Our mock (`limo_mock.py`) is closest; check its step speed (UNVERIFIED). |
| Other simulators | Gazebo (ROS 2 friendly), Habitat (Savva et al., **Habitat: A Platform for Embodied AI Research**, arXiv 1904.01201, 2019, verified; image-based indoor scenes), Isaac Sim (heavy; needs an NVIDIA GPU; do we have one? UNVERIFIED). Habitat/Isaac is overkill for 2D lidar. |
| Scale in papers | DD-PPO (Wijmans et al., arXiv 1911.00357, 2019, verified) trained on billions of frames with many GPUs (title says 2.5 Billion Frames). Far beyond a course. |
| Sim-to-real gap for 2D lidar | Smaller than for cameras: ranges are geometric. Still real gaps: sensor noise, lidar 220 deg field of view, dropouts on glass/black surfaces, latency (our loop p95 90-206 ms), wheel slip. Tai et al. 2017 (verified) trained in sim and ran on a real robot with low-dimensional range input. |
| Domain randomisation | Randomise map layouts, start poses near walls, lidar noise and dropout, latency 0-200 ms, field of view 220 deg, friction. Cheap in a numpy simulator. |
| Data we already hold | Run folders with `trajectory.csv`, bags, REPORT.md; useful for offline tests and for a stuck-predictor, too little for RL. |
| Compute | Tuning/bandit/stuck-model: laptop CPU, hours. Graph RL like ARiADNE: GPU for a day or more (from memory, UNVERIFIED for our setting). |
| Inference on Jetson CPU | Small MLP/GNN (under ~1M params) via onnxruntime CPU: sub-millisecond to a few ms (my estimate, unmeasured). Python 3.8 + Foxy: check onnxruntime wheel availability for aarch64 (UNVERIFIED). TensorRT needs the Jetson GPU; the task says CPU, so avoid. Our loop is already too slow; any model must run off the control path (like Frontier at 2 Hz). |
| Safety | Learned output only as a goal or discrete choice; classical clearance + safety stop veto; kill switch; first tests in mock, then robot at 0.15 m/s with a person holding the stop. |

## 6. Where LLM / VLM agents fit

Verified examples:
- Ahn et al. **Do As I Can, Not As I Say** (SayCan), arXiv 2204.01691 (2022). An LLM picks high-level skills, a value
  function checks which skills are feasible.
- Shah et al. **LM-Nav**, arXiv 2207.04429 (2022). LLM + CLIP + a visual navigation model to follow text instructions.
- Shah et al. **ViNT: A Foundation Model for Visual Navigation**, arXiv 2306.14846 (2023).
- Yokoyama et al. **VLFM: Vision-Language Frontier Maps for Zero-Shot Semantic Navigation**, arXiv 2312.03275 (2023).
  A vision-language model scores **frontiers** by how likely they lead to a target object.
- Yuan et al. **Exploring the Reliability of Foundation Model-Based Frontier Selection in Zero-Shot Object Goal
  Navigation**, arXiv 2410.21037 (2024). Title says reliability is examined; I did not read the findings.

Fit for us:
- Good: mission level ("search each room for X, report"), explaining a run, writing the REPORT. Our pipeline has
  stages 3-7 (Trigger, Perceive, Decide, Store, Sync) outside this repo. An LLM can sit at "Decide".
- Bad: low-level control, stall recovery, clearance. Latency of seconds, can hallucinate, no guarantee.
- Jetson, offline: a CPU-only Jetson cannot run a useful VLM in real time (my judgement, unmeasured). Calls to a
  cloud LLM need network; a first-response robot may have none. Use an LLM only on a laptop/base station, at low rate,
  and only to pick among already-safe options.
- Our "agents" are named agents, not LLM agents. Calling an LLM framework "agent" would add dependencies with no
  gain for the three problems.
- The owner's Video-Mamba + GConv model (scene understanding) is perception for stage 4; it does not touch
  navigation, and the VideoMamba repo is separate and not integrated (OVERVIEW.md).

## 7. Recent research (2023-2026)

Verified through arXiv API (title, authors, year, id). I did not read full texts. "Used for" is my reading of the
title, so treat as UNVERIFIED beyond the title.

**Learned exploration (RL, graph RL)**
- Cao et al., ARiADNE, arXiv 2301.11575 (2023). Attention RL on a graph for exploration.
- Calzolari et al., Graph-Based RL with Frontier Potential Based Reward for Safe Cluttered Environment Exploration,
  arXiv 2504.11907 (2025).
- Search for 2024-2026 "deep RL autonomous exploration" with lidar and real robot returned no result with my
  query, so I do not claim more. A wider search is a follow-up.

**Foundation / VLM-guided exploration**
- Yokoyama et al., VLFM, arXiv 2312.03275 (2023).
- Yuan et al., Reliability of Foundation Model-Based Frontier Selection, arXiv 2410.21037 (2024).
- Kuang et al., OpenFMNav: Open-Set Zero-Shot Object Navigation via Vision-Language Foundation Models, arXiv
  2402.10670 (2024).
- Debnath et al., SemNav: A Model-Based Planner for Zero-Shot Object Goal Navigation Using Vision-Foundation Models,
  arXiv 2506.03516 (2025).
- Bhatt et al., VLN-Zero: Rapid Exploration and Cache-Enabled Neurosymbolic Vision-Language Planning for Zero-Shot
  Transfer in Robot Navigation, arXiv 2509.18592 (2025).
- Chen et al., SocialNav: Training Human-Inspired Foundation Model for Socially-Aware Embodied Navigation, arXiv
  2511.21135 (2025).
- All use cameras and GPU-class models, with object-goal tasks. Not a fit for our lidar/CPU/no-goal setting.

**Learned local navigation**
- Xie et al., DRL-VO, arXiv 2301.06512 (2023).
- Lian et al., A Transferability Metric Using Scene Similarity and Local Map Observation for DRL Navigation, arXiv
  2306.04910 (2023). Relevant idea: predict whether a trained policy will transfer to a new scene.
- Li et al., DRL-TH: Temporal Graph Attention and Hierarchical Fusion for UGV Navigation in Crowded Environments,
  arXiv 2512.24284 (2025).
- Liu et al., Neural-Primitive: End-to-end Local Planner with Primitive-based Imitation Learning for Autonomous
  Flight, arXiv 2608.20948 (2026). Drone, not our platform.
- Selvaraj et al., Are Learning-Based Approaches Ready for Real-World Indoor Navigation? A Case for Imitation
  Learning, arXiv 2507.04086 (2025).

**Sim-to-real for small robots**
- Xu et al., KinematicRL: A Sim-to-Real RL Framework for Social Navigation With Kinodynamic Feasibility, arXiv
  2606.12042 (2026).
- Li et al., EleNav: Sim-to-Real Social Navigation in Dynamic Elevator Scenes with a Code World Model, arXiv
  2612.07016 (2026).
- Abeywansa et al., Sim-to-Real Transfer of Vision-Language Navigation in Continuous Environments Using an
  Ackermann-Steered Mobile Robot, arXiv 2610.07192 (2026). Ackermann like LIMO in one mode (UNVERIFIED if LIMO
  is the robot used).
- Older base: Tai et al. 1703.00420 (2017), Long et al. 1709.10082 (2017).

Reading from this list (judgement): recent work is mostly camera/GPU and social/crowd navigation. The 2D-lidar,
CPU-only, unknown-building exploration niche is thinly covered by what I found. That favors the hybrid, cheap path.

## 8. Ranked recommendation

**Now (before any learning)**
1. Fix the rule bugs the notes already name: shared passable/clearance rule between frontier and planner; scan
   match to the start scan before "home"; measure the loop-time cost. Without these, learning has bad input.
2. Add logging for learning later: for each stall/recovery store context features, action, outcome, true pose (for
   scoring only). Cost is small. This data is needed by every option below.

**Next (1-2 weeks, fits course)**
3. **CMA-ES / Bayesian-optimisation tuning of parameters on the mock + wall-side start scenes** (sec 4.1). Best
   value for effort. No inference cost. Keep safety limits fixed.
4. **Rule-based stuck trigger**, then optionally a tiny stuck predictor (sec 4.3).
5. **Contextual bandit or APPL-style chooser for recovery action / planner parameter set** (sec 4.2, sec 3), offline
   evaluated on logs first.

**Later (only if time and a GPU)**
6. Graph-RL frontier/goal scorer (ARiADNE style) trained in a fast numpy 2D simulator, behind the existing
   `frontier/target` message with the classical planner and safety layer unchanged.
7. LLM at the "Decide" stage on a base-station laptop, not on the robot.
8. The owner's Video-Mamba + GConv model as the perception stage (separate repo), not as a navigation fix.

**Do NOT**
- Do not replace pure pursuit, safety stop or clearance with an end-to-end lidar-to-cmd_vel policy.
- Do not train RL inside CoppeliaSim as is (too slow; samples too few).
- Do not run a VLM/LLM in the control loop or on the Jetson CPU for stuck recovery.
- Do not add a learned model to fix a bug that is a wrong rule (clearance, frontier-planner mismatch).
- Do not let ground truth reach any model input (repo rule); use it for scoring only.
- Do not claim learning results without run folders; "one live run is one sample".

## 9. Open items I could not verify
- Venues for ARiADNE (ICRA 2023) and Chen et al. 2020 (IROS 2021) from memory only.
- CMA-ES and Bayesian-optimisation primary paper ids: not searched successfully.
- Whether the Jetson has onnxruntime wheels for Python 3.8 aarch64, and the actual mock simulator speed.
- Whether a learned stuck/recovery paper exists (my one arXiv query found none; not exhaustive).
- Full text of every paper in sec 7.
