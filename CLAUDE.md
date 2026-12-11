# CLAUDE.md

Quadruped robot that explores an unknown building in CoppeliaSim, maps it and returns to its start. Seven Python agents
on a publish/subscribe bus; depth camera + leg odometry + gyro; CPU only, no ROS. Course 23CSE498 Phase II, team G040
(navigation half of a seven-stage first-response pipeline). Simulation only.

## Read first

| File | When |
|---|---|
| `docs/project/OVERVIEW.md` | Purpose, requirements, what is and is not built |
| `docs/project/ARCHITECTURE.md` | Modules, actual scheduling, topics, data flow, scene profiles, run outputs |
| `docs/project/DECISIONS.md` | Why things are as they are; **section C lists rejected ideas: check before proposing SLAM changes** |
| `docs/project/KNOWN_ISSUES.md` | Bugs, limits, debt, and **wrong claims in older docs/slides** |
| `docs/project/TASKS.md` | Open / partial / blocked work |
| `docs/project/PROGRESS.md` | Dated history; append an entry after every step |
| `README.md` | Public description, commands, final result tables |
| `docs/project/FIXES.md` | Fix register F1-F83 with evidence |
| `docs/results/` | Benchmark notes and result tables |
| `docs/report_phase2/` | Phase II report and slides (LaTeX) |

## Commands

```powershell
python -m pytest -q tests                       # 91 tests, ~30 s, no simulator needed
python main_agentic.py --help
python main_agentic.py --headless --max-time 1800   # needs CoppeliaSim running, scene loaded, NOT playing
python -m evaluation.slam_replay runs/<id>/recording.npz
python -m evaluation.ablate runs/<id>
```

More commands (baselines, Cartographer, TUM, noise, nearest-frontier comparison): `README.md` section 8.3.
The loaded scene's **file name** selects `config/scenes/<name>.json`; there is no scene flag.

## Rules for working in this repo

- **Branch:** work on `improve/exploration`. Never change `main` without the owner's approval. Pushing to
  `improve/exploration` is allowed.
- **Commits:** the owner is the sole author. **Never add Claude/Anthropic co-author or "Generated with" lines** to
  commits, PRs or files (owner's rule; history was rewritten once to remove them).
- **Ground truth is for scoring only.** Never let simulator truth reach SLAM, mapping or planning (except the explicit
  `--ground-truth-nav` ablation). The integrity checks (`evaluation/audit.py`, no CLI) run inside every run's
  `REPORT.md`; check them after touching sensing or SLAM, e.g.
  `python -c "from evaluation.audit import audit; print(audit('runs/<id>'))"`.
- **Never fabricate or round numbers into claims.** Every number must come from a run folder, a replay or
  `docs/results/`. Check claims against `trajectory.csv` (true path) not the robot's own log. Mark estimates as such.
- **Replay before live.** Test SLAM changes on recordings (`slam_replay`, multi-seed means for scene 2) before a live
  run. One live run is one sample.
- **Ask before** long simulator runs (30-40 min simulated, ~50 min wall clock), destructive git commands, or deleting
  run folders. Preserve tags `best-sim-v3`, `rescue-best-v1`, `final-multi-env-v2` and the final run folders
  `runs/20261115_001709`, `runs/20261115_022940`.
- **Do not edit the old history** in `PROGRESS.md`; add a dated correction instead. Update `TASKS.md` and
  `KNOWN_ISSUES.md` when state changes.
- Slides and report: change only what is asked.

## Gotchas

- Declared agent rates (10/10/10/1/5/20/2 Hz) are **not** what runs: the loop steps at 0.05 s and calls agents by step
  count (actual 20/20/20/2/4/20/2 Hz). See `ARCHITECTURE.md` section 2.
- `recording.npz` is git-ignored: replays work only on runs made on this machine (backups in
  `E:\project_phase1\best_results_backup`).
- `scene/SearchRescueScene (1).ttt` is untracked.
- Windows console is cp1252: keep printed text ASCII.
- Heading is set directly in simulation (`core/robot.py:129-143`); the robot has 6 joints, not 12.
- The untracked root `ARCHITECTURE.md` / `archify/` are an old diagram-tool output; the maintained one is
  `docs/project/ARCHITECTURE.md`.
