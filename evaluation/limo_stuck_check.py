"""Replay check for a LIMO run that got stuck: can the real A* planner reach the start from where the robot stopped,
with the saved map as it was, and after the recovery rung "clear" (ros2_main.recovery_clear)?
    python -m evaluation.limo_stuck_check runs/limo_20261216_144914
"""
import csv
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

from core.grid import BayesianOccupancyGrid, find_nearest_free
from core import planner


def main(run):
    L = np.load(os.path.join(run, "occupancy_log_odds.npy"))
    h = 8.0
    grid = BayesianOccupancyGrid(-h, h, -h, h, 0.05)
    assert grid.grid_log_odds.shape == L.shape
    rows = list(csv.DictReader(open(os.path.join(run, "trajectory.csv"))))
    path = [(float(r["est_x_m"]), float(r["est_y_m"])) for r in rows]
    end = SimpleNamespace(x=path[-1][0], y=path[-1][1], yaw=float(rows[-1]["est_yaw_rad"]))
    import ros2_main
    driven = np.zeros(L.shape, bool)
    for x, y in path[::2]:
        ys, xs = ros2_main.disk_cells(grid, x, y, 0.10)
        driven[ys, xs] = True
    frontier = SimpleNamespace(retired=SimpleNamespace(bucket=0.3))
    start, home = grid.world_to_grid(end.x, end.y), grid.world_to_grid(0.0, 0.0)
    print(f"run {run}: robot stopped at ({end.x:+.2f}, {end.y:+.2f}), {math.hypot(end.x, end.y):.2f} m from the start")
    for label in ("map as saved", "after recovery 'clear'"):
        grid.grid_log_odds = L.copy()
        planner.PASSABLE = None
        if label != "map as saved":
            ros2_main.recovery_clear(grid, None, frontier, driven, end)
            planner.PASSABLE = driven
        s = find_nearest_free(grid, *start)
        g = find_nearest_free(grid, *home)
        for cells in (6, 5):
            p = planner.a_star_search(grid, s, g, clearance_cells=cells)
            n = len(p) if p else 0
            length = sum(math.dist(p[i], p[i + 1]) for i in range(n - 1)) if n > 1 else 0.0
            print(f"  {label:24s} clearance {cells * 0.05:.2f} m: path home {'FOUND, %.1f m' % length if p else 'NONE'}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "runs/limo_20261216_144914")
