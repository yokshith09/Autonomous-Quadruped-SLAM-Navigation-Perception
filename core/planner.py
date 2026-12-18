import math
import heapq
import cv2
import numpy as np
from core.grid import bresenham_line

# Hard clearance kept between any path and occupied cells, in 5 cm cells. The robot's footprint radius is about 0.13 m
# (legs at rest; more while they swing), so the former 3 cells (0.15 m) left about 2 cm for localization error and the
# robot brushed walls and Cylinder3 in live runs 10 and 11. On the final maps of runs 5, 6 and 8 all 7 real rooms stay
# reachable up to 4 cells (0.20 m); doorways start to close at 5 (0.25 m). Shared by A*, smoothing and the frontier
# agent's walking-distance field, which must agree on what is reachable.
CLEARANCE_CELLS = 4
ESCAPE_CELLS = 8   # 0.40 m: margin-free radius around the robot's own cell (covers the 0.25 m contact mark + 0.20 m margin, minus overlap)
CLEARANCE_KERNEL = (2 * CLEARANCE_CELLS + 1, 2 * CLEARANCE_CELLS + 1)
NARROW_CLEARANCE_CELLS = 3   # 0.15 m: tried only when no route exists at CLEARANCE_CELLS (gaps of ~0.35 m and up)
LETHAL_CLEARANCE_CELLS = 3   # 0.15 m lethal radius in graded mode (> HALF_WIDTH 0.11 m + 4 cm)
NARROW_GAPS = False          # main_agentic --narrow-gaps; off keeps scene-1 results reproducible
GRADED_COST = False          # LIMO (ros2_main.py): lethal at LETHAL_CLEARANCE_CELLS, soft cost out to SOFT_CLEARANCE_M
SOFT_CLEARANCE_M = 0.35      # center-to-center distance (~0.30 m clearance from occupied cells)
SOFT_COST_WEIGHT = 4.0       # additive penalty factor at lethal edge, decaying linearly to 0 at SOFT_CLEARANCE_M
PASSABLE = None              # bool grid of floor the robot's body has driven over (LIMO, ros2_main.py): passable even
                             # inside the clearance margin, unless now truly occupied. None in the simulator.


def open_driven(inflated, occ):
    """The robot has physically driven over these cells, so the margin around nearby (often false) obstacle marks must
    not close them. LIMO run limo_20261216_144914: the margin sealed the robot in a 1.7 m2 pocket on its own path."""
    if PASSABLE is not None and PASSABLE.shape == inflated.shape:
        inflated[PASSABLE & (occ == 0)] = 0


def kernel_for(cells: int):
    return (2 * cells + 1, 2 * cells + 1)


def graded_masks(grid, occ, start=None, clearance_cells: int = CLEARANCE_CELLS):
    """Build (inflated_mask, dist_to_wall_m) shared by A*, smoothing, and the frontier geodesic field."""
    lethal = LETHAL_CLEARANCE_CELLS if GRADED_COST else clearance_cells
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, kernel_for(lethal))
    inflated = cv2.dilate(occ, kernel, iterations=1)
    if start is not None:
        clear_margin_near(inflated, occ, *start)
    open_driven(inflated, occ)
    dist_to_wall = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 3) * grid.res
    return inflated, dist_to_wall


def graded_penalty_grid(dist_to_wall: np.ndarray, res: float) -> np.ndarray:
    """Per-cell additive cost multiplier (0 in open floor >= SOFT_CLEARANCE_M, rising to SOFT_COST_WEIGHT near lethal)."""
    span = max(0.05, SOFT_CLEARANCE_M - LETHAL_CLEARANCE_CELLS * res)
    pen = np.clip((SOFT_CLEARANCE_M - dist_to_wall) / span, 0.0, 1.0) * SOFT_COST_WEIGHT
    return pen.astype(np.float32)


def clear_margin_near(inflated, occ, sx, sy):
    """The robot is standing at (sx, sy), so the clearance margin around its own position must not hold it there:
    within ESCAPE_CELLS only truly occupied cells block (in place). Live run 30: three remembered contacts (single
    cells, each with a 0.20 m margin) closed a ring around the robot; it stood idle for the rest of the mission with
    every target "unreachable"."""
    h, w = inflated.shape
    if not (0 <= sx < w and 0 <= sy < h):
        return
    y0, y1 = max(0, sy - ESCAPE_CELLS), min(h, sy + ESCAPE_CELLS + 1)
    x0, x1 = max(0, sx - ESCAPE_CELLS), min(w, sx + ESCAPE_CELLS + 1)
    yy, xx = np.ogrid[y0:y1, x0:x1]
    near = (xx - sx) ** 2 + (yy - sy) ** 2 <= ESCAPE_CELLS ** 2
    inflated[y0:y1, x0:x1][near] = occ[y0:y1, x0:x1][near]


def a_star_search(grid, start, goal, smooth=False, clearance_cells: int = CLEARANCE_CELLS, allow_unknown: bool = False):
    """
    A* search algorithm for grid path planning with obstacle clearance margin.
    start: (gx, gy) grid coordinates
    goal: (gx, gy) grid coordinates
    Returns list of world coordinates [(x, y), ...]
    """
    if start == goal:
        return [grid.grid_to_world(*start)]

    # Hard obstacle clearance for collision avoidance (and soft wall-clearance field)
    occ = (grid.grid_log_odds > grid.thresh_occ).astype(np.uint8)
    inflated_mask, dist_to_wall = graded_masks(grid, occ, start=start, clearance_cells=clearance_cells)
    penalty = graded_penalty_grid(dist_to_wall, grid.res) if GRADED_COST else None

    # Traversable = known free space with 1-cell raycasting pinholes closed. Large unknown regions (e.g. behind a
    # wall the camera has not seen) stay blocked, so paths cannot cut through unexplored space.
    free = (grid.grid_log_odds <= grid.thresh_free).astype(np.uint8)
    if allow_unknown:   # optimistic: unseen floor counts as passable (operator-route targets only, F83)
        free = (grid.grid_log_odds < grid.thresh_occ).astype(np.uint8)
    traversable = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0

    def is_inflated(x, y):
        if 0 <= x < grid.width and 0 <= y < grid.height:
            return inflated_mask[y, x] > 0
        return True

    # If start is inside inflation margin (robot near wall), find closest non-inflated free cell
    if is_inflated(*start):
        best_dist = float('inf')
        alt_start = start
        for r in range(1, 12):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    cand = (start[0] + dx, start[1] + dy)
                    if 0 <= cand[0] < grid.width and 0 <= cand[1] < grid.height:
                        if not is_inflated(*cand) and grid.is_free(*cand):
                            d = math.hypot(dx, dy)
                            if d < best_dist:
                                best_dist = d
                                alt_start = cand
            if best_dist < float('inf'):
                start = alt_start
                break

    # If goal is inside inflation margin (frontier on wall edge), find closest non-inflated free neighbor
    if is_inflated(*goal):
        best_dist = float('inf')
        alt_goal = goal
        for r in range(1, 8):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    cand = (goal[0] + dx, goal[1] + dy)
                    if 0 <= cand[0] < grid.width and 0 <= cand[1] < grid.height:
                        if not is_inflated(*cand) and grid.is_free(*cand):
                            d = math.hypot(dx, dy)
                            if d < best_dist:
                                best_dist = d
                                alt_goal = cand
            if best_dist < float('inf'):
                goal = alt_goal
                break

    if start == goal:
        return [grid.grid_to_world(*start)]

    def heuristic(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def get_neighbors_with_cost(s):
        neighbors = []
        cx, cy = s
        dirs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        for dx, dy, base_cost in dirs:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < grid.width and 0 <= ny < grid.height:
                if is_inflated(nx, ny):
                    continue
                # Prevent diagonal corner clipping
                if abs(dx) == 1 and abs(dy) == 1:
                    if is_inflated(nx, cy) or is_inflated(cx, ny):
                        continue
                
                # Plan through known free space only: unknown cells may lie behind a wall the camera has not seen.
                if not traversable[ny, nx] and (nx, ny) != goal:
                    continue
                cost = base_cost
                
                # Soft clearance penalty: prefer staying away from walls in open areas,
                # while passing through narrow doorways when no wider route exists.
                if penalty is not None:
                    cost += base_cost * float(penalty[ny, nx])
                else:
                    d_wall = dist_to_wall[ny, nx]
                    if d_wall < 0.28:
                        cost += (0.28 - d_wall) * 1.5

                neighbors.append(((nx, ny), cost))
        return neighbors

    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    g_score = {start: 0}

    closed = set()
    while open_set:
        _, current = heapq.heappop(open_set)
        if current in closed:
            continue  # stale queue entry: this cell was already expanded at a lower cost
        closed.add(current)

        if current == goal:
            path = []
            while current in came_from:
                path.append(grid.grid_to_world(*current))
                current = came_from[current]
            path.append(grid.grid_to_world(*start))
            path.reverse()
            return path

        for neighbor, cost in get_neighbors_with_cost(current):
            tentative_g = g_score[current] + cost
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score, neighbor))

    return []  # No path found

def _line_of_sight(grid, p1, p2, inflated_mask=None, dist_to_wall=None, min_wall_m=0.0):
    gx1, gy1 = grid.world_to_grid(*p1)
    gx2, gy2 = grid.world_to_grid(*p2)
    path = list(bresenham_line(gx1, gy1, gx2, gy2))
    for i in range(len(path)):
        cx, cy = path[i]
        if not (0 <= cx < grid.width and 0 <= cy < grid.height):
            return False
        if not grid.is_free(cx, cy):
            return False
        if inflated_mask is not None and inflated_mask[cy, cx] > 0:
            return False
        if dist_to_wall is not None and min_wall_m > 0.0 and dist_to_wall[cy, cx] < min_wall_m - 1e-6:
            return False
        # Diagonal check to prevent corner cutting
        if i > 0:
            px, py = path[i-1]
            dx, dy = cx - px, cy - py
            if abs(dx) == 1 and abs(dy) == 1:
                if grid.get_state(cx, py) == grid.OCCUPIED or grid.get_state(px, cy) == grid.OCCUPIED:
                    return False
    return True

def smooth_path(grid, path, min_spacing=0.20, clearance_cells: int = CLEARANCE_CELLS):
    if len(path) <= 2:
        return path
    
    # Safety clearance mask for line of sight
    occ = (grid.grid_log_odds > grid.thresh_occ).astype(np.uint8)
    inflated_mask, dist_to_wall = graded_masks(
        grid, occ, start=grid.world_to_grid(*path[0]) if GRADED_COST else None, clearance_cells=clearance_cells)
    if GRADED_COST:
        wp_d = [float(dist_to_wall[gy, gx]) for gx, gy in (grid.world_to_grid(px, py) for px, py in path)]
    else:
        wp_d = None

    smoothed = [path[0]]
    i = 0
    while i < len(path) - 1:
        farthest = i + 1
        for j in range(len(path) - 1, i, -1):
            min_wall_m = min(SOFT_CLEARANCE_M, min(wp_d[i:j + 1])) if wp_d is not None else 0.0
            if _line_of_sight(grid, path[i], path[j], inflated_mask, dist_to_wall if wp_d is not None else None, min_wall_m):
                farthest = j
                break
        smoothed.append(path[farthest])
        i = farthest

    final = [smoothed[0]]
    for k in range(1, len(smoothed)):
        px, py = final[-1]
        nx, ny = smoothed[k]
        d = math.hypot(nx - px, ny - py)
        if d > min_spacing * 2:
            n_segments = int(d / min_spacing)
            for s in range(1, n_segments):
                t = s / n_segments
                final.append((px + t * (nx - px), py + t * (ny - py)))
        final.append((nx, ny))
    return final
