import math
import numpy as np
import cv2
from collections import deque

try:
    from numba import njit
except ImportError:  # optional: without numba the pure-Python loop gives the same map, much slower
    njit = None

GRID_RES = 0.05
ROBOT_RADIUS = 0.25

if njit is not None:
    @njit(cache=True)
    def _raycast_kernel(L, pts, rx, ry, rgx, rgy, x_min, x_max, y_min, y_max, res,
                        l_free, l_occ, l_min, l_max, thresh_occ):
        """Compiled twin of the Python loop in update_from_depth_points: same order, same float32 arithmetic."""
        height, width = L.shape
        n_upd = 0
        for i in range(pts.shape[0]):
            px, py, pz = pts[i, 0], pts[i, 1], pts[i, 2]
            if math.hypot(px - rx, py - ry) < 0.22:
                continue
            if not (x_min <= px <= x_max and y_min <= py <= y_max):
                continue
            if pz > 0.6:
                continue
            is_obstacle = pz >= 0.04
            pgx = max(0, min(int((px - x_min) / res), width - 1))
            pgy = max(0, min(int((py - y_min) / res), height - 1))
            x, y = rgx, rgy
            dx, dy = abs(pgx - rgx), abs(pgy - rgy)
            sx = 1 if rgx < pgx else -1
            sy = 1 if rgy < pgy else -1
            err = dx - dy
            while 0 <= x < width and 0 <= y < height:
                at_end = x == pgx and y == pgy
                if at_end:
                    if is_obstacle:
                        L[y, x] = min(l_max, L[y, x] + l_occ)
                    else:
                        L[y, x] = max(l_min, L[y, x] + l_free)
                elif L[y, x] >= thresh_occ:
                    break
                else:
                    L[y, x] = max(l_min, L[y, x] + l_free)
                n_upd += 1
                if at_end:
                    break
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    x += sx
                if e2 < dx:
                    err += dx
                    y += sy
        return n_upd
else:
    _raycast_kernel = None


def _raycast_lidar(L, pts, rx, ry, rgx, rgy, x_min, y_min, res, l_free, l_occ, l_min, l_max, thresh_occ, min_r):
    """One 2D lidar scan (LIMO): cells hit in this scan become more occupied, every other cell a ray passes becomes more
    free, occupied ones at half rate. _raycast_kernel stops a ray at an occupied cell and never clears it: right for a
    camera looking over low walls, but with the lidar everybody who walked past stayed in the map for ever."""
    h, w = L.shape
    seen = np.zeros((h, w), np.uint8)          # 1 = passed, 2 = hit in this scan
    ends = np.full((pts.shape[0], 2), -1, np.int32)
    for i in range(pts.shape[0]):
        if math.hypot(pts[i, 0] - rx, pts[i, 1] - ry) < min_r:
            continue
        ends[i, 0] = int(math.floor((pts[i, 0] - x_min) / res))
        ends[i, 1] = int(math.floor((pts[i, 1] - y_min) / res))
        if 0 <= ends[i, 0] < w and 0 <= ends[i, 1] < h:
            seen[ends[i, 1], ends[i, 0]] = 2
    n = 0
    for i in range(pts.shape[0]):
        ex, ey = ends[i, 0], ends[i, 1]
        if ex == -1 and ey == -1:
            continue
        x, y = rgx, rgy
        dx, dy = abs(ex - x), abs(ey - y)
        sx = 1 if x < ex else -1
        sy = 1 if y < ey else -1
        err = dx - dy
        while 0 <= x < w and 0 <= y < h and not (x == ex and y == ey):
            if seen[y, x] == 0:
                seen[y, x] = 1
                n += 1
                L[y, x] = max(l_min, L[y, x] + (l_free if L[y, x] < thresh_occ else l_free * np.float32(0.5)))
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
    for y in range(h):
        for x in range(w):
            if seen[y, x] == 2:
                L[y, x] = min(l_max, L[y, x] + l_occ)
                n += 1
    return n


if njit is not None:
    _raycast_lidar = njit(cache=True)(_raycast_lidar)

def bresenham_line(x1, y1, x2, y2):
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)
    sx = 1 if x1 < x2 else -1
    sy = 1 if y1 < y2 else -1
    err = dx - dy
    x, y = x1, y1
    while True:
        yield (x, y)
        if x == x2 and y == y2:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy

class BayesianOccupancyGrid:
    UNKNOWN = -1
    FREE = 0
    OCCUPIED = 1

    def __init__(self, x_min, x_max, y_min, y_max, resolution):
        self.x_min = x_min
        self.x_max = x_max
        self.y_min = y_min
        self.y_max = y_max
        self.res = resolution
        self.ray_origin = None   # callable -> (x, y) the lidar rays start from; None: the robot position
        self.lidar = False   # True (ros2_main.py): scans are complete 2D lidar scans, see _raycast_lidar
        self.width = int((x_max - x_min) / resolution) + 1
        self.height = int((y_max - y_min) / resolution) + 1
        
        # Log-odds probabilities: 0.0 is 50% (Unknown)
        self.grid_log_odds = np.zeros((self.height, self.width), dtype=np.float32)
        
        # Thresholds
        self.l_occ = 0.85     # Two hits mark occupied
        self.l_free = -0.4    # decrease when free
        self.l_max = 2.0      # Max certainty occupied
        self.l_min = -2.0     # Max certainty free
        self.thresh_occ = 1.0 # threshold to consider cell as OCCUPIED
        self.thresh_free = -0.5 # threshold to consider cell as FREE

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.x_min) / self.res)
        gy = int((wy - self.y_min) / self.res)
        return max(0, min(gx, self.width - 1)), max(0, min(gy, self.height - 1))

    def grid_to_world(self, gx, gy):
        # Cell centre. The corner (x_min + gx * res) floored back into the neighbour cell for about 22 % of cells
        # (float error), so waypoints and targets next to a wall landed in the wall's inflation.
        return self.x_min + (gx + 0.5) * self.res, self.y_min + (gy + 0.5) * self.res

    def get_state(self, gx, gy):
        val = self.grid_log_odds[gy, gx]
        if val >= self.thresh_occ:
            return self.OCCUPIED
        elif val <= self.thresh_free:
            return self.FREE
        else:
            return self.UNKNOWN

    def is_free(self, gx, gy):
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return self.get_state(gx, gy) == self.FREE
        return False

    def is_occupied(self, gx, gy):
        if 0 <= gx < self.width and 0 <= gy < self.height:
            return self.get_state(gx, gy) == self.OCCUPIED
        return True # out of bounds is implicitly occupied

    def update_from_depth_points(self, points_world, robot_pos, sample_rate=24):
        # Hot loop (about 40 % of wall time in the profile). Runs in the compiled numba kernel when available,
        # otherwise in the inlined Python loop below. Both keep the arithmetic and update order of the original
        # (each ray sees the cells earlier rays in the same scan changed), so the map is bit-identical either way.
        # Returns the number of cell updates.
        L = self.grid_log_odds
        # float32 like the grid, so the Python loop rounds like the kernel on NumPy 1.x too (NumPy 1.24 promoted
        # float32 + Python float to float64; NumPy 2 does not).
        l_free, l_occ, l_min, l_max = (np.float32(v) for v in (self.l_free, self.l_occ, self.l_min, self.l_max))
        thresh_occ = self.thresh_occ
        width, height = self.width, self.height
        x_min, x_max, y_min, y_max, res = self.x_min, self.x_max, self.y_min, self.y_max, self.res
        cells_updated = 0
        rx, ry = robot_pos[0], robot_pos[1]
        rgx, rgy = self.world_to_grid(rx, ry)

        # Free space at robot base
        if L[rgy, rgx] > self.thresh_free:
            L[rgy, rgx] = max(l_min, L[rgy, rgx] + l_free)
            cells_updated += 1

        pts = points_world[::sample_rate]
        if self.lidar:
            if self.ray_origin is not None:
                rx, ry = self.ray_origin()
                rgx, rgy = self.world_to_grid(rx, ry)
            return cells_updated + _raycast_lidar(
                L, np.ascontiguousarray(pts[:, :2], dtype=np.float64), float(rx), float(ry), rgx, rgy, x_min, y_min, res,
                l_free, l_occ, l_min, l_max, thresh_occ, 0.04)
        if _raycast_kernel is not None and L.dtype == np.float32 and getattr(pts, "dtype", None) == np.float64:
            f32 = np.float32
            return cells_updated + _raycast_kernel(L, np.ascontiguousarray(pts), float(rx), float(ry), rgx, rgy,
                                                   x_min, x_max, y_min, y_max, res, f32(l_free), f32(l_occ),
                                                   f32(l_min), f32(l_max), thresh_occ)

        # Downsample points for performance
        for pt in pts:
            px, py, pz = pt[0], pt[1], pt[2]

            if math.hypot(px - rx, py - ry) < 0.22:
                continue  # Ignore robot's own body
            if not (x_min <= px <= x_max and y_min <= py <= y_max):
                continue
            # Height filter: ground points (< 4 cm) are free, obstacle points (4 to 60 cm) occupied, higher ignored
            if pz > 0.6:
                continue
            is_obstacle = (pz >= 0.04)
            pgx = max(0, min(int((px - x_min) / res), width - 1))
            pgy = max(0, min(int((py - y_min) / res), height - 1))

            # Raycast robot -> point: cells before the endpoint become free; the ray stops at a known wall so the
            # camera cannot "see over" low walls and map the outside floor as free; the endpoint is updated only
            # if the ray reached it.
            x, y = rgx, rgy
            dx, dy = abs(pgx - rgx), abs(pgy - rgy)
            sx = 1 if rgx < pgx else -1
            sy = 1 if rgy < pgy else -1
            err = dx - dy
            while 0 <= x < width and 0 <= y < height:
                if x == pgx and y == pgy:
                    if is_obstacle:
                        L[y, x] = min(l_max, L[y, x] + l_occ)
                    else:
                        L[y, x] = max(l_min, L[y, x] + l_free)
                    cells_updated += 1
                    break
                if L[y, x] >= thresh_occ:
                    break
                L[y, x] = max(l_min, L[y, x] + l_free)
                cells_updated += 1
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    x += sx
                if e2 < dx:
                    err += dx
                    y += sy

        return cells_updated

    def is_occupied_inflated(self, gx, gy, radius_cells=4):
        """Check if cell (gx, gy) or any cell within radius_cells is OCCUPIED."""
        if not (0 <= gx < self.width and 0 <= gy < self.height):
            return True
        if self.get_state(gx, gy) == self.OCCUPIED:
            return True
        r_sq = radius_cells * radius_cells
        for dy in range(-radius_cells, radius_cells + 1):
            ny = gy + dy
            if 0 <= ny < self.height:
                for dx in range(-radius_cells, radius_cells + 1):
                    if dx * dx + dy * dy <= r_sq:
                        nx = gx + dx
                        if 0 <= nx < self.width:
                            if self.grid_log_odds[ny, nx] >= self.thresh_occ:
                                return True
        return False

    def detect_frontiers(self):
        # 1. Create a boolean mask of FREE and UNKNOWN cells
        is_free_mask = self.grid_log_odds <= self.thresh_free
        is_unknown_mask = (self.grid_log_odds > self.thresh_free) & (self.grid_log_odds < self.thresh_occ)
        
        # 2. Find edges where FREE touches UNKNOWN using morphological dilation
        kernel = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=np.uint8)
        free_dilated = cv2.dilate(is_free_mask.astype(np.uint8), kernel)
        frontier_edges = (free_dilated == 1) & is_unknown_mask
        
        # 3. Cluster into regions using connectedComponents and snap to medoid cell
        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(frontier_edges.astype(np.uint8), connectivity=8)
        
        frontiers = []
        for i in range(1, num_labels):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < 3:
                continue
            x0 = int(stats[i, cv2.CC_STAT_LEFT])
            y0 = int(stats[i, cv2.CC_STAT_TOP])
            bw = int(stats[i, cv2.CC_STAT_WIDTH])
            bh = int(stats[i, cv2.CC_STAT_HEIGHT])
            ry, rx = np.where(labels[y0:y0 + bh, x0:x0 + bw] == i)
            if len(rx) == 0:
                continue
            xs, ys = rx + x0, ry + y0
            # Subdivide very long frontier ribbons (> 28 cells) into two viewpoints
            if area > 28 and len(xs) >= 6:
                mid = len(xs) // 2
                for sub_xs, sub_ys in [(xs[:mid], ys[:mid]), (xs[mid:], ys[mid:])]:
                    mx, my = float(np.mean(sub_xs)), float(np.mean(sub_ys))
                    idx = int(np.argmin((sub_xs - mx) ** 2 + (sub_ys - my) ** 2))
                    frontiers.append((int(sub_xs[idx]), int(sub_ys[idx]), len(sub_xs)))
            else:
                cx, cy = float(centroids[i][0]), float(centroids[i][1])
                idx = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
                frontiers.append((int(xs[idx]), int(ys[idx]), area))
                
        return frontiers

    def get_grid_stats(self):
        free = np.sum(self.grid_log_odds <= self.thresh_free)
        occupied = np.sum(self.grid_log_odds >= self.thresh_occ)
        unknown = np.sum((self.grid_log_odds > self.thresh_free) & (self.grid_log_odds < self.thresh_occ))
        total = self.width * self.height
        explored_pct = (free + occupied) / total * 100.0
        return free, occupied, unknown, explored_pct


    def to_debug_image(self, slam_pos, slam_heading, true_pos=None, true_heading=None,
                       frontiers=None, path=None, trajectory=None,
                       blacklist_frontiers=None, scale=3):
        if frontiers is None: frontiers = []
        if trajectory is None: trajectory = []
        if blacklist_frontiers is None: blacklist_frontiers = set()

        img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        
        # Crisp Color Palette:
        # UNKNOWN -> Dark Charcoal Grey (50, 50, 50)
        # FREE    -> Clean Crisp Light Gray / White (235, 235, 235)
        # OCCUPIED-> Bright Crimson Red (20, 20, 220)
        img[(self.grid_log_odds > self.thresh_free) & (self.grid_log_odds < self.thresh_occ)] = (50, 50, 50)
        img[self.grid_log_odds <= self.thresh_free] = (235, 235, 235)
        img[self.grid_log_odds >= self.thresh_occ] = (20, 20, 220)
        
        # Planned path is yellow.  The actual SLAM pose trail is green, so it
        # is immediately clear to an evaluator where the robot has travelled.
        if path:
            for i in range(len(path) - 1):
                p1_gx, p1_gy = self.world_to_grid(path[i][0], path[i][1])
                p2_gx, p2_gy = self.world_to_grid(path[i+1][0], path[i+1][1])
                cv2.line(img, (p1_gx, p1_gy), (p2_gx, p2_gy), (0, 220, 255), 1)

        if len(trajectory) > 1:
            for i in range(len(trajectory) - 1):
                p1_gx, p1_gy = self.world_to_grid(*trajectory[i])
                p2_gx, p2_gy = self.world_to_grid(*trajectory[i + 1])
                cv2.line(img, (p1_gx, p1_gy), (p2_gx, p2_gy), (0, 255, 0), 2)
                
        # Draw frontiers
        for f in frontiers:
            fx, fy = f[0], f[1]
            cv2.circle(img, (fx, fy), 2, (255, 200, 0), -1) # Cyan frontier centroid

        # Draw blacklisted frontiers
        for f in blacklist_frontiers:
            bx, by = f[0], f[1]
            cv2.circle(img, (bx, by), 2, (0, 200, 255), -1) # Orange blacklisted
            cv2.line(img, (bx-1, by-1), (bx+1, by+1), (0, 0, 0), 1)
            cv2.line(img, (bx-1, by+1), (bx+1, by-1), (0, 0, 0), 1)

        # 1. SLAM Estimated Robot Body & Pose (MAGENTA / DEEP VIOLET)
        sgx, sgy = self.world_to_grid(slam_pos[0], slam_pos[1])
        r_cells = max(3, int(ROBOT_RADIUS / self.res))
        cv2.circle(img, (sgx, sgy), r_cells, (180, 0, 180), 2) # SLAM footprint outline
        cv2.circle(img, (sgx, sgy), 4, (255, 0, 255), -1)      # Bright Magenta center dot
        sax = int(sgx + 10 * math.cos(slam_heading))
        say = int(sgy + 10 * math.sin(slam_heading))
        cv2.line(img, (sgx, sgy), (sax, say), (255, 0, 255), 2) # Magenta heading vector arrow

        # 2. Ground Truth Robot Body & Pose (CYAN / ELECTRIC BLUE) & Drift Vector (YELLOW)
        if true_pos is not None:
            tgx, tgy = self.world_to_grid(true_pos[0], true_pos[1])
            cv2.circle(img, (tgx, tgy), r_cells, (200, 200, 0), 2) # Ground truth footprint outline
            cv2.circle(img, (tgx, tgy), 4, (255, 255, 0), -1)      # Bright Cyan center dot
            if true_heading is not None:
                tax = int(tgx + 10 * math.cos(true_heading))
                tay = int(tgy + 10 * math.sin(true_heading))
                cv2.line(img, (tgx, tgy), (tax, tay), (255, 255, 0), 2) # Cyan heading vector arrow
            
            # Yellow connecting line (Position Drift Vector)
            cv2.line(img, (tgx, tgy), (sgx, sgy), (0, 255, 255), 2)
        
        # Proximity sensor lookahead ring around SLAM pose
        look_dist = 0.30
        look_cells = int(look_dist / self.res)
        cv2.circle(img, (sgx, sgy), look_cells, (255, 120, 0), 1) # Blue sensor ring
        
        # Flip vertically for bottom-left grid origin
        img = cv2.flip(img, 0)
        
        if scale > 1:
            img = cv2.resize(img, (self.width * scale, self.height * scale), interpolation=cv2.INTER_NEAREST)
        
        # Add visual Legend overlay banner at top (Dark background, clear text)
        banner_h = 28
        legend_banner = np.ones((banner_h, img.shape[1], 3), dtype=np.uint8) * 15
        cv2.putText(legend_banner, "CYAN: Ground Truth | MAGENTA: SLAM | GREEN: Travel | YELLOW: Plan | RED: Wall | WHITE: Free",
                    (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        img = np.vstack([legend_banner, img])

        return img

def find_nearest_free(grid, gx, gy):
    q = deque([(gx, gy)])
    visited = {(gx, gy)}
    while q:
        cx, cy = q.popleft()
        if grid.is_free(cx, cy):
            return cx, cy
        for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < grid.width and 0 <= ny < grid.height and (nx, ny) not in visited:
                if grid.get_state(nx, ny) == grid.OCCUPIED:
                    continue
                visited.add((nx, ny))
                q.append((nx, ny))
    return gx, gy
