"""Coverage exploration for the LIMO Pro: always take the route that shows the most new floor per second.

Frontier exploration stops at the edge of what has been SEEN. With a 12 m lidar a whole hall is seen from its doorway, so
the robot never drove into it (25 % of the lab floor in simulation). Here floor counts as covered only when the robot
has been within COVER_R of it with a clear view, so rooms behind a wall stay uncovered until it goes in. Each candidate
route is scored as (uncovered floor it passes) / (time it takes, turning included). Straight on through new floor
therefore wins over turning round, and floor already covered is worth nothing.
"""
import math

import numpy as np

from core import planner
from core.robot import norm_angle

from .bus import FrontierTargetMsg
from .frontier_agent import FrontierAgent

from numba import njit

COVER_R = (1.5, 0.8)     # m: a wide first pass that gets into every room, then a closer one for what is left
TURN_RAD_S = 0.5
TURN_EXTRA_S = 4.0       # a U-turn counts this much more than its duration: keep going the same way when it is close
START_S = 5.0            # fixed cost of any new target: prefers one long route to many short hops
MIN_GAIN_M2 = 0.25       # less new floor than this is not worth a trip
SWITCH_GAIN = 1.6        # an alternative must be this much better before the current route is dropped
LATTICE = 10             # cells (0.5 m) between candidate end points


def _rays(r, n):
    """Cell offsets of n straight rays of r cells."""
    a = 2.0 * np.pi * np.arange(n)[:, None] / n
    q = np.arange(r + 1)[None, :]
    return np.dstack([np.floor(0.5 + q * np.cos(a)), np.floor(0.5 + q * np.sin(a))]).astype(np.int32)


@njit(cache=True)
def _view(occ, covered, stamp, sid, cx, cy, ray, write):
    """Floor cells along the rays from (cx, cy) in clear view and not covered yet. write: mark them covered."""
    h, w = occ.shape
    n = 0
    for k in range(ray.shape[0]):
        for q in range(ray.shape[1]):
            x, y = cx + ray[k, q, 0], cy + ray[k, q, 1]
            if x < 0 or y < 0 or x >= w or y >= h or occ[y, x]:
                break
            if covered[y, x] or stamp[y, x] == sid:
                continue
            stamp[y, x] = sid
            n += 1
            if write:
                covered[y, x] = 1
    return n


@njit(cache=True)
def _routes(dist, occ, covered, cand, ray, sx, sy, yaw, res, speed, blocked, turn_s, extra_s, start_s, every):
    """Score the shortest route to each candidate. -> (score, gain in cells, length in m) per candidate."""
    h, w = dist.shape
    stamp = np.zeros((h, w), np.int32)
    out = np.zeros((cand.shape[0], 3))
    px = np.empty(4000, np.int32)
    py = np.empty(4000, np.int32)
    for i in range(cand.shape[0]):
        x, y = cand[i, 0], cand[i, 1]
        if blocked[y, x]:
            continue
        n, length = 0, 0.0
        while n < 4000:                              # walk down the distance field to the robot
            px[n], py[n] = x, y
            n += 1
            bd, bx, by = dist[y, x], -1, -1
            for dy in range(-1, 2):
                for dx in range(-1, 2):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and dist[yy, xx] < bd:
                        bd, bx, by = dist[yy, xx], xx, yy
            if bx < 0:
                break
            length += res * (1.4142 if bx != x and by != y else 1.0)
            x, y = bx, by
        if length < 0.4:
            continue
        gain = 0
        for q in range(n - 1, -1, -1):
            if (n - 1 - q) % every == 0 or q == 0:
                gain += _view(occ, covered, stamp, i + 1, px[q], py[q], ray, False)
        q = max(0, n - 1 - int(0.6 / res))           # where the route leads first
        a = math.atan2(py[q] - sy, px[q] - sx) - yaw
        a = abs((a + math.pi) % (2.0 * math.pi) - math.pi)
        t = length / speed + a / turn_s + extra_s * a / math.pi + start_s
        out[i, 0], out[i, 1], out[i, 2] = gain * res * res / t, gain, length
    return out


class CoverageAgent(FrontierAgent):
    """FrontierAgent with another choice of target. Return home, back-off and the published messages are inherited."""

    def __init__(self, bus, grid_ref=None, speed=0.12, **kw):
        super().__init__(bus, grid_ref=grid_ref, **kw)
        self.speed = speed                      # average, m/s
        self.passes = [np.zeros(grid_ref.grid_log_odds.shape, np.uint8) for _ in COVER_R]
        self.level = 0                          # index into COVER_R
        cells = [int(r / grid_ref.res) for r in COVER_R]
        self._fine = [_rays(r, 8 * r) for r in cells]            # to mark floor covered
        self._coarse = [_rays(r, 2 * r) for r in cells]          # to compare routes
        self.bad = []                           # (x, y, time) of targets that could not be reached
        self.target = None                      # (gx, gy)
        self._best = (float("inf"), 0.0)        # least route cost to the target so far, and when
        self._home_t = None
        self._far = 0.0                         # greatest distance from the start so far
        self._empty_t = None                    # since when nothing is left to cover
        self.home_len = 0.0                     # length of the way home, m
        self.state = "COVERAGE"
        self.covered_m2 = 0.0
        self.boxed_in = False                   # hardly any floor can be reached: ros2_main then backs the robot out

    def on_mission_event(self, e):
        if e.event_type in ("PATH_UNREACHABLE", "ROBOT_STUCK") and self.target is not None:
            self.bad.append((*self.grid.grid_to_world(*self.target), e.timestamp))
            self.target = None

    def on_pose(self, pose_msg):
        super().on_pose(pose_msg)
        g = self.grid
        self._far = max(self._far, math.hypot(pose_msg.x, pose_msg.y))
        occ = (g.grid_log_odds >= g.thresh_occ).astype(np.uint8)
        last = getattr(self, "_cover_pos", None)
        if last is None or math.hypot(pose_msg.x - last[0], pose_msg.y - last[1]) > 0.15:
            self._cover_pos = (pose_msg.x, pose_msg.y)
            for cov, ray in zip(self.passes, self._fine):
                _view(occ, cov, np.zeros(occ.shape, np.int32), 1, *g.world_to_grid(pose_msg.x, pose_msg.y), ray, True)

    def _publish(self, t, cell):
        wx, wy = self.grid.grid_to_world(*cell)
        msg = FrontierTargetMsg(timestamp=t, target_gx=int(cell[0]), target_gy=int(cell[1]), target_wx=wx, target_wy=wy,
                                room_id=-1, area=0, is_doorway=False)
        self.bus.publish("frontier/target", msg)
        return msg

    def _route_len(self, dist, cell):
        x, y, n = int(cell[0]), int(cell[1]), 0.0
        h, w = dist.shape
        for _ in range(4000):
            y0, x0 = max(0, y - 1), max(0, x - 1)
            sub = dist[y0:min(h, y + 2), x0:min(w, x + 2)]
            j, i = np.unravel_index(int(np.argmin(sub)), sub.shape)
            if sub[j, i] >= dist[y, x]:
                break
            n += self.grid.res * math.hypot(x0 + i - x, y0 + j - y)
            x, y = x0 + i, y0 + j
        return n

    def select_frontier(self, t):
        if self.grid is None or self.latest_pose is None:
            return None
        g, p = self.grid, self.latest_pose
        sx, sy = g.world_to_grid(p.x, p.y)
        dist, inflated = self._compute_geodesic_field(sx, sy)
        self.boxed_in = np.count_nonzero(np.isfinite(dist)) * g.res ** 2 < 1.0
        home = self.return_point
        if home is not None:
            d_home, cell = self._query_geodesic_dist(dist, *g.world_to_grid(*home), search_radius=10)
            if np.isfinite(d_home):
                self.home_len = self._route_len(dist, cell)
        if self.force_return and home is not None:
            return self._go_home(t, p, dist, inflated, d_home, cell)
        if self.temp_return:
            return self._finish(t, p.x, p.y, dist, inflated, "Stuck: backing off along the way home.")

        occ = (g.grid_log_odds >= g.thresh_occ).astype(np.uint8)
        ys, xs = np.nonzero(np.isfinite(dist[::LATTICE, ::LATTICE]))
        cand = np.column_stack([xs, ys]).astype(np.int32) * LATTICE
        if self.target is not None:
            c = self._query_geodesic_dist(dist, *self.target, search_radius=4)
            cand = np.vstack([np.array([c[1]], np.int32), cand]) if np.isfinite(c[0]) else cand
            if not np.isfinite(c[0]):
                self.target = None
        blocked = np.zeros(occ.shape, np.uint8)
        self.bad = [b for b in self.bad if t - b[2] < 60.0]
        if self.bad:
            wx, wy = g.grid_to_world(cand[:, 0], cand[:, 1])
            for bx, by, _ in self.bad:
                m = np.hypot(wx - bx, wy - by) < 0.5
                blocked[cand[m, 1], cand[m, 0]] = 1
        s = _routes(dist, occ, self.passes[self.level], cand, self._coarse[self.level], sx, sy, p.yaw, g.res, self.speed, blocked,
                    TURN_RAD_S, TURN_EXTRA_S, START_S, 8)
        s[s[:, 1] * g.res ** 2 < MIN_GAIN_M2, 0] = 0.0
        self.covered_m2 = float(np.count_nonzero(self.passes[-1])) * g.res ** 2
        k = int(np.argmax(s[:, 0])) if len(s) else 0
        if len(s) == 0 or s[k, 0] <= 0.0:
            self.target = None
            if t < self.route_after:
                return None                          # standing still for the gyro: the map is only starting
            if self.level + 1 < len(COVER_R) and not self.boxed_in:
                self.level += 1
                print(f"  [COVERAGE] wide pass done at {t:.0f} s: closer pass over what is left")
                return None
            if self.bad and any(t - b[2] > 20.0 for b in self.bad):
                self.bad = []                        # nothing else is left: give the failed places another try
                return None
            self._empty_t = t if self._empty_t is None else self._empty_t
            if self._far < 1.0:
                self.boxed_in = True                 # it never got away from the start: that is no finished mission
            if t - self._empty_t < 12.0 or home is None or self.boxed_in:
                return None                          # marks of people who have moved on fade while it waits
            print(f"  [COVERAGE] no uncovered floor left that can be reached ({self.covered_m2:.0f} m2 covered): going home")
            self.force_return = True
            return self._go_home(t, p, dist, inflated, d_home, cell)
        self._empty_t = None
        if self.target is not None:
            tx, ty = g.grid_to_world(*self.target)
            d_t = float(dist[cand[0, 1], cand[0, 0]])
            if d_t < self._best[0] - 0.2:
                self._best = (d_t, t)
            if t - self._best[1] > 20.0:
                self.bad.append((tx, ty, t))
                self.target = None
            elif math.hypot(tx - p.x, ty - p.y) > 0.6 and s[0, 0] > 0.0 and s[k, 0] < SWITCH_GAIN * s[0, 0]:
                return self._publish(t, self.target)
        self.target = (int(cand[k, 0]), int(cand[k, 1]))
        self._best = (float("inf"), t)
        wx, wy = g.grid_to_world(*self.target)
        print(f"  [COVERAGE] target ({wx:.2f}, {wy:.2f}): {s[k, 1] * g.res ** 2:.1f} m2 of new floor on a {s[k, 2]:.1f} m way")
        return self._publish(t, self.target)

    def _go_home(self, t, p, dist, inflated, d_home, cell):
        self.state = "RETURN"
        d = math.hypot(self.return_point[0] - p.x, self.return_point[1] - p.y)
        if d < 0.5 and self._home_t is None:
            self._home_t = t
        # As close as it gets: 0.15 m, or within 0.5 m when something now stands on the start point.
        if d < 0.15 or (d < 0.5 and t - self._home_t > 12.0):
            if not self.returned:
                print(f"  [COVERAGE] back at the start, {d:.2f} m from it by the robot's own estimate")
            self.returned = True
            return None
        if np.isfinite(d_home):
            self.return_mode = "direct"
            return self._publish(t, cell)
        return self._finish(t, p.x, p.y, dist, inflated, "Way home closed: going back along the driven path.")
