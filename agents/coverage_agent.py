"""Coverage exploration for the LIMO Pro: always take the route that shows the most new floor per second.

Frontier exploration stops at the edge of what has been SEEN. With a 12 m lidar a whole hall is seen from its doorway, so
the robot never drove into it (25 % of the lab floor in simulation). Here floor counts as covered only when the robot
has been within COVER_R of it with a clear view, so rooms behind a wall stay uncovered until it goes in. Each candidate
route is scored as (uncovered floor it passes) / (time it takes, turning included). Straight on through new floor
therefore wins over turning round, and floor already covered is worth nothing.

Rooms come first: a room behind a doorway is entered to its middle, nearest room first, and is not dropped on the way. By
the coverage score alone the robot looked into a room from the door, counted that floor as covered and turned back (robot
runs limo_20261221_143620, _144912, _150122: at all three doors).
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
MIN_GAIN_PER_M = 0.2     # m2 per metre driven: no long way over explored floor for a small patch at its end
SWITCH_GAIN = 1.6        # an alternative must be this much better before the current route is dropped
STUCK_R = 1.0            # no target or room this close to a place where the robot was boxed in (run 161134: a 1.6 m2
                         # corner 0.75 m from where it was stuck for 100 s was chosen as a room twice more)
ROOM_MIN_M2 = 1.5        # seen floor that makes a part of the map a room worth entering
ROOM_MAX_M2 = 30.0       # more floor than this is a hall, covered with the rest, not room by room (simulated lab: a
                         # "room" seen as 7.9 m2 from its door was 77 m2 of hall and took the whole time share)
ROOM_IN_M = 0.5          # driven this far well inside a room (or at its middle): it has been entered
DOOR_M = 0.95            # openings up to about this width separate rooms
ROOM_DONE = 0.85         # a room is explored when this share of its floor is covered by the close pass
ROOM_MIN_S = 25.0        # least time given to a room, s
ROOM_GOAL_MAX_S = 120.0  # most time spent getting into one room before trying the others
ROOM_DETOUR_M = 1.0      # the way to the room got this much longer: the map showed a longer way round
ROOM_S_PER_M2 = 0.75     # x / speed: time a room needs per m2 of its floor (simulation, 4 x 3 m rooms: 86 % in 34-40 s at 0.25 m/s)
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


def split_rooms(log_odds, thresh_free, thresh_occ, res):
    """Rooms of the map: (label per floor cell, 0 = none; label per cell well inside a room, 0 = near a wall or door).
    Floor is cut wherever it is narrower than DOOR_M. Furniture (marks smaller than 1 m) does not cut it."""
    import cv2
    occ = (log_odds >= thresh_occ).astype(np.uint8)
    space = cv2.morphologyEx((log_odds <= thresh_free).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) & (1 - occ)
    ys, xs = np.nonzero(space)
    inner = np.zeros(occ.shape, np.int32)
    if len(ys) == 0:
        return inner, inner
    win = np.s_[max(0, ys.min() - 2):ys.max() + 3, max(0, xs.min() - 2):xs.max() + 3]
    o, sp = occ[win], space[win]
    _, lab, st, _ = cv2.connectedComponentsWithStats(cv2.dilate(o, np.ones((3, 3), np.uint8)), connectivity=8)
    small = np.maximum(st[:, cv2.CC_STAT_WIDTH], st[:, cv2.CC_STAT_HEIGHT]) * res < 1.0
    small[0] = False
    sp = (sp | small[lab]).astype(np.uint8)
    core = (cv2.distanceTransform(sp, cv2.DIST_L2, 5) * res > DOOR_M / 2).astype(np.uint8)
    _, lab, st, _ = cv2.connectedComponentsWithStats(core, connectivity=8)
    big = st[:, cv2.CC_STAT_AREA] * res ** 2 > 0.3
    big[0] = False
    lab = np.where(big[lab], lab, 0)
    inner[win] = lab
    full = lab.astype(np.float32)
    for _ in range(int(0.8 / res)):
        g = cv2.dilate(full, np.ones((3, 3), np.uint8))
        full = np.where((full == 0) & (sp > 0), g, full)
    out = np.zeros(occ.shape, np.int32)
    out[win] = full.astype(np.int32)
    return out, inner


class CoverageAgent(FrontierAgent):
    """FrontierAgent with another choice of target. Return home, back-off and the published messages are inherited."""

    def __init__(self, bus, grid_ref=None, speed=0.12, **kw):
        super().__init__(bus, grid_ref=grid_ref, **kw)
        self.speed = speed                      # average, m/s
        self.passes = [np.zeros(grid_ref.grid_log_odds.shape, np.uint8) for _ in COVER_R]
        self.been = np.zeros(grid_ref.grid_log_odds.shape, np.uint8)     # cells the robot's centre has been in
        self.room_goal = None                   # (x, y) in the middle of the room being entered
        self.recheck = False                    # asks ros2_main to forget lone camera specks: they may close a door
        self._closed_t = None                   # since when there is no way to room_goal on the map
        self.entered = []                       # (x, y) of room middles reached
        self.sweep = None                       # (x, y, start time, time share) of the room being explored
        self.swept = []                         # (x, y, covered share, seconds) of rooms explored
        self.time_left = None                   # s until the way home must start (set by ros2_main; None: no limit)
        self._split = (-1e9, None)              # (time, split_rooms result): rooms change slowly, 30 ms per split
        self.rooms = self.new_rooms = 0         # rooms on the map, and how many of them were not entered yet
        self.level = 0                          # index into COVER_R
        cells = [int(r / grid_ref.res) for r in COVER_R]
        self._fine = [_rays(r, 8 * r) for r in cells]            # to mark floor covered
        self._coarse = [_rays(r, 2 * r) for r in cells]          # to compare routes
        self.bad = []                           # (x, y, time, radius) of targets that could not be reached
        self.stuck_at = []                      # (x, y) where it was boxed in (ros2_main), for the whole run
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
            # Stuck on the way: the targets next to it lead the same way (run 134742 chose targets 0.5 m apart, 14 times)
            r = 1.5 if e.event_type == "ROBOT_STUCK" else 0.5
            self.bad.append((*self.grid.grid_to_world(*self.target), e.timestamp, r))
            self.target = self.room_goal = None

    def on_pose(self, pose_msg):
        super().on_pose(pose_msg)
        g = self.grid
        self._far = max(self._far, math.hypot(pose_msg.x, pose_msg.y))
        occ = (g.grid_log_odds >= g.thresh_occ).astype(np.uint8)
        last = getattr(self, "_cover_pos", None)
        if last is None or math.hypot(pose_msg.x - last[0], pose_msg.y - last[1]) > 0.15:
            self._cover_pos = (pose_msg.x, pose_msg.y)
            cx, cy = g.world_to_grid(pose_msg.x, pose_msg.y)
            self.been[cy, cx] = 1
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
        if self.bad or self.stuck_at:
            wx, wy = g.grid_to_world(cand[:, 0], cand[:, 1])
            for bx, by, br in [(b[0], b[1], b[3]) for b in self.bad] + [(x, y, STUCK_R) for x, y in self.stuck_at]:
                m = np.hypot(wx - bx, wy - by) < br
                blocked[cand[m, 1], cand[m, 0]] = 1
        swept = self._sweep_room(t, p, dist, occ, cand, sx, sy, blocked) if t >= self.route_after else None
        if swept is not None:
            return swept
        goal = self._next_room(t, p, dist, blocked) if t >= self.route_after else None
        if goal == "wait":
            return None
        if goal is not None:
            self.target, self._best = goal, (float("inf"), t)
            return self._publish(t, goal)
        s = _routes(dist, occ, self.passes[self.level], cand, self._coarse[self.level], sx, sy, p.yaw, g.res, self.speed, blocked,
                    TURN_RAD_S, TURN_EXTRA_S, START_S, 8)
        s[s[:, 1] * g.res ** 2 < np.maximum(MIN_GAIN_M2, MIN_GAIN_PER_M * s[:, 2]), 0] = 0.0
        if self.time_left is not None:          # out of reach before the way home must start (run 135921: 15.6 m with
            far = s[:, 2] / self.speed > max(15.0, self.time_left)          # about 40 s left, a room 2.6 m away skipped)
            if self.target is not None:
                far[0] = False                  # the target driven to is kept: dropping it as the time left shrank made
            s[far, 0] = 0.0                     # 5 new targets in 11 s at the aisle (run 154200, 501-513 s)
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
                self.bad.append((tx, ty, t, 0.5))
                self.target = None
            elif math.hypot(tx - p.x, ty - p.y) > 0.6 and s[0, 0] > 0.0 and s[k, 0] < SWITCH_GAIN * s[0, 0]:
                return self._publish(t, self.target)
        self.target = (int(cand[k, 0]), int(cand[k, 1]))
        self._best = (float("inf"), t)
        wx, wy = g.grid_to_world(*self.target)
        print(f"  [COVERAGE] target ({wx:.2f}, {wy:.2f}): {s[k, 1] * g.res ** 2:.1f} m2 of new floor on a {s[k, 2]:.1f} m way")
        return self._publish(t, self.target)

    def _next_room(self, t, p, dist, blocked):
        """Cell to drive to in order to enter a room that has not been entered, None when there is none, "wait" while a
        closed door is looked at once more."""
        g = self.grid
        if self.room_goal is not None:
            x, y = self.room_goal
            d, cell = self._query_geodesic_dist(dist, *g.world_to_grid(x, y), search_radius=6)
            if math.hypot(x - p.x, y - p.y) < 0.35:
                self.entered.append((p.x, p.y))
                self.room_goal = None
                self.sweep = (p.x, p.y, t, None)
                print(f"  [COVERAGE] room entered at {t:.0f} s ({len(self.entered)} so far): exploring it")
                return None
            elif np.isfinite(d):
                self._closed_t = None
                if d < self._room_best[0] - 0.2 or d > self._room_best[0] + ROOM_DETOUR_M:     # closer, or a longer
                    self._room_best = (d, t, self._room_best[2])    # way round: 20 s again (run 154200, 39-56 s)
                if t - self._room_best[1] < 20.0 and t - self._room_best[2] < ROOM_GOAL_MAX_S:
                    return cell
            elif self._closed_t is None or t - self._closed_t < 3.0:
                self.recheck = self._closed_t is None
                self._closed_t = t if self._closed_t is None else self._closed_t
                return "wait"
            if self.room_goal is not None:           # no way there any more, or no progress: try the others first
                print(f"  [COVERAGE] room at ({x:.1f}, {y:.1f}) given up for now: " +
                      ("no progress" if np.isfinite(d) else "the way is closed on the map"))
                self.bad.append((x, y, t, 0.5))
                self.room_goal = self._closed_t = None
        room, inner = self._rooms(t)
        n = int(room.max()) + 1
        done = np.bincount(inner[self.been > 0], minlength=n) * g.res >= ROOM_IN_M
        for x, y in self.entered + [self.return_point or (p.x, p.y)]:
            cx, cy = g.world_to_grid(x, y)
            done[room[cy, cx]] = True
        area = np.bincount(room[self.passes[-1] == 0], minlength=n) * g.res ** 2
        done |= area < ROOM_MIN_M2
        done |= np.bincount(room[g.grid_log_odds <= g.thresh_free], minlength=n) * g.res ** 2 > ROOM_MAX_M2
        done[0] = True
        self.rooms, self.new_rooms = n - 1, int(np.count_nonzero(~done))
        import cv2
        best = None
        for r in np.nonzero(~done)[0]:
            ys, xs = np.nonzero((inner == r) & np.isfinite(dist))
            if len(ys) == 0:
                continue
            y0, x0 = ys.min() - 1, xs.min() - 1
            m = np.zeros((ys.max() - y0 + 2, xs.max() - x0 + 2), np.uint8)
            m[ys - y0, xs - x0] = 1
            i = int(np.argmax(cv2.distanceTransform(m, cv2.DIST_L2, 5)[ys - y0, xs - x0]))      # the widest place
            wx, wy = g.grid_to_world(int(xs[i]), int(ys[i]))
            if (any(math.hypot(wx - bx, wy - by) < 0.8 for bx, by, *_ in self.bad) or
                    any(math.hypot(wx - x, wy - y) < STUCK_R for x, y in self.stuck_at)):
                continue
            d = float(dist[ys[i], xs[i]])
            if self.time_left is not None and d / self.speed > max(15.0, self.time_left):
                continue                             # cannot be reached before the way home must start
            if best is None or d < best[0]:
                best = (d, (int(xs[i]), int(ys[i])), wx, wy, area[r])
        if best is None:
            return None
        self.room_goal, self._room_best, self._closed_t = (best[2], best[3]), (best[0], t, t), None
        print(f"  [COVERAGE] entering the room at ({best[2]:.1f}, {best[3]:.1f}): {best[4]:.1f} m2 of its floor seen so far, "
              f"{self.new_rooms} room(s) not entered yet")
        return best[1]

    def _rooms(self, t):
        if t - self._split[0] >= 2.0 or self._split[1] is None:
            g = self.grid
            self._split = (t, split_rooms(g.grid_log_odds, g.thresh_free, g.thresh_occ, g.res))
        return self._split[1]

    def _sweep_room(self, t, p, dist, occ, cand, sx, sy, blocked):
        """While a room is being explored: the best target inside it for the close pass, or None when it is done."""
        if self.sweep is None:
            return None
        g = self.grid
        x, y, t0, share = self.sweep
        room, _ = self._rooms(t)
        cx, cy = g.world_to_grid(x, y)
        r = room[cy, cx]
        inside = room == r
        n_floor = int(np.count_nonzero(inside & (g.grid_log_odds <= g.thresh_free)))
        if share is None:                       # what the room needs for its size, but no more than its fair part
            need = 10.0 + ROOM_S_PER_M2 * n_floor * g.res ** 2 / self.speed
            share = 2.0 * need if self.time_left is None else max(ROOM_MIN_S, min(need, self.time_left / (1 + self.new_rooms)))
            self.sweep = (x, y, t0, share)
            print(f"  [COVERAGE] {n_floor * g.res ** 2:.1f} m2 of floor in this room: up to {share:.0f} s for it")
        cov = self.passes[-1]
        done = float(np.count_nonzero(inside & (cov > 0))) / max(1, n_floor)
        why = None
        if r == 0:
            why = "it is no longer a room on the map"
        elif n_floor * g.res ** 2 > ROOM_MAX_M2:
            why = f"{n_floor * g.res ** 2:.0f} m2: a hall, covered with the rest"
        elif done >= ROOM_DONE:
            why = f"{100 * done:.0f} % of its floor covered"
        elif t - t0 > share:
            why = f"its time share of {share:.0f} s is used ({100 * done:.0f} % covered)"
        if why is None:
            k = inside[cand[:, 1], cand[:, 0]]
            if np.any(k):
                c = np.ascontiguousarray(cand[k])
                s = _routes(dist, occ, cov | (~inside).astype(np.uint8), c, self._coarse[-1], sx, sy, p.yaw, g.res,
                            self.speed, blocked, TURN_RAD_S, TURN_EXTRA_S, START_S, 8)
                s[s[:, 1] * g.res ** 2 < MIN_GAIN_M2, 0] = 0.0
                j = int(np.argmax(s[:, 0]))
                if s[j, 0] > 0.0:
                    tgt = (int(c[j, 0]), int(c[j, 1]))
                    if tgt != self.target:
                        self.target, self._best = tgt, (float("inf"), t)
                        wx, wy = g.grid_to_world(*tgt)
                        print(f"  [COVERAGE] in the room: target ({wx:.2f}, {wy:.2f}), {s[j, 1] * g.res ** 2:.1f} m2 not covered yet")
                    return self._publish(t, self.target)
            why = f"nothing more to reach in it ({100 * done:.0f} % covered)"
        self.swept.append((x, y, done, t - t0))
        self.sweep, self.target = None, None
        print(f"  [COVERAGE] room explored after {t - t0:.0f} s: {why}")
        return None

    def _go_home(self, t, p, dist, inflated, d_home, cell):
        self.state = "RETURN"
        d = math.hypot(self.return_point[0] - p.x, self.return_point[1] - p.y)
        if d < 0.5 and self._home_t is None:
            self._home_t = t
        # On the start point; or nearly, when it does not get closer; or within 0.5 m when something now stands on it.
        # (Accepting 0.15 m at once made the robot stop 13 cm short, measured with a tape, run limo_20261221_144912.)
        if d < 0.05 or (d < 0.5 and t - self._home_t > (8.0 if d < 0.15 else 14.0)):
            if not self.returned:
                print(f"  [COVERAGE] back at the start, {d:.2f} m from it by the robot's own estimate")
            self.returned = True
            return None
        if np.isfinite(d_home):
            self.return_mode = "direct"
            return self._publish(t, cell)
        return self._finish(t, p.x, p.y, dist, inflated, "Way home closed: going back along the driven path.")
