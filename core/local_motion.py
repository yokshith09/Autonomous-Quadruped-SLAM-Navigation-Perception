"""Close-quarters motion for the LIMO Pro: one safety check and one manoeuvre planner, both with the exact body shape.

They replace the former chain of rules (turn away, edge forward, capped reverse, look-and-go), which undid each other:
in robot run limo_20261221_111233 the turn direction was swapped every 0.45 s for 40 s beside free floor, then the robot
stood 130 s in front of a chair leg although it could have backed out.

* safe_cmd()      only allows, slows or refuses a command. It never invents a motion.
* plan_manoeuvre() searches forward / reverse / turn moves in (x, y, heading) around the robot, as a driver does when
                  parking, for the cheapest way to open floor near the path.
* Manoeuvre       executes that plan and keeps to it until it is done or refused.
Robot frame: x forward, y left, metres. NumPy + numba.
"""
import math

import numpy as np

from numba import njit          # needed: these searches are far too slow in plain Python

HL, HW = 0.161, 0.110        # half body, 322 x 220 mm
MARGIN = 0.03                # kept around the body while following a path
TIGHT = 0.012                # kept around the body in a manoeuvre
EXEC_MARGIN = 0.006          # allowed by the safety check while a manoeuvre runs (plan keeps TIGHT where it can)
HORIZON_S = 0.7              # a command must stay clear for this long (motor lag + scan age + stopping)

RES = 0.025                  # manoeuvre search cell
WIN = 1.1                    # searched half-window, m
CURVE_R = 0.25               # m, radius of the curves driven without stopping
NH = 24                      # headings (15 deg); collisions are also checked half way between them


@njit(cache=True)
def _cmd_ok(pts, v, w, margin, horizon):
    """False when the body (+ margin) meets a point within the horizon. A point already closer than the margin (a table
    edge or door frame beside the robot) only forbids motions that bring it nearer still, so the robot can always move
    away. Along something it already stands beside (a table edge, a door frame) it may go on at the distance it has now;
    that smaller distance counts for the points on that side only, never for what is in front or on the other side."""
    n = 7
    left = right = 1.0                      # free space beside the body
    for i in range(pts.shape[0]):
        gap = abs(pts[i, 1]) - HW
        if abs(pts[i, 0]) < HL and gap > -0.02:
            if pts[i, 1] > 0:
                left = min(left, gap)
            else:
                right = min(right, gap)
    for i in range(pts.shape[0]):
        x, y = pts[i, 0], pts[i, 1]
        c0 = max(abs(x) - HL, abs(y) - HW)
        if c0 < -0.02:                      # well inside the body: the robot sees itself, or an old mark
            continue
        lim = min(margin, max(TIGHT / 2, c0 - 0.004))
        if abs(y) > HW:
            lim = min(lim, max(TIGHT / 2, (left if y > 0 else right) - 0.004))
        for k in range(1, n + 1):
            t = horizon * k / n
            a = w * t
            if abs(w) > 1e-6:
                px, py = v / w * math.sin(a), v / w * (1.0 - math.cos(a))
            else:
                px, py = v * t, 0.0
            c, s = math.cos(a), math.sin(a)
            dx, dy = x - px, y - py
            ck = max(abs(c * dx + s * dy) - HL, abs(-s * dx + c * dy) - HW)
            if ck < lim and ck < c0 - 0.004:
                return False
    return True


def safe_cmd(pts, v, w, margin=MARGIN):
    """-> (v, w) allowed now: the command, a slower one, the turn alone, or (0, 0)."""
    if pts is None or len(pts) == 0 or (abs(v) < 1e-6 and abs(w) < 1e-6):
        return v, w
    p = np.asarray(pts, dtype=np.float64)
    p = np.ascontiguousarray(p[np.hypot(p[:, 0], p[:, 1]) < 0.6])
    for f in ((1.0, 0.6, 0.35) if abs(v) > 1e-6 else ()):
        if _cmd_ok(p, v * f, w * f, margin, HORIZON_S):
            return v * f, w * f
    if abs(w) > 1e-6 and _cmd_ok(p, 0.0, w, min(margin, TIGHT), HORIZON_S):
        return 0.0, w
    return 0.0, 0.0


@njit(cache=True)
def _volume(pts, n, margin):
    """blocked[h, iy, ix]: the body at cell (ix, iy) with heading h * 7.5 deg covers a point."""
    out = np.zeros((2 * NH, n, n), np.uint8)
    half = n // 2
    r = int(math.ceil((math.hypot(HL, HW) + margin) / RES))
    for h in range(2 * NH):
        a = math.pi * h / NH
        c, s = math.cos(a), math.sin(a)
        for i in range(pts.shape[0]):
            gx, gy = int(round(pts[i, 0] / RES)) + half, int(round(pts[i, 1] / RES)) + half
            for iy in range(max(0, gy - r), min(n, gy + r + 1)):
                for ix in range(max(0, gx - r), min(n, gx + r + 1)):
                    if out[h, iy, ix]:
                        continue
                    dx, dy = pts[i, 0] - (ix - half) * RES, pts[i, 1] - (iy - half) * RES
                    if abs(c * dx + s * dy) < HL + margin and abs(-s * dx + c * dy) < HW + margin:
                        out[h, iy, ix] = 1
    return out


@njit(cache=True)
def _search(vol, known, n, tx, ty, rev_cost, unk_cost, w_d, w_turn, w_err, first_ok):
    """Dijkstra over (heading, y, x) from the centre facing +x. -> best end state, parent array, its cost."""
    half = n // 2
    N = NH * n * n
    g = np.full(N, np.float32(1e9))
    par = np.full(N, -1, np.int32)
    done = np.zeros(N, np.uint8)
    X = np.zeros(N, np.float32)
    Y = np.zeros(N, np.float32)
    cap = 6 * N
    hk = np.empty(cap, np.float32)
    hi = np.empty(cap, np.int32)
    s0 = half * n + half
    g[s0] = 0.0
    hk[0], hi[0] = 0.0, s0
    m = 1
    best, best_s = -1, 1e9
    step = 0.05
    while m > 0:
        k0, cur = hk[0], hi[0]
        m -= 1
        if m > 0:
            lk, li = hk[m], hi[m]
            i = 0
            while True:
                l = 2 * i + 1
                if l >= m:
                    break
                if l + 1 < m and hk[l + 1] < hk[l]:
                    l += 1
                if hk[l] < lk:
                    hk[i], hi[i] = hk[l], hi[l]
                    i = l
                else:
                    break
            hk[i], hi[i] = lk, li
        if done[cur]:
            continue
        done[cur] = 1
        if k0 > best_s:                      # nothing cheaper is left: the remaining score terms are >= 0
            break
        h = cur // (n * n)
        x, y = X[cur], Y[cur]
        ix, iy = int(round(x / RES)) + half, int(round(y / RES)) + half
        # End state: near the target, facing it, with room to turn there
        if math.hypot(x, y) > 0.15 or h != 0:
            d = math.hypot(tx - x, ty - y)
            turnable = 0
            for q in range(0, 2 * NH, 2):
                turnable += 1 - vol[q, iy, ix]
            err = 0.0
            if d > 0.10:
                err = abs((math.atan2(ty - y, tx - x) - 2 * math.pi * h / NH + math.pi) % (2 * math.pi) - math.pi)
            sc = k0 + w_d * d + w_turn * (1.0 - turnable / NH) + w_err * err
            if sc < best_s:
                best_s, best = sc, cur
        a = 2 * math.pi * h / NH
        for mv in range(6):
            if cur == s0 and not first_ok[mv]:
                continue
            if mv < 2:                       # turn 15 deg; the pose half way is checked too
                dh = 1 if mv == 0 else -1
                nh = (h + dh) % NH
                if vol[(2 * h + dh) % (2 * NH), iy, ix] or vol[2 * nh, iy, ix]:
                    continue
                nx, ny, c = x, y, 0.10
                nix, niy = ix, iy
                b = 2 * math.pi * nh / NH        # the lidar is blind behind: turning a rear corner over unseen floor
                for q in (-1.0, 1.0):
                    kx = int(round((x - HL * math.cos(b) - q * HW * math.sin(b)) / RES)) + half
                    ky = int(round((y - HL * math.sin(b) + q * HW * math.cos(b)) / RES)) + half
                    if not (0 <= kx < n and 0 <= ky < n and known[ky, kx]):
                        c += 0.10
            elif mv >= 4:                    # curve: 15 deg on the way forward, no stop needed
                dh = 1 if mv == 4 else -1
                nh = (h + dh) % NH
                b = a + dh * math.pi / NH    # chord direction, and the heading half way
                ds = CURVE_R * 2.0 * math.pi / NH
                nx, ny = x + ds * math.cos(b), y + ds * math.sin(b)
                nix, niy = int(round(nx / RES)) + half, int(round(ny / RES)) + half
                jx, jy = int(round(0.5 * (x + nx) / RES)) + half, int(round(0.5 * (y + ny) / RES)) + half
                if (nix < 0 or niy < 0 or nix >= n or niy >= n or vol[(2 * h + dh) % (2 * NH), jy, jx]
                        or vol[2 * nh, niy, nix]):
                    continue
                kx = int(round((nx + HL * math.cos(b)) / RES)) + half
                ky = int(round((ny + HL * math.sin(b)) / RES)) + half
                c = ds + 0.01 + (0.0 if 0 <= kx < n and 0 <= ky < n and known[ky, kx] else ds * unk_cost)
            else:
                sg = 1.0 if mv == 2 else -1.0
                nh = h
                hx, hy = x + sg * 0.5 * step * math.cos(a), y + sg * 0.5 * step * math.sin(a)
                nx, ny = x + sg * step * math.cos(a), y + sg * step * math.sin(a)
                nix, niy = int(round(nx / RES)) + half, int(round(ny / RES)) + half
                jx, jy = int(round(hx / RES)) + half, int(round(hy / RES)) + half
                if nix < 0 or niy < 0 or nix >= n or niy >= n or vol[2 * h, niy, nix] or vol[2 * h, jy, jx]:
                    continue
                # the leading edge of the body after the move must be on floor that has been seen
                ex, ey = nx + sg * HL * math.cos(a), ny + sg * HL * math.sin(a)
                kx, ky = int(round(ex / RES)) + half, int(round(ey / RES)) + half
                seen = 0 <= kx < n and 0 <= ky < n and known[ky, kx]
                c = step * (1.0 if sg > 0 else rev_cost) + (0.0 if seen else step * unk_cost)
            ns = (nh * n + niy) * n + nix
            if done[ns]:
                continue
            ng = np.float32(k0 + c)
            if ng < g[ns] and m < cap:
                g[ns], par[ns], X[ns], Y[ns] = ng, cur, nx, ny
                i = m
                m += 1
                while i > 0:
                    p = (i - 1) >> 1
                    if ng < hk[p]:
                        hk[i], hi[i] = hk[p], hi[p]
                        i = p
                    else:
                        break
                hk[i], hi[i] = ng, ns
    # walk back
    path = np.zeros((400, 3))
    k = 0
    cur = best
    while cur >= 0 and k < 400:
        path[k, 0], path[k, 1], path[k, 2] = X[cur], Y[cur], cur // (n * n)
        cur = par[cur]
        k += 1
    return path[:k][::-1], best_s


def plan_manoeuvre(pts, target, known=None, back_out=False):
    """pts: (N, 2) obstacle points around the robot, target: (x, y) to get towards, both in the robot frame; known: bool
    window (2 * WIN / RES + 1 square, robot in the middle, robot frame) of floor that has been seen.
    back_out: boxed in, so getting to any place with room to turn is what counts, also in reverse over floor behind the
    robot that was never seen (slowly; BumpSensor stops it).
    -> list of ("turn", signed angle) / ("curve", signed angle, driving forward on CURVE_R) / ("drive", signed metres); [] when the robot cannot improve its place."""
    n = 2 * int(round(WIN / RES)) + 1
    p = np.zeros((0, 2)) if pts is None else np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    p = p[np.abs(p).max(axis=1) < WIN + 0.2] if len(p) else p
    if len(p):
        p = p[np.maximum(np.abs(p[:, 0]) - HL, np.abs(p[:, 1]) - HW) > -0.02]   # self hits, as in _cmd_ok
        p = p[np.unique(np.round(p / 0.015).astype(int), axis=0, return_index=True)[1]]
    known = np.ones((n, n), np.bool_) if known is None else known
    d = math.hypot(*target)
    s = min(1.0, (WIN - 0.2) / d) if d > 0 else 1.0        # a far target only gives the direction
    for margin in (0.03, TIGHT, 0.004):
        vol = _volume(np.ascontiguousarray(p), n, margin)
        if not vol[0, n // 2, n // 2]:
            break
    else:
        # Touching something already: put those points just outside the body, so that moving away from them or along
        # them is possible and moving into them is not.
        q = p.copy()
        out = 0.004 + 0.75 * RES
        ex, ey = np.abs(q[:, 0]) - HL, np.abs(q[:, 1]) - HW
        near = np.maximum(ex, ey) < out
        side = near & (ey >= ex)
        end = near & (ey < ex)
        q[side, 1] = np.where(q[side, 1] >= 0, 1, -1) * (HW + out)
        q[end, 0] = np.where(q[end, 0] >= 0, 1, -1) * (HL + out)
        vol = _volume(np.ascontiguousarray(q), n, 0.004)
        vol[0, n // 2, n // 2] = 0
    # The first move must pass the safety check that will run it, or plan and check block each other (simulated run
    # doors_3, 21 Dec: the same refused plan for 30 s).
    first = np.array([safe_cmd(p, v, w, EXEC_MARGIN) == (v, w)
                      for v, w in ((0.0, 0.6), (0.0, -0.6), (0.08, 0.0), (-0.08, 0.0),
                                   (0.08, 0.08 / CURVE_R), (0.08, -0.08 / CURVE_R))])
    path, _ = _search(vol, known, n, float(target[0] * s), float(target[1] * s),
                      *((1.0, 1.0, 1.0, 6.0, 0.0) if back_out else (2.5, 8.0, 3.0, 1.2, 0.4)), first)
    moves = []
    for a, b in zip(path[:-1], path[1:]):
        dh = int(b[2] - a[2])
        if dh:
            dh = dh - NH if dh > NH // 2 else dh + NH if dh < -NH // 2 else dh
            mv = ("turn" if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-3 else "curve", dh * 2 * math.pi / NH)
        else:
            h = 2 * math.pi * a[2] / NH
            mv = ("drive", (b[0] - a[0]) * math.cos(h) + (b[1] - a[1]) * math.sin(h))
        if moves and moves[-1][0] == mv[0] and moves[-1][1] * mv[1] > 0:
            moves[-1] = (mv[0], moves[-1][1] + mv[1])
        else:
            moves.append(mv)
    return moves


class MovingObstacles:
    """Lidar points on floor that was clearly free one to two seconds ago: a person, not furniture. They get DYN_MARGIN and
    a longer look ahead in clear_of_moving(), so the robot stands still before they arrive instead of stopping 10 cm away."""
    DYN_MARGIN, DYN_HORIZON_S, RANGE_M = 0.25, 1.2, 1.6

    def __init__(self):
        self.old = []                        # up to two (time, bool grid "was clearly free")

    def update_map(self, t, log_odds, thresh_occ):
        if self.old and t - self.old[-1][0] < 1.0:
            return
        import cv2
        near_occ = cv2.dilate((log_odds >= thresh_occ).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        self.old = (self.old + [(t, (log_odds <= -1.0) & ~near_occ)])[-2:]

    def points(self, pts, gx, gy):
        """The moving ones among pts (robot frame); gx, gy: their map cells."""
        if len(self.old) < 2 or len(pts) == 0:
            return pts[:0]
        free = self.old[0][1]
        ok = ((gx >= 0) & (gy >= 0) & (gx < free.shape[1]) & (gy < free.shape[0])
              & (np.hypot(pts[:, 0], pts[:, 1]) < self.RANGE_M))
        ok[ok] = free[gy[ok], gx[ok]]
        q = pts[ok]
        if len(q) < 2:
            return pts[:0]                   # a single beam is noise
        d = np.hypot(q[:, None, 0] - q[None, :, 0], q[:, None, 1] - q[None, :, 1])
        return q[(d < 0.12).sum(axis=1) >= 2]

    def clear(self, moving, v, w):
        """False when driving (v, w) on would bring the body near one of the moving points."""
        return len(moving) == 0 or _cmd_ok(np.ascontiguousarray(moving, dtype=np.float64), v, w, self.DYN_MARGIN,
                                           self.DYN_HORIZON_S)


class BumpSensor:
    """The LIMO has no bumper: a command that moves neither wheels nor gyro for HOLD_S means the body is against
    something no sensor saw. The touched side is kept as obstacle points (world frame) for KEEP_S, so the safety check
    refuses the same push again and the manoeuvre planner backs away from it.
    A curve whose turn does not happen for TURN_S (wheels and gyro under a third of the command) is held too: robot run
    limo_20261222_134742 had 15 such curves among office chairs, whose star bases are below the lidar and black for the
    camera; 0 in runs 110958, 112426, 135921."""
    HOLD_S, KEEP_S, TURN_S = 0.8, 30.0, 1.0
    AGAIN_M, AGAIN_S = 0.12, 60.0            # touched again this close to a dropped mark, this soon: the mark is kept

    def __init__(self):
        self.points = []                     # (x, y, time)
        self.dropped = []                    # (x, y, time) marks dropped by drop_guesses
        self.count = 0
        self._t0 = None
        self._turns = []                     # (time, commanded rad, measured rad) of the curve going on

    def step(self, t, v, w, moved_m, turned_rad, dt, pose):
        """v, w: command sent; moved_m, turned_rad: measured since the last call. -> True when a bump is found."""
        self.points = [p for p in self.points if t - p[2] < self.KEEP_S]
        if abs(v) > 0.04 and abs(w) > 0.25:
            self._turns = [q for q in self._turns if t - q[0] < self.TURN_S] + [(t, w * dt, turned_rad)]
            cmd, got = sum(q[1] for q in self._turns), sum(q[2] for q in self._turns)
            if t - self._turns[0][0] >= self.TURN_S - 1.5 * dt and abs(cmd) > 0.3 and got * cmd < 0.3 * cmd * cmd:
                self._turns, self._t0 = [], None
                self.count += 1
                self._touched(w, pose, t, curve=True)
                return True
        else:
            self._turns = []
        pushing = (abs(v) > 0.04 and abs(moved_m) < 0.15 * abs(v) * dt
                   or abs(v) <= 0.04 and abs(w) > 0.2 and abs(turned_rad) < 0.10 * abs(w) * dt)
        if not pushing:
            self._t0 = None
            return False
        self._t0 = t if self._t0 is None else self._t0
        if t - self._t0 < self.HOLD_S:
            return False
        self._t0 = None
        self.count += 1
        self._touched(w, pose, t, curve=False, v=v)
        return True

    def drop_guesses(self, t):
        """No way out with the marks: drop them, as where it was touched is a guess, except where it was touched again
        after its marks had been dropped (simulation world pocket and run 161134: dropped, the same unseen chair wheel was
        pushed against about 20 times)."""
        self.dropped = [p for p in self.dropped if t - p[2] < self.AGAIN_S]
        keep = [p for p in self.points if any(math.hypot(p[0] - q[0], p[1] - q[1]) < self.AGAIN_M and p[2] > q[2]
                                              for q in self.dropped)]
        self.dropped += [p for p in self.points if p not in keep]
        self.points = keep
        return len(keep)

    def _touched(self, w, pose, t, curve, v=0.0):
        if not curve and abs(v) > 0.04:
            s = math.copysign(1.0, v)
            local = [(s * (HL + 0.01), y) for y in (-0.08, 0.0, 0.08)]
        else:                                # turning left pushes the left side in front and the right side behind
            s = math.copysign(1.0, w)
            local = [(0.13, s * (HW + 0.01)), (-0.13, -s * (HW + 0.01))]
        c, q = math.cos(pose[2]), math.sin(pose[2])
        self.points += [(pose[0] + c * x - q * y, pose[1] + q * x + c * y, t) for x, y in local]


class Manoeuvre:
    """Runs the moves of one plan with feedback from the pose estimate. step() -> (v, w) or None when finished."""
    TURN_W, DRIVE_V, BACK_V = 0.8, 0.12, 0.08

    def __init__(self, moves, x, y, yaw):
        self.moves, self.i = moves, 0
        self.yaw_ref = yaw                   # heading the current move starts from (planned, so errors do not add up)
        self._enter(x, y, yaw)
        self.refused_s = 0.0

    def _enter(self, x, y, yaw):
        self.x0, self.y0 = x, y
        self.turned, self.last_yaw = 0.0, yaw

    def step(self, x, y, yaw, refused, dt=0.05):
        """refused: the safety check stopped the previous command."""
        self.refused_s = self.refused_s + dt if refused else 0.0
        while self.i < len(self.moves):
            kind, amount = self.moves[self.i]
            if kind != "drive":
                self.turned += (yaw - self.last_yaw + math.pi) % (2 * math.pi) - math.pi
                self.last_yaw = yaw
                left = amount - self.turned
                if left * math.copysign(1.0, amount) > math.radians(3.0):
                    if kind == "curve":
                        return self.DRIVE_V, math.copysign(self.DRIVE_V / CURVE_R, amount)
                    return 0.0, math.copysign(min(self.TURN_W, max(0.25, 1.8 * abs(left))), amount)
            else:
                h = self.yaw_ref
                left = amount - ((x - self.x0) * math.cos(h) + (y - self.y0) * math.sin(h))
                if left * math.copysign(1.0, amount) > 0.012:
                    err = (h - yaw + math.pi) % (2 * math.pi) - math.pi
                    return self.DRIVE_V if amount > 0 else -self.BACK_V, max(-0.25, min(0.25, 1.2 * err))
            if kind != "drive":
                self.yaw_ref = yaw
            self.i += 1
            self._enter(x, y, yaw)
        return None


def straight_start(pts, want=0.30):
    """Metres to drive straight ahead before the first turn. The lidar sits at the front and is blind behind: what stands
    beside the rear half of the body at the start has never been seen, and a turn would swing the rear into it."""
    p = np.zeros((0, 2)) if pts is None else pts
    p = p[(np.abs(p[:, 1]) < HW + 0.02) & (p[:, 0] > HL - 0.02)]
    free = float(np.min(p[:, 0])) - HL - 0.05 if len(p) else want
    return min(want, free) if free >= 0.05 else 0.0


def warmup():
    """Compile (or load from the numba cache) before the robot moves."""
    p = np.array([[0.5, 0.0]])
    safe_cmd(p, 0.1, 0.1)
    plan_manoeuvre(p, (0.5, 0.5))
    plan_manoeuvre(p, (-0.9, 0.0), back_out=True)
