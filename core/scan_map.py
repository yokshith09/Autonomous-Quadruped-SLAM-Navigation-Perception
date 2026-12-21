"""Scan-to-map matching for a 2D lidar with good odometry (LIMO Pro).

The ICP in core/slam.py rejects a whole scan when its RMS residual or its offset is large. On six real LIMO recordings
(17-21 Dec 2026) it accepted 12-48 % of the moving scans: chair legs, table legs and people have no line to match. Here
each point votes on its own, so outliers only lose their own vote: the scan is scored against a blurred grid of all
earlier scans for small shifts and turns around the odometry + gyro prediction, and the best one is taken. Matching
against the whole map also closes small loops without a pose graph.
"""
import math

import numpy as np

from core.slam import ICPPoseEstimator, wrap_angle

from numba import njit

RES = 0.025


@njit(cache=True)
def _scores(F, px, py, cs, sn, x0, y0, shifts):
    """Mean field value of the points for each heading (rows) and grid shift (dx, dy)."""
    h, w = F.shape
    out = np.zeros((len(cs), len(shifts), len(shifts)), np.float32)
    n = max(1, len(px))
    for a in range(len(cs)):
        for i in range(len(px)):
            gx = int(math.floor(cs[a] * px[i] - sn[a] * py[i] + x0))
            gy = int(math.floor(sn[a] * px[i] + cs[a] * py[i] + y0))
            for iy in range(len(shifts)):
                yy = gy + shifts[iy]
                if yy < 0 or yy >= h:
                    continue
                for ix in range(len(shifts)):
                    xx = gx + shifts[ix]
                    if 0 <= xx < w:
                        out[a, iy, ix] += F[yy, xx]
    return out / n


@njit(cache=True)
def _splat(hits, field, gx, gy, kern):
    """Add one scan to the hit counts and raise the blurred field around its cells (more hits = surer = higher)."""
    h, w = hits.shape
    r = kern.shape[0] // 2
    for i in range(len(gx)):
        x, y = gx[i], gy[i]
        if x < r or y < r or x >= w - r or y >= h - r:
            continue
        hits[y, x] = min(hits[y, x] + 1.0, 3.0)
        s = 0.4 + 0.2 * hits[y, x]
        for iy in range(-r, r + 1):
            for ix in range(-r, r + 1):
                v = s * kern[iy + r, ix + r]
                if v > field[y + iy, x + ix]:
                    field[y + iy, x + ix] = v


def _peak(a, b, c):
    """Offset (-0.5..0.5) of the maximum of the parabola through three equally spaced values with b the largest."""
    d = a - 2.0 * b + c
    return 0.0 if abs(d) < 1e-9 else max(-0.5, min(0.5, 0.5 * (a - c) / d))


class ScanMapEstimator(ICPPoseEstimator):
    """Same interface as ICPPoseEstimator (pose, update, loop_manager.keyframes)."""

    def __init__(self, x, y, yaw, half_m=10.0, max_range=8.0, min_score=0.25, **kw):
        super().__init__(x, y, yaw, **kw)
        n = int(2 * half_m / RES)
        self.half = half_m
        self.hits = np.zeros((n, n), np.float32)
        self.field = np.zeros((n, n), np.float32)
        q = np.arange(-4, 5) ** 2
        self.kern = np.exp(-(q[:, None] + q[None, :]) / (2 * 1.6 ** 2)).astype(np.float32)   # sigma 4 cm
        self.max_range = max_range
        self.min_score = min_score
        self.shift_cells = 3                       # +- 7.5 cm per scan
        self.angles = np.radians(np.arange(-2.0, 2.01, 0.5))
        self.prior_xy, self.prior_yaw = 0.10, math.radians(4.0)   # how far odometry / gyro may plausibly be off
        self._last_insert = None
        self.accepted_n = self.updates_n = 0

    def _insert(self, P, timestamp):
        p = self.pose
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        gx = ((c * P[:, 0] - s * P[:, 1] + p.x + self.half) / RES).astype(int)
        gy = ((s * P[:, 0] + c * P[:, 1] + p.y + self.half) / RES).astype(int)
        cells = np.unique(np.column_stack([gx, gy]), axis=0)
        _splat(self.hits, self.field, cells[:, 0], cells[:, 1], self.kern)
        self._last_insert = (p.x, p.y, p.yaw)
        self.loop_manager.keyframes.append((timestamp, p.x, p.y, p.yaw))    # only counted in the log

    def _moved(self):
        x, y, a = self._last_insert
        return (math.hypot(self.pose.x - x, self.pose.y - y) > 0.10
                or abs(wrap_angle(self.pose.yaw - a)) > math.radians(8.0))

    def update(self, local_scan, odom_dx=0.0, odom_dy=0.0, odom_dyaw=0.0, timestamp=0.0):
        p = self.pose
        p.x += odom_dx
        p.y += odom_dy
        p.yaw = wrap_angle(p.yaw + odom_dyaw)
        self.loop_manager.travel += math.hypot(odom_dx, odom_dy)
        P = np.asarray(local_scan, dtype=np.float64)
        P = P[np.hypot(P[:, 0], P[:, 1]) < self.max_range] if len(P) else P
        if len(P) < 20:
            p.accepted = False
            return p
        if self._last_insert is None:
            self._insert(P, timestamp)
            return p
        self.updates_n += 1
        q = P[np.unique(np.round(P / 0.05).astype(int), axis=0, return_index=True)[1]]   # near walls must not outvote far
        a = p.yaw + self.angles
        sh = np.arange(-self.shift_cells, self.shift_cells + 1)
        S = _scores(self.field, q[:, 0] / RES, q[:, 1] / RES, np.cos(a), np.sin(a),
                    (p.x + self.half) / RES, (p.y + self.half) / RES, sh)
        d2 = (sh * RES) ** 2
        S = (S - 0.05 * (d2[None, :, None] + d2[None, None, :]) / self.prior_xy ** 2
             - 0.05 * (self.angles[:, None, None] / self.prior_yaw) ** 2)
        ia, iy, ix = np.unravel_index(int(np.argmax(S)), S.shape)
        p.accepted = bool(S[ia, iy, ix] >= self.min_score)
        p.rmse = float(1.0 - S[ia, iy, ix])        # 0 = every point on a mapped surface
        p.correspondences = len(q)
        if p.accepted:
            self.accepted_n += 1
            fx = _peak(S[ia, iy, ix - 1], S[ia, iy, ix], S[ia, iy, ix + 1]) if 0 < ix < len(sh) - 1 else 0.0
            fy = _peak(S[ia, iy - 1, ix], S[ia, iy, ix], S[ia, iy + 1, ix]) if 0 < iy < len(sh) - 1 else 0.0
            fa = _peak(S[ia - 1, iy, ix], S[ia, iy, ix], S[ia + 1, iy, ix]) if 0 < ia < len(self.angles) - 1 else 0.0
            k = 0.5                                # half steps: single noisy scans must not jerk the pose
            p.x += k * (sh[ix] + fx) * RES
            p.y += k * (sh[iy] + fy) * RES
            p.yaw = wrap_angle(p.yaw + k * (self.angles[ia] + fa * math.radians(0.5)))
        if self._moved():
            self._insert(P, timestamp)
        return p
