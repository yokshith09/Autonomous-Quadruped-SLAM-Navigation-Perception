"""Fast, repeatable rehearsal of ros2_main.py on a PC: no robot, no ROS, no waiting.

The real ros2_main.main() runs unchanged; this file only replaces the ROS node, the clock (virtual time) and the robot
with a simulated LIMO Pro (220 deg lidar, depth camera, wheel odometry, gyro, motor lag, exact 322 x 220 mm body).
The world is a 2.5 cm raster; "lab" is the real lab, taken from the recording of robot run limo_20261221_150122.
The agents get only what the robot gives them; the true pose is used for scoring only.

    python -m evaluation.limo_sim lab doors --seeds 3 --max-time 300        # several scenarios, one process each
Not a physics engine: floor friction, cables, glass and table tops are missing. A good score here is necessary, not
sufficient; only robot runs count as results.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time as real_time
import types

import numpy as np

from numba import njit

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R = 0.025
HL, HW = 0.161, 0.110
TALL, LOW, UNSEEN = 1, 2, 3           # TALL: lidar and camera see it; LOW: 9 cm high, camera only; UNSEEN: neither (black wheels)
LOW_TOP = 0.09
CAM_X, CAM_Y, CAM_YAW = 0.14, -0.03, math.radians(3.0)      # measured on the robot, see core/limo.py LIDAR_MOUNT
CAM_H, CAM_PITCH = 0.179, math.radians(-1.8)   # median of the good floor fits on the robot (rms <= 4 mm)
W, H, F = 212, 133, 159.0      # what is left of the 640 x 400 image after the 1-in-6 sampling, twice as fine


# ---------------------------------------------------------------- worlds
class World:
    def __init__(self, half=8.0):
        self.half = half
        n = int(2 * half / R)
        self.g = np.zeros((n, n), np.uint8)
        self.people = []              # (x0, y0, x1, y1, speed): walks between the two points

    def box(self, x0, y0, x1, y1, v=TALL):
        if max(abs(x0), abs(y0), abs(x1), abs(y1)) > self.half:
            raise ValueError(f"box ({x0}, {y0}, {x1}, {y1}) is outside the +-{self.half} m grid")
        i = lambda q: int(round((q + self.half) / R))
        self.g[i(min(y0, y1)):max(i(max(y0, y1)), i(min(y0, y1)) + 1),
               i(min(x0, x1)):max(i(max(x0, x1)), i(min(x0, x1)) + 1)] = v

    def wall(self, x0, y0, x1, y1, t=0.05):
        if x0 == x1:
            self.box(x0 - t / 2, y0, x0 + t / 2, y1)
        else:
            self.box(x0, y0 - t / 2, x1, y0 + t / 2)

    def rover(self, x, y, along_x=True):
        """A parked robot like the one touched in run limo_20261222_112426: black wheels no sensor sees (UNSEEN), a low
        body only the camera sees, and a small sensor head at the front that the lidar sees."""
        L, W = (0.18, 0.13) if along_x else (0.13, 0.18)
        self.box(x - L, y - W, x + L, y + W, UNSEEN)
        L, W = (0.15, 0.09) if along_x else (0.09, 0.15)
        self.box(x - L, y - W, x + L, y + W, LOW)
        hx, hy = (x + 0.10, y) if along_x else (x, y + 0.10)
        self.box(hx - 0.035, hy - 0.035, hx + 0.035, hy + 0.035)

    def office_chair(self, x, y, turn=0.0):
        """A five-star office chair as in robot run limo_20261222_134742 (snapshots 0059, 0063): a centre post the lidar
        sees, five low black arms of 0.30 m that only the camera sees, and a wheel at each end that no sensor sees."""
        self.box(x - 0.03, y - 0.03, x + 0.03, y + 0.03)
        for k in range(5):
            a = turn + 2 * math.pi * k / 5
            for r in np.arange(0.04, 0.27, R / 2):
                self.box(x + r * math.cos(a) - 0.015, y + r * math.sin(a) - 0.015, x + r * math.cos(a) + 0.015,
                         y + r * math.sin(a) + 0.015, LOW)
            ex, ey = x + 0.28 * math.cos(a), y + 0.28 * math.sin(a)
            self.box(ex - 0.025, ey - 0.025, ex + 0.025, ey + 0.025, UNSEEN)

    def chair(self, x, y, s=0.45):
        for dx in (0, s):
            for dy in (0, s):
                self.box(x + dx, y + dy, x + dx + 0.025, y + dy + 0.025)


def world(name, rng):
    """-> World, start pose, {room name: (x0, y0, x1, y1)}"""
    w = World()
    if name.startswith("lab"):
        z = np.load(os.path.join(ROOT, "evaluation", "worlds", "lab.npz"))
        w.half = float(z["half"])
        w.g = np.where(z["occ"] | ~z["free"], TALL, 0).astype(np.uint8)
        import cv2
        spk = cv2.morphologyEx((~z["free"] & ~z["occ"]).astype(np.uint8), cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        w.g[(w.g > 0) & ~z["occ"] & (spk == 0)] = 0       # single unseen cells inside seen floor are floor
        w.g[z["low"] & (w.g == 0)] = LOW                  # what only the depth camera saw (bars between the table legs)
        w.g[[0, -1], :] = w.g[:, [0, -1]] = TALL
        if name == "labrover":                            # the parked rover of run 112426, and a second one in the hall
            w.rover(-0.27, -7.42)
            w.rover(-2.0, -3.0, along_x=False)
        if name == "laboffice":                           # office chairs where run limo_20261222_134742 met them
            for k, (cx, cy) in enumerate(((3.3, 5.6), (4.6, 5.9), (2.6, 4.2), (4.5, 3.4), (3.9, -1.2), (4.4, -2.8))):
                w.office_chair(cx, cy, turn=0.4 * k)
        if name == "labchairs":                           # rows of chairs as in the photos of run limo_20261221_111233
            for i in range(3):
                for j in range(4):
                    w.chair(-5.2 + 0.95 * i + 0.2 * j, -1.6 - 1.4 * j)
        # The three rooms behind the 70 / 70 / 85 cm doors, seen only from outside: their unseen parts are solid here.
        rooms = {"hall": (-5.5, -6, -0.8, -0.8), "hall_end": (-5.3, -8.2, 1.3, -6.6), "room_a": (0.4, 2.3, 1.6, 6.3),
                 "room_b": (1.9, 2.4, 5.0, 6.5), "room_c": (2.75, -4.8, 5.6, 0.7)}
        return w, (0.0, 0.0, 0.0), rooms
    if name in ("doors", "halfdoor", "people"):
        d1, d2 = (0.60, 0.60) if name == "halfdoor" else (0.75, 0.65)
        for a in ((-1, -2, 7, -2), (-1, 2, 7, 2), (-1, -2, -1, 2), (7, -2, 7, 2)):
            w.wall(*a)
        for x, d in ((1.6, d1), (4.3, d2)):
            w.wall(x, -2, x, -d / 2)
            w.wall(x, d / 2, x, 2)
        if name == "halfdoor":                            # the closed leaf's partner stands open into the room
            w.wall(1.6, 0.30, 2.2, 0.30, 0.04)
        w.chair(2.6, -1.5)
        w.chair(5.6, 0.7)
        w.box(0.4, -1.4, 0.7, -1.2, LOW)
        w.box(2.9, 1.0, 3.2, 1.3, LOW)
        if name == "people":
            w.people = [(0.7, -1.0, 0.7, 1.4, 0.5), (3.2, -0.6, 5.2, 0.4, 0.5)]
        return w, (0.0, 0.0, rng.uniform(-0.4, 0.4)), {"r1": (-1, -2, 1.6, 2), "r2": (1.6, -2, 4.3, 2),
                                                        "r3": (4.3, -2, 7, 2)}
    if name == "side_doors":                              # corridor with rooms to both sides: doors 0.75, 0.65, 0.95 m
        for a in ((-0.8, -3.5, 6, -3.5), (-0.8, 3.5, 6, 3.5), (-0.8, -3.5, -0.8, 3.5), (6, -3.5, 6, 3.5)):
            w.wall(*a)
        for y, doors in ((0.8, ((1.0, 0.75), (4.5, 0.65))), (-0.8, ((2.7, 0.95),))):
            x = -0.8
            for c, d in doors:
                w.wall(x, y, c - d / 2, y)
                x = c + d / 2
            w.wall(x, y, 6, y)
        w.wall(2.7, 0.8, 2.7, 3.5)
        w.chair(0.2, 2.2)
        w.chair(3.6, -2.6)
        return w, (0.0, 0.0, 0.0), {"corridor": (-0.8, -0.8, 6, 0.8), "A": (-0.8, 0.8, 2.7, 3.5),
                                    "B": (2.7, 0.8, 6, 3.5), "C": (-0.8, -3.5, 6, -0.8)}
    if name == "rooms6":                                 # corridor 1.2 m wide with three rooms on each side, doors 0.70-0.90 m
        for a in ((-6, -3.6, 6, -3.6), (-6, 3.6, 6, 3.6), (-6, -3.6, -6, 3.6), (6, -3.6, 6, 3.6)):
            w.wall(*a)
        for y, doors in ((0.6, (0.70, 0.85, 0.75)), (-0.6, (0.80, 0.70, 0.90))):
            x = -6.0
            for c, d in zip((-4.0, 0.0, 4.0), doors):
                w.wall(x, y, c - d / 2, y)
                x = c + d / 2
            w.wall(x, y, 6, y)
        for x in (-2.0, 2.0):
            w.wall(x, 0.6, x, 3.6)
            w.wall(x, -3.6, x, -0.6)
        for x, y in ((-5.0, 2.4), (-1.0, 1.4), (3.0, 2.6), (-4.6, -2.8), (0.6, -1.8), (4.4, -2.6)):
            w.chair(x, y)
        w.box(-3.0, 2.8, -2.7, 3.1, LOW)
        w.box(1.0, -3.2, 1.3, -2.9, LOW)
        rooms = {"corridor": (-6, -0.6, 6, 0.6)}
        for i, x in enumerate((-6, -2, 2)):
            rooms["N%d" % (i + 1)] = (x, 0.6, x + 4, 3.6)
            rooms["S%d" % (i + 1)] = (x, -3.6, x + 4, -0.6)
        return w, (-5.2, 0.0, 0.0), rooms
    if name == "trap":                                    # nose in a pocket 0.42 m wide, like run limo_20261217_131439
        for a in ((-2, -2, 3, -2), (-2, 2, 3, 2), (-2, -2, -2, 2), (3, -2, 3, 2)):
            w.wall(*a)
        w.wall(-0.3, 0.19, 0.45, 0.19)
        w.wall(-0.3, -0.23, 0.45, -0.23)
        w.wall(0.27, -0.23, 0.27, 0.19)
        return w, (0.0, 0.0, 0.0), {"room": (-2, -2, 3, 2)}
    if name == "legs":        # parked between chair legs as in run 111233, one 16 cm in front of the bumper (places with
                              # the measured lidar mounting; taken without it, that leg seemed 4 cm away)
        for a in ((-2.5, -2.5, 3, -2.5), (-2.5, 2.5, 3, 2.5), (-2.5, -2.5, -2.5, 2.5), (3, -2.5, 3, 2.5)):
            w.wall(*a)
        w.box(0.315, -0.025, 0.34, 0.0)
        w.box(-0.01, -0.305, 0.015, -0.28)
        w.box(0.235, -0.48, 0.26, -0.455)
        w.box(0.065, 0.25, 0.09, 0.275)
        w.chair(1.2, 0.8)
        w.chair(1.2, -1.4)
        return w, (0.0, 0.0, 0.0), {"room": (-2.5, -2.5, 3, 2.5)}
    if name == "pocket":      # modelled on robot run limo_20261222_161134 (not a copy of its map): a corner with office
                              # chairs and a low box at the wall (boxed in 64-170 s), and a second room behind a 0.80 m
                              # doorway with a door open 80 deg and a door stop no sensor sees (touched at 262-310 s)
        w = World(half=10.5)                              # walls reach x = 10 m
        for a in ((-1, -2, 10, -2), (-1, 2, 10, 2), (-1, -2, -1, 2), (10, -2, 10, 2)):
            w.wall(*a)
        w.wall(6.0, -2.0, 6.0, 0.6)
        w.wall(6.0, 1.4, 6.0, 2.0)
        for k in range(16):                               # the door leaf, 0.75 m, hinged at (6.0, 1.4), 4 cm thick
            q = 0.75 * k / 15
            hx, hy = 6.0 + q * math.cos(math.radians(-10)), 1.4 + q * math.sin(math.radians(-10))
            w.box(hx - 0.02, hy - 0.02, hx + 0.02, hy + 0.02)
        w.box(6.72, 1.24, 6.77, 1.29, UNSEEN)             # the door stop under the leaf's end
        w.box(4.2, -1.95, 5.9, -1.65, LOW)                # low box along the wall in the corner
        for k, (cx, cy) in enumerate(((4.5, -1.15), (5.35, -1.25), (4.9, -0.45), (5.4, 1.55), (5.3, 0.25))):
            w.office_chair(cx, cy, turn=0.5 * k)
        w.chair(8.5, -1.2)
        return w, (0.0, 0.0, 0.0), {"room1": (-1, -2, 6, 2), "corner": (4.0, -2, 6, -0.6), "room2": (6, -2, 10, 2)}
    if name in ("aisle", "aisle_in"):   # modelled on robot run limo_20261230_144914 (311-386 s): the dead end of an aisle, a wall on
                              # one side, office chairs on the other (about 0.5 m of floor between their arms and the
                              # wall), stools closing the end; the open floor is behind the robot
        for a in ((-6, -3, -2.5, -3), (-6, 3, -2.5, 3), (-6, -3, -6, 3), (-2.5, -3, -2.5, -1.2), (-2.5, 0.3, -2.5, 3),
                  (-2.5, 0.3, 1.2, 0.3), (-2.5, -1.2, 1.2, -1.2), (1.2, -1.2, 1.2, 0.3)):
            w.wall(*a)
        for k, (cx, cy) in enumerate(((-1.6, -0.5), (-0.8, -0.5), (0.0, -0.5), (0.75, 0.0), (0.8, -0.6))):
            w.office_chair(cx, cy, turn=0.3 + 0.5 * k)
        start = (-0.2, -0.03, 0.0) if name == "aisle" else (-4.5, -0.3, 0.0)    # aisle_in: drives in as the robot did
        return w, start, {"aisle": (-2.5, -1.2, 1.2, 0.3), "hall": (-6, -3, -2.5, 3)}
    if name == "tables":      # modelled on robot run limo_20261230_144914 (hall): table blocks whose legs the lidar sees
                              # and whose low frames close them on every side (camera only); the lidar sees the floor
                              # under them as open
        for a in ((-5, -4, 5, -4), (-5, 4, 5, 4), (-5, -4, -5, 4), (5, -4, 5, 4)):
            w.wall(*a)
        for x0, x1 in ((-5.0, -3.2), (-2.2, -0.2)):
            for x in (x0, x1):
                w.box(x - 0.015, -3.0, x + 0.015, 2.5, LOW)
            for y in (-3.0, 2.5):
                w.box(x0, y - 0.015, x1, y + 0.015, LOW)
            for x in (x0 + 0.05, x1 - 0.05):
                for y in np.arange(-2.95, 2.5, 1.2):
                    w.box(x - 0.02, y - 0.02, x + 0.02, y + 0.02)
        # Start in a corner: from (2.5, 0, pi) the lidar saw mainly two walls 4 m away and the scan matcher held the
        # position for 13 s (SLAM error 1.6-2.3 m in every seed; limo_rebuild_2026-12-21.md section 21).
        return w, (4.3, -3.3, math.radians(135)), {"aisle1": (-3.2, -3, -2.2, 2.5), "aisle2": (-0.2, -3, 1.0, 2.5),
                                        "open": (1.0, -4, 5, 4), "top": (-5, 2.5, 5, 4)}
    raise SystemExit(f"unknown world {name}")


# ---------------------------------------------------------------- sensors
@njit(cache=True)
def _ray(g, x, y, a, half, rmax, cls_max, discs):
    """Distance to the first cell with 0 < class <= cls_max along bearing a, or inf."""
    c, s = math.cos(a), math.sin(a)
    n = g.shape[0]
    best = np.inf
    for k in range(discs.shape[0]):
        dx, dy, r = discs[k, 0] - x, discs[k, 1] - y, discs[k, 2]
        b = dx * c + dy * s
        d2 = dx * dx + dy * dy - b * b
        if b > 0 and d2 < r * r:
            best = min(best, b - math.sqrt(r * r - d2))
    t = 0.0
    while t < min(rmax, best):
        gx, gy = int((x + t * c + half) / 0.025), int((y + t * s + half) / 0.025)
        if gx < 0 or gy < 0 or gx >= n or gy >= n:
            break
        v = g[gy, gx]
        if v > 0 and v <= cls_max:
            return t
        t += 0.01
    return best if best < rmax else np.inf


@njit(cache=True)
def _scan(g, x, y, yaw, half, angles, discs):
    out = np.empty(len(angles))
    for i in range(len(angles)):
        out[i] = _ray(g, x, y, yaw + angles[i], half, 12.0, 1, discs)
    return out


@njit(cache=True)
def _depth(g, x, y, yaw, half, discs, w, h, f, cam_x, cam_h, pitch, low_top, glossy):
    ox, oy = x + cam_x * math.cos(yaw), y + cam_x * math.sin(yaw)
    out = np.zeros((h, w))
    for u in range(w):
        lx = -(u - w / 2) / f                                # left, per metre of depth
        a = yaw + math.atan2(lx, math.cos(pitch))
        rt = _ray(g, ox, oy, a, half, 6.0, 1, discs)         # tall
        gl = _ray(g, ox, oy, a, half, 6.0, 2, discs)         # tall or low
        ru = _ray(g, ox, oy, a, half, 6.0, 3, discs)         # anything: black wheels too
        for v in range(h):
            dn = (v - h / 2) / f
            fwd = math.cos(pitch) - dn * math.sin(pitch)     # per metre of depth, camera pitched down by `pitch`
            down = math.sin(pitch) + dn * math.cos(pitch)
            hz = math.hypot(fwd, lx)
            z = np.inf
            if down > 0:
                z = cam_h / down
                if glossy and z > 0.66:                      # floor plane of robot run 21 Dec: 0.246 m, +4.7 deg
                    d2 = math.sin(0.082) + dn * math.cos(0.082)
                    z = min(z, 0.246 / d2) if d2 > 0 else z
            if gl < rt and cam_h - (gl / hz) * down <= low_top and cam_h - (gl / hz) * down >= 0:
                z = min(z, gl / hz)
            if down > 0:                                     # the top side of low things, seen from above
                zt = (cam_h - low_top) / down
                if zt * hz < rt:
                    gx = int((ox + zt * hz * math.cos(a) + half) / 0.025)
                    gy = int((oy + zt * hz * math.sin(a) + half) / 0.025)
                    if 0 <= gx < g.shape[1] and 0 <= gy < g.shape[0] and g[gy, gx] == 2:
                        z = min(z, zt)
            if rt < np.inf and cam_h - (rt / hz) * down >= 0:
                z = min(z, rt / hz)
            # Black wheels (7 cm) return no depth: the floor behind them stays unseen, as on the robot (rover of run
            # 112426), instead of being seen through them.
            if ru < gl and z * hz >= ru and 0.0 <= cam_h - (ru / hz) * down <= 0.07:
                z = 0.0
            out[v, u] = z if z < 6.0 else 0.0
    return out


def body_hit(g, half, x, y, yaw, discs):
    lx = np.concatenate([np.linspace(-HL, HL, 27)] * 2 + [np.full(19, -HL), np.full(19, HL)])
    ly = np.concatenate([np.full(27, -HW), np.full(27, HW)] + [np.linspace(-HW, HW, 19)] * 2)
    c, s = math.cos(yaw), math.sin(yaw)
    gx = ((x + c * lx - s * ly + half) / R).astype(int)
    gy = ((y + s * lx + c * ly + half) / R).astype(int)
    if np.any(g[np.clip(gy, 0, g.shape[0] - 1), np.clip(gx, 0, g.shape[1] - 1)] > 0):
        return True
    for dx, dy, r in discs:
        bx, by = c * (dx - x) + s * (dy - y), -s * (dx - x) + c * (dy - y)
        if math.hypot(max(abs(bx) - HL, 0.0), max(abs(by) - HW, 0.0)) < r:
            return True
    return False


def limo_mount():
    from core import limo
    return limo.LIDAR_MOUNT


# ---------------------------------------------------------------- robot + clock
class Sim:
    def __init__(self, wname, seed, hard=False):
        # hard: worse than measured on the robot, to see what breaks first
        self.q = (dict(lidar=0.018, drop=0.08, yaw=1.15, dist=1.05, gyro=1.01, pitch=math.radians(1.2), h=0.01, depth=0.015,
                       shiny=0.15, glossy=True, tv=0.28, tw=0.22, mount=1.0) if hard else
                  dict(lidar=0.008, drop=0.02, yaw=1.03, dist=1.01, gyro=1.0, pitch=0.0, h=0.0, depth=0.006,
                       shiny=0.04, glossy=False, tv=0.15, tw=0.12, mount=0.0))
        self.rng = np.random.default_rng(seed)
        self.world, start, self.rooms = world(wname, self.rng)
        self.x, self.y, self.yaw = start
        self.start = start
        self.t = 100.0
        self.v = self.w = 0.0
        self.cmd, self.cmd_t = (0.0, 0.0), -1.0
        self.ox = self.oy = 0.0
        self.oyaw = 0.7
        self.walked_into = 0
        self.touches, self.contact_s, self.in_contact, self.contact_log = 0, 0.0, False, []
        self.truth, self.io, self.n = [], None, 0
        self.gyro_bias = math.radians(self.rng.normal(0, 0.01))
        self.angles = np.radians(np.linspace(-110, 110, 247))
        self.queue = []                    # (deliver time, function)
        self.t_cmd0 = None

    # clock used by ros2_main and core.limo
    def monotonic(self):
        return self.t

    def sleep(self, d):
        self.advance(d)

    perf_counter = staticmethod(real_time.perf_counter)

    def strftime(self, fmt):
        return self.tag

    def discs(self):
        out = []
        for x0, y0, x1, y1, sp in self.world.people:
            d = math.hypot(x1 - x0, y1 - y0)
            u = (self.t * sp) % (2 * d)
            u = (u if u < d else 2 * d - u) / d
            px, py = x0 + u * (x1 - x0), y0 + u * (y1 - y0)
            for off in (-0.1, 0.1):                        # two legs, side by side across the walking direction
                out.append((px - off * (y1 - y0) / d, py + off * (x1 - x0) / d, 0.05))
        return np.array(out, dtype=float).reshape(-1, 3)

    def _at(self, mx, my, ma):
        """World pose of a sensor mounted at (mx, my, ma) on the robot, with this run's mounting error."""
        e = self.q["mount"]
        mx, my, ma = mx + 0.01 * e, my - 0.01 * e, ma + math.radians(e)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * mx - s * my, self.y + s * mx + c * my, self.yaw + ma

    def advance(self, d):
        end = self.t + d
        while self.t < end - 1e-9:
            self.tick(0.01)

    def tick(self, dt):
        self.t += dt
        self.n += 1
        cv, cw = self.cmd if self.t - self.cmd_t < 0.5 else (0.0, 0.0)
        self.v += (cv - self.v) * dt / self.q["tv"]                # motor lag
        self.w += (cw - self.w) * dt / self.q["tw"]
        people = self.discs() if self.world.people else np.zeros((0, 3))
        nyaw = self.yaw + self.w * dt
        nx, ny = self.x + self.v * dt * math.cos(nyaw), self.y + self.v * dt * math.sin(nyaw)
        g, half = self.world.g, self.world.half
        moving = abs(self.v) > 0.005 or abs(self.w) > 0.02
        if (moving or len(people)) and body_hit(g, half, nx, ny, nyaw, people):
            if not moving or body_hit(g, half, self.x, self.y, self.yaw, people):
                self.walked_into += not self.in_contact        # a person walks into the standing robot
            elif not self.in_contact:
                self.touches += 1
                self.contact_log.append((round(self.t - (self.t_cmd0 or self.t), 1), round(nx, 2), round(ny, 2),
                                         round(math.degrees(nyaw)), round(self.v, 2), round(self.w, 2)))
            self.in_contact = True
            self.contact_s += dt
            dyaw = 0.0
            if len(people) and not body_hit(g, half, nx, ny, nyaw, np.zeros((0, 3))):
                dyaw = nyaw - self.yaw                     # a person's leg gives way; a wall does not
                self.x, self.y, self.yaw = nx, ny, nyaw
                self.oyaw += dyaw * self.q["yaw"]          # the wheels roll on and count it
                self.ox += self.v * dt * self.q["dist"] * math.cos(self.oyaw)
                self.oy += self.v * dt * self.q["dist"] * math.sin(self.oyaw)
            else:                                          # rubbing along a corner: the body slides off sideways
                for off in (0.004, -0.004):
                    qx, qy = nx - off * math.sin(nyaw), ny + off * math.cos(nyaw)
                    if not body_hit(g, half, qx, qy, nyaw, people):
                        self.ox += self.v * dt * math.cos(self.oyaw)
                        self.oy += self.v * dt * math.sin(self.oyaw)
                        dyaw = nyaw - self.yaw
                        self.x, self.y, self.yaw = qx, qy, nyaw
                        self.oyaw += dyaw
                        break
        else:
            self.in_contact = False
            ds = self.v * dt
            dyaw = nyaw - self.yaw
            self.x, self.y, self.yaw = nx, ny, nyaw
            self.oyaw += dyaw * self.q["yaw"]
            self.ox += ds * self.q["dist"] * math.cos(self.oyaw)
            self.oy += ds * self.q["dist"] * math.sin(self.oyaw)
        io = self.io
        if io is None:
            return
        io._gyro_acc += dyaw * self.q["gyro"] + (self.gyro_bias + self.rng.normal(0, 0.002)) * dt
        io.imu_wz = dyaw / dt
        io.last_rx["imu"] = io.last_rx["odom"] = self.t
        io.odom_pose = (self.ox, self.oy, math.atan2(math.sin(self.oyaw), math.cos(self.oyaw)))
        io.sensor_stamp = self.t
        while self.queue and self.queue[0][0] <= self.t:
            self.queue.pop(0)[1]()
        if self.n % 10 == 0:
            self.truth.append((self.t, self.x, self.y, self.yaw))
            r = _scan(g, *self._at(*limo_mount()), half, self.angles, people)
            r = r + self.rng.normal(0, self.q["lidar"], len(r))
            r[(self.rng.random(len(r)) < self.q["drop"]) | (r < 0.05)] = np.inf
            st = self.t

            def deliver(r=r, st=st):
                io.scan = types.SimpleNamespace(ranges=r, angle_min=self.angles[0], range_min=0.02, range_max=12.0,
                                                angle_increment=self.angles[1] - self.angles[0], header=_hdr(st))
                io.scan_seq += 1
                io.last_rx["scan"] = self.t
            self.queue.append((self.t + 0.05, deliver))    # the scan arrives half a turn of the lidar later
        if self.n % 20 == 5 and io.subs.get("/camera/depth/image_raw"):
            d = _depth(g, *self._at(CAM_X, CAM_Y, CAM_YAW), half, people, W, H, F, 0.0, CAM_H + self.q["h"],
                       CAM_PITCH + self.q["pitch"], LOW_TOP, self.q["glossy"])
            d *= self.rng.normal(1.0, self.q["depth"], d.shape)
            shiny = self.rng.random(d.shape) < self.q["shiny"]        # reflections on glossy tiles measure too far
            shiny[:H // 2] = False
            d = np.where(shiny, d * 1.4, d)
            msg = types.SimpleNamespace(data=(d * 1000).astype(np.uint16).tobytes(), height=H, width=W, step=W * 2,
                                        encoding="16UC1", header=_hdr(self.t))
            info = types.SimpleNamespace(k=[F, 0, W / 2, 0, F, H / 2, 0, 0, 1])

            def dd(msg=msg, info=info):
                io.subs["/camera/depth/camera_info"](info)
                io.subs["/camera/depth/image_raw"](msg)
            self.queue.append((self.t + 0.12, dd))
        self.queue.sort(key=lambda q: q[0])


def _hdr(t):
    return types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9)), frame_id="sim")


class SimIO:
    def __init__(self, sim):
        self.sim, self.subs = sim, {}
        self.scan, self.scan_seq, self.odom_pose = None, 0, None
        self.imu_quat, self.imu_wz, self.sensor_stamp, self._gyro_acc = (0.0, 0.0, 0.0, 1.0), 0.0, None, 0.0
        self.last_rx = {"scan": None, "odom": None, "imu": None}
        self.last_cmd = (0.0, 0.0)
        self.cmds = []
        sim.io = self

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def take_gyro_dyaw(self):
        d, self._gyro_acc = self._gyro_acc, 0.0
        return d

    def age(self, name):
        t = self.last_rx[name]
        return float("inf") if t is None else self.sim.t - t

    def cmd_vel(self, v, w):
        if self.sim.t_cmd0 is None:
            self.sim.t_cmd0 = self.sim.t
        self.last_cmd = (v, w)
        self.cmds.append((self.sim.t, v, w))
        self.sim.cmd, self.sim.cmd_t = (float(v), float(w)), self.sim.t

    def stop(self):
        self.cmd_vel(0.0, 0.0)

    def destroy_node(self):
        pass


def install(sim):
    """Put the virtual clock, a stub rclpy and the simulated robot in place of the real ones."""
    ns = types.SimpleNamespace
    mods = {"rclpy": dict(init=lambda *a, **k: None, shutdown=lambda *a, **k: None,
                          spin_once=lambda io, timeout_sec=0.0: sim.advance(timeout_sec) if timeout_sec else None),
            "rclpy.qos": dict(qos_profile_sensor_data=None, QoSProfile=lambda **k: None,
                              ReliabilityPolicy=ns(RELIABLE=1), HistoryPolicy=ns(KEEP_LAST=1)),
            "sensor_msgs": {}, "sensor_msgs.msg": dict(Image=object, CameraInfo=object)}
    for name, attrs in mods.items():
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
    if not hasattr(signal, "SIGHUP"):
        signal.SIGHUP = signal.SIGTERM
    import ros2_main
    from core import limo
    ros2_main.time = limo.time = sim
    limo.make_io = lambda *a, **k: SimIO(sim)
    return ros2_main


# ---------------------------------------------------------------- scoring (true pose)
def score(sim, summary):
    import cv2
    g, half = sim.world.g, sim.world.half
    T = np.array(sim.truth)
    t0 = sim.t_cmd0
    T = T[T[:, 0] >= t0]
    k = lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * int(r / R) + 1,) * 2)
    free = (g == 0).astype(np.uint8)
    reach = cv2.erode(free, k(0.125))
    _, lab = cv2.connectedComponents(reach)
    cell = lambda x, y: (int((y + half) / R), int((x + half) / R))
    sy, sx = cell(*sim.start[:2])
    near = lab[max(0, sy - 12):sy + 13, max(0, sx - 12):sx + 13]
    ids, cnt = np.unique(near[near > 0], return_counts=True)
    floor = cv2.dilate((lab == ids[np.argmax(cnt)]).astype(np.uint8), k(0.125)) > 0
    tr = np.zeros_like(g)
    pts = np.array([[cell(x, y)[1], cell(x, y)[0]] for x, y in T[:, 1:3]], np.int32)
    cv2.polylines(tr, [pts], False, 1, 1)
    vis = (cv2.dilate(tr, k(0.75)) > 0) & floor
    d = np.hypot(np.diff(T[:, 1]), np.diff(T[:, 2]))
    # longest time inside a 0.25 m circle, true pose (after the 5 s calibration, before the mission ended)
    stall, a = 0.0, 0
    for i in range(len(T)):
        if math.hypot(T[i, 1] - T[a, 1], T[i, 2] - T[a, 2]) > 0.25 or T[i, 0] < t0 + 5:
            a = i
        stall = max(stall, T[i, 0] - T[a, 0])
    w = np.array([c[2] for c in sim.io.cmds])
    s = np.sign(w[np.abs(w) > 0.1])
    # "brake and move": forward starts from standstill, and the share of the time the robot stands or creeps
    v = np.concatenate([[0.0], np.hypot(np.diff(T[:, 1]), np.diff(T[:, 2])) / np.maximum(np.diff(T[:, 0]), 1e-6)])
    slow = v < 0.03
    starts = np.count_nonzero(slow[:-1] & ~slow[1:])
    fe = summary.get("final_estimate") or [0, 0, 0]
    c, si = math.cos(sim.start[2]), math.sin(sim.start[2])
    ex, ey = sim.start[0] + c * fe[0] - si * fe[1], sim.start[1] + si * fe[0] + c * fe[1]
    def room_cov(b):
        """Share (%) of the reachable floor inside room box b that was within 0.75 m of the true path."""
        (y0, x0), (y1, x1) = cell(b[0], b[1]), cell(b[2], b[3])
        f = floor[y0:y1, x0:x1]
        return round(100.0 * float((vis[y0:y1, x0:x1] & f).sum()) / max(1, f.sum()))

    in_room = lambda b: bool(np.any((T[:, 1] > b[0] + 0.25) & (T[:, 1] < b[2] - 0.25) & (T[:, 2] > b[1] + 0.25)
                                    & (T[:, 2] < b[3] - 0.25)))
    return {"touches": sim.touches, "walked_into": sim.walked_into, "contact_s": round(sim.contact_s, 1), "end_s": round(T[-1, 0] - t0),
            "driven_m": round(float(d.sum()), 1), "visited_pct": round(100.0 * vis.sum() / floor.sum()),
            "rooms": "".join("1" if in_room(b) else "0" for b in sim.rooms.values()),
            "room_cov": [room_cov(b) for b in sim.rooms.values()],
            "home_m": round(math.hypot(T[-1, 1] - sim.start[0], T[-1, 2] - sim.start[1]), 2),
            "returned": summary.get("returned_to_start"), "stall_s": round(stall, 1),
            "turn_flips_min": round(60.0 * float(np.count_nonzero(np.diff(s))) / max(1.0, T[-1, 0] - t0), 1),
            "turned_rev": round(float(np.abs(np.diff(T[:, 3])).sum()) / (2 * math.pi), 1),
            "starts_min": round(60.0 * starts / max(1.0, T[-1, 0] - t0), 1), "still_pct": round(100.0 * float(slow.mean())),
            "slam_err_m": round(math.hypot(ex - T[-1, 1], ey - T[-1, 2]), 2),
            "errors": summary.get("agent_errors"), "contacts": sim.contact_log[:4]}


def picture(sim, path):
    import cv2
    g = sim.world.g
    I = np.full((*g.shape, 3), 255, np.uint8)
    I[g == TALL] = (70, 70, 70)
    I[g == LOW] = (0, 140, 255)
    I[g == UNSEEN] = (160, 0, 160)
    T = np.array(sim.truth)
    p = ((T[:, 1:3] + sim.world.half) / R).astype(np.int32)
    for i in range(1, len(p)):
        q = i / len(p)
        cv2.line(I, tuple(map(int, p[i - 1])), tuple(map(int, p[i])), (int(255 * (1 - q)), 120, int(255 * q)), 2)
    for _, x, y, *_ in sim.contact_log:
        cv2.circle(I, (int((x + sim.world.half) / R), int((y + sim.world.half) / R)), 7, (0, 0, 255), 2)
    cv2.imwrite(path, I[::-1])


def run_one(name, seed, max_time, out, hard=False, speed=0.15, profile=None, extra=()):
    sim = Sim(name, seed, hard)
    sim.tag = f"{name}_{seed}"
    rm = install(sim)
    rm.ROOT = out
    rm.main(["--max-time", str(max_time), "--view-port", "0", "--camera-topic", "", "--max-speed", str(speed),
             "--profile", profile or os.path.join(ROOT, "config", "scenes", "limo.json"), *extra])
    d = os.path.join(out, "runs", "limo_" + sim.tag)
    with open(os.path.join(d, "summary.json"), encoding="utf-8") as f:
        s = score(sim, json.load(f))
    picture(sim, os.path.join(d, "true_path.png"))
    np.savetxt(os.path.join(d, "truth.csv"), np.array(sim.truth), delimiter=",", fmt="%.4f")
    with open(os.path.join(d, "score.json"), "w") as f:
        json.dump(s, f)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("worlds", nargs="+")
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--max-time", type=float, default=300.0)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--speed", type=float, default=0.15, help="speed cap in m/s")
    ap.add_argument("--profile", default=None, help="other scene profile than config/scenes/limo.json")
    ap.add_argument("--hard", action="store_true", help="worse sensors, wheels and motors than measured on the robot")
    ap.add_argument("--out", default=os.path.join(ROOT, "runs", "sim"))
    ap.add_argument("--one", type=int, default=None, help="internal: run this seed in this process")
    a = ap.parse_args()
    if a.one is not None:
        run_one(a.worlds[0], a.one, a.max_time, a.out, a.hard, a.speed, a.profile)
        return
    todo = [(w, s) for w in a.worlds for s in range(a.seeds)]
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", PYTHONIOENCODING="utf-8")
    live, res = [], {}
    os.makedirs(a.out, exist_ok=True)
    while todo or live:
        while todo and len(live) < a.jobs:
            w, s = todo.pop(0)
            log = open(os.path.join(a.out, f"{w}_{s}.log"), "w", encoding="utf-8")
            live.append((w, s, subprocess.Popen([sys.executable, "-m", "evaluation.limo_sim", w, "--one", str(s), "--out",
                                                 a.out, "--max-time", str(a.max_time), "--speed", str(a.speed)] + ["--hard"] * a.hard
                                                + (["--profile", os.path.abspath(a.profile)] if a.profile else []),
                                                cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)))
        for j in list(live):
            if j[2].poll() is not None:
                live.remove(j)
                res[j[:2]] = j[2].returncode
        real_time.sleep(0.2)
    cols = ("touches", "walked_into", "driven_m", "visited_pct", "rooms", "home_m", "returned", "end_s", "stall_s", "turn_flips_min",
            "turned_rev", "starts_min", "still_pct", "slam_err_m", "errors", "contacts")
    print("world_seed      " + " ".join(cols))
    for (w, s), rc in sorted(res.items()):
        p = os.path.join(a.out, "runs", f"limo_{w}_{s}", "score.json")
        if rc or not os.path.exists(p):
            print(f"{w}_{s}: FAILED rc={rc}, see {a.out}/{w}_{s}.log")
            continue
        with open(p) as f:
            q = json.load(f)
        print(f"{w + '_' + str(s):14s}  " + "  ".join(str(q[c]) for c in cols))


if __name__ == "__main__":
    main()
