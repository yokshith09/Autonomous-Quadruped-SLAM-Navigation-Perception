"""Where the lidar and the depth camera really sit on the LIMO, measured from recorded runs (--record).

    python -m evaluation.limo_mount runs/limo_A runs/limo_B ...

Lidar: between two scans the wheels and gyro give the motion A of the robot, matching the scans gives the motion B of the
lidar. For a fixed mounting X every pair obeys A X = X B; straight stretches give its direction, turns give x and y.
Camera: the depth image saved with each snapshot must show walls and legs where the lidar scan of that moment has them.
Put the results into core/limo.py LIDAR_MOUNT and config/scenes/limo.json camera_x_m, camera_y_m, camera_yaw_deg. Repeat
after a sensor was moved. Needs scipy (PC only). No ground truth: only the robot's own sensors are used.
"""
import csv
import json
import math
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

from core import limo
from core.depth import DepthObstacles
from evaluation.limo_results import read_bag


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def match(P, Q, x0):
    """Motion (x, y, yaw) that lays scan P on scan Q, and the median distance left."""
    k = cKDTree(Q)
    P = P[np.hypot(P[:, 0], P[:, 1]) < 6.0]
    f = lambda x: np.minimum(k.query(P @ rot(x[2]).T + x[:2])[0], 0.15)
    s = least_squares(f, x0, loss="soft_l1", f_scale=0.02, diff_step=1e-4, x_scale=[0.05, 0.05, 0.02])
    return s.x, float(np.median(f(s.x)))


def motion_pairs(bag, step=9, lag=12):
    """(robot dx, dy, dyaw, lidar dx, dy, dyaw) for clean straight stretches and clean turns on the spot."""
    im, od, st = bag["imu"], bag["odom"], bag["scan"]
    gyro = np.concatenate([[0.0], np.cumsum(im[1:, 1] * np.clip(np.diff(im[:, 0]), 0.0, 0.1))])
    ou = np.unwrap(od[:, 3])
    at = lambda t: [np.interp(t, od[:, 0], q) for q in (od[:, 1], od[:, 2], ou)] + [np.interp(t, im[:, 0], gyro)]
    out = []
    for i in range(60, len(st) - lag, step):
        a, b = at(st[i][0]), at(st[i + lag][0])
        dy = b[3] - a[3]
        v = rot(-a[2]) @ np.array([b[0] - a[0], b[1] - a[1]])
        d = math.hypot(*v)
        if (0.25 < abs(dy) < 1.2 and d < 0.06) or (d > 0.12 and abs(dy) < 0.06):
            (x, y, w), e = match(st[i + lag][1], st[i][1], [v[0], v[1], dy])
            if e < 0.02 and abs(w - dy) < 0.06:
                out.append((v[0], v[1], dy, x, y, w))
    return np.array(out)


def lidar_mount(pairs):
    f = lambda x: np.concatenate([rot(q[2]) @ x[:2] + q[:2] - x[:2] - rot(x[2]) @ q[3:5] for q in pairs])
    s = least_squares(f, [0.0, 0.0, 0.0], loss="soft_l1", f_scale=0.01)
    return s.x, float(np.median(np.abs(f(np.zeros(3))))), float(np.median(np.abs(f(s.x))))


def camera_frames(run, bag, mount):
    """[(camera points straight from the depth image, their height, tree of the lidar scan in robot coordinates)]"""
    T = np.genfromtxt(os.path.join(run, "trajectory.csv"), delimiter=",", skip_header=1, usecols=range(7))
    od, im = bag["odom"], bag["imu"]
    dist = lambda x, y: np.cumsum(np.r_[0.0, np.hypot(np.diff(x), np.diff(y))])
    g = np.arange(8.0, T[-1, 0] - 10.0, 0.05)
    a, s = np.interp(g, T[:, 0], dist(T[:, 4], T[:, 5])), dist(od[:, 1], od[:, 2])
    off = min((float(np.std(a - np.interp(g + o, od[:, 0], s))), o) for o in np.arange(od[0, 0] - 5, od[0, 0] + 40, 0.05))[1]
    with open(os.path.join(run, "summary.json"), encoding="utf-8") as f:
        K = json.load(f).get("camera_intrinsics")
    index = os.path.join(run, "snapshots", "index.csv")
    if K is None or not os.path.exists(index):
        return []
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "scenes", "limo.json")) as f:
        prof = json.load(f)
    D = DepthObstacles(cam_x=0.0, height_m=prof["camera_height_m"], pitch_deg=prof["camera_pitch_deg"], max_range=2.0, stride=4)
    D.set_intrinsics([K[0], 0, K[2], 0, K[1], K[3], 0, 0, 1])
    st, out = np.array([q[0] for q in bag["scan"]]), []
    for row in csv.DictReader(open(index)):
        Z = cv2.imread(os.path.join(run, "snapshots", row["file"].replace(".jpg", "_depth.png")), -1)
        t = float(row["t_s"]) + off
        if Z is None or float(row["t_s"]) < 6 or abs(np.interp(t, im[:, 0], im[:, 1])) > 0.15:
            continue
        p = D.cloud(Z.astype(np.float32) / 1000.0)
        scan = bag["scan"][int(np.argmin(np.abs(st - t)))][1]
        out.append((np.column_stack([p @ D.fwd, p @ D.left]), D.heights(p), cKDTree(scan @ rot(mount[2]).T + mount[:2])))
    return out


def camera_mount(frames, lo, hi, x0):
    q = [(p[(h > lo) & (h < hi) & (np.hypot(p[:, 0], p[:, 1]) < 1.3)], k) for p, h, k in frames]
    q = [(p[::max(1, len(p) // 150)], k) for p, k in q if len(p) > 30]
    if not q:
        return None
    f = lambda x: np.concatenate([np.minimum(k.query(p @ rot(x[2]).T + x[:2])[0], 0.25) for p, k in q])
    s = least_squares(f, x0, loss="soft_l1", f_scale=0.02, diff_step=1e-3)
    return s.x, float(np.median(f(np.array(x0)))), float(np.median(f(s.x))), len(q)


def main(runs):
    limo.LIDAR_MOUNT = (0.0, 0.0, 0.0)       # raw lidar coordinates
    say = lambda x: f"x {x[0]:+.3f} m, y {x[1]:+.3f} m, direction {math.degrees(x[2]):+.1f} deg"
    bags, pairs = {}, []
    for run in runs:
        bags[run] = read_bag(run)
        m = motion_pairs(bags[run])
        if len(m) < 20:
            print(f"{run}: too little clean motion")
            continue
        pairs.append(m)
        x, before, after = lidar_mount(m)
        print(f"{os.path.basename(run)}: lidar {say(x)} | error {1000 * before:.1f} -> {1000 * after:.1f} mm ({len(m)} pairs)")
    mount, _, _ = lidar_mount(np.vstack(pairs))
    print(f"LIDAR all runs: {say(mount)}")
    frames = [q for run in runs for q in camera_frames(run, bags[run], mount)]
    for lo in (0.05, 0.10, 0.15, 0.20):
        r = camera_mount(frames, lo, lo + 0.05, [mount[0], 0.0, 0.0])
        if r is not None:
            print(f"CAMERA from things {100 * lo:.0f}-{100 * lo + 5:.0f} cm high: {say(r[0])} | distance to the lidar "
                  f"{100 * r[1]:.1f} -> {100 * r[2]:.1f} cm ({r[3]} images)")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1:])
