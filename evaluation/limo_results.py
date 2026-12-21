"""Results of LIMO robot runs: one table row per run, and the SLAM check on the recorded raw sensor data.

    python -m evaluation.limo_results runs/limo_A runs/limo_B ...            # table (markdown)
    python -m evaluation.limo_results --slam out.png runs/limo_A ...         # needs --record runs: old ICP against scan map

The table holds what the robot measured itself. Touches and the true distance to the start are not in it: nobody but a
person with a tape measure knows them, so those two columns are left empty on purpose.
The bag is read directly (SQLite + CDR); ROS is not needed.
"""
import argparse
import glob
import json
import math
import os
import sqlite3
import struct

import numpy as np

from core import limo


def _header(b):
    s, ns, n = struct.unpack_from("<iII", b, 4)
    return s + ns * 1e-9, 12 + n                       # stamp, offset (from the CDR payload) behind the frame name


def _align(o, n):
    return 4 + (o + n - 1) // n * n


def read_bag(run):
    """-> dict of arrays: imu (t, wz), odom (t, x, y, yaw), scan list of (t, points in the robot frame)"""
    db = sqlite3.connect(glob.glob(os.path.join(run, "bag", "*.db3"))[0])
    names = dict(db.execute("select id, name from topics"))
    imu, odom, scan = [], [], []
    for tid, b in db.execute("select topic_id, data from messages order by timestamp"):
        name = names[tid]
        if name == "/scan":
            t, o = _header(b)
            o = _align(o, 4)
            a0, _, da, _, _, rmin, rmax = struct.unpack_from("<7f", b, o)
            n, = struct.unpack_from("<I", b, o + 28)
            scan.append((t, limo.scan_to_points(np.frombuffer(b, np.float32, n, o + 32), a0, da, rmin, rmax)))
        elif name == "/odom":
            t, o = _header(b)
            o = _align(o, 4)
            n, = struct.unpack_from("<I", b, o)
            x, y, _, *q = struct.unpack_from("<7d", b, _align(o - 4 + 4 + n, 8))
            odom.append((t, x, y, limo.yaw_from_quat(*q)))
        elif name == "/imu":
            t, o = _header(b)
            imu.append((t, struct.unpack_from("<d", b, _align(o, 8) + 32 + 72 + 16)[0]))
    return {"imu": np.array(imu), "odom": np.array(odom), "scan": scan}


def replay(bag, est):
    """Feed the recorded scans, wheel distances and gyro turns to an estimator. -> poses and scans while moving"""
    imu, od = bag["imu"], bag["odom"]
    yaw = np.concatenate([[0.0], np.cumsum(imu[1:, 1] * np.clip(np.diff(imu[:, 0]), 0.0, 0.1))])
    ou = np.unwrap(od[:, 3])
    prev, out, used, n = None, [], 0, 0
    for t, pts in bag["scan"]:
        cur = (np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2]), np.interp(t, od[:, 0], ou),
               np.interp(t, imu[:, 0], yaw))
        if prev is None:
            prev = cur
        f = (cur[0] - prev[0]) * math.cos(prev[2]) + (cur[1] - prev[1]) * math.sin(prev[2])
        w = cur[3] - prev[3]
        prev = cur
        if out and abs(f) < 1e-4 and abs(w) < 1e-3:
            est.pose.yaw += w                          # standing still, as SLAMAgent.zupt
            continue
        h = est.pose.yaw + w / 2
        p = est.update(pts, f * math.cos(h), f * math.sin(h), w, t)
        n += 1
        used += bool(getattr(p, "accepted", False))
        out.append((p.x, p.y, p.yaw, pts))
    return out, used / max(1, n)


def blur(track, res=0.05, max_r=5.0):
    """Effective number of map cells the lidar hits are spread over (exp of the entropy). The same scans in a sharper
    map fill fewer cells, so lower is better; only comparable within one run."""
    w = []
    for x, y, a, p in track:
        p = p[np.hypot(p[:, 0], p[:, 1]) < max_r]
        c, s = math.cos(a), math.sin(a)
        w.append(np.column_stack([c * p[:, 0] - s * p[:, 1] + x, s * p[:, 0] + c * p[:, 1] + y]))
    _, n = np.unique(np.floor(np.vstack(w) / res).astype(int), axis=0, return_counts=True)
    q = n / n.sum()
    return float(np.exp(-(q * np.log(q)).sum()))


def picture(track, title, half=7.0, res=0.025):
    import cv2
    n = int(2 * half / res)
    g = np.zeros((n, n), np.float32)
    for x, y, a, p in track:
        c, s = math.cos(a), math.sin(a)
        i = ((c * p[:, 0] - s * p[:, 1] + x + half) / res).astype(int)
        j = ((s * p[:, 0] + c * p[:, 1] + y + half) / res).astype(int)
        ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
        g[n - 1 - j[ok], i[ok]] += 1
    im = cv2.cvtColor(255 - np.clip(np.sqrt(g) * 50, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    tr = np.array([[(q[0] + half) / res, n - 1 - (q[1] + half) / res] for q in track], np.int32)
    cv2.polylines(im, [tr], False, (0, 160, 0), 1)
    cv2.putText(im, title, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 200), 1)
    return im


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--slam", default=None, metavar="PNG", help="replay the bags through both estimators, write the maps")
    a = ap.parse_args()
    if a.slam:
        import cv2
        from core.scan_map import ScanMapEstimator
        from core.slam import ICPPoseEstimator
        rows = []
        print("| Run | Scans used, ICP | Scans used, scan map | Map blur ICP | Map blur scan map | Ratio |\n|---|---|---|---|---|---|")
        for run in a.runs:
            bag = read_bag(run)
            old, u0 = replay(bag, ICPPoseEstimator(0.0, 0.0, 0.0, icp_yaw_weight=0.1, manhattan_gain=0.0))
            new, u1 = replay(bag, ScanMapEstimator(0.0, 0.0, 0.0))
            b0, b1 = blur(old), blur(new)
            name = os.path.basename(run.rstrip("/\\"))
            print(f"| {name} | {100 * u0:.0f} % | {100 * u1:.0f} % | {b0:.0f} | {b1:.0f} | {b0 / b1:.1f} |", flush=True)
            rows.append(np.hstack([picture(old, "ICP  " + name), picture(new, "scan map  " + name)]))
        cv2.imwrite(a.slam, np.vstack(rows))
        return
    print("| Run | Commit | Time s | Driven m | Free floor m2 | Covered m2 | Longest stall s | Bumps felt | Back at start "
          "(own estimate) | Touches (seen) | Distance to start (tape) |\n" + "|---" * 11 + "|")
    for run in a.runs:
        with open(os.path.join(run, "summary.json"), encoding="utf-8") as f:
            s = json.load(f)
        with open(os.path.join(run, "manifest.json"), encoding="utf-8") as f:
            commit = json.load(f)["commit"]
        print(f"| {s['run_id']} | {commit} | {s['duration_s']:.0f} | {s['driven_m_odometry']:.1f} | {s['free_area_m2']:.1f} | "
              f"{s.get('covered_m2', '-')} | {s.get('longest_stall_s', '-')} | {s.get('bumps', '-')} | "
              f"{'yes' if s['returned_to_start'] else 'no'}, {s['distance_from_start_estimate_m']:.2f} m |  |  |")


if __name__ == "__main__":
    main()
