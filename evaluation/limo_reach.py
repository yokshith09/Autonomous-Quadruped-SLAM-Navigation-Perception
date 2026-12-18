"""How much of a saved LIMO map is reachable from the robot's final pose at each clearance margin.

Doorway check (open problem O1): if frontiers beyond a door appear only at small margins, the map closes the door.
Usage: python -m evaluation.limo_reach runs/<limo_run> [--no-camera]
"""
import argparse
import json
import os

import cv2
import numpy as np

RES, HALF = 0.05, 8.0          # LIMO map: 5 cm cells, map_half_m 8.0 (config/scenes/limo.json)
OCC, FREE, CAM_OCC = 1.0, -0.5, 1.2


def reach(run, no_camera=False, margins_cm=(30, 25, 20, 15, 10)):
    L = np.load(os.path.join(run, "occupancy_log_odds.npy"))
    cam_path = os.path.join(run, "camera_layer_log_odds.npy")
    cam = np.load(cam_path) >= CAM_OCC if os.path.exists(cam_path) else np.zeros(L.shape, bool)
    x, y = json.load(open(os.path.join(run, "summary.json")))["final_estimate"][:2]
    rx, ry = int((x + HALF) / RES), int((y + HALF) / RES)
    occ, free = L > OCC, L <= FREE
    if no_camera:              # what the lidar alone would allow (camera marks treated as free floor)
        occ, free = occ & ~cam, free | cam
    unk = ~occ & ~free
    frontier = free & (cv2.dilate(unk.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    rows = []
    for cm in margins_cm:
        c = int(round(cm / 100 / RES))
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * c + 1, 2 * c + 1))
        trav = (free & ~(cv2.dilate(occ.astype(np.uint8), k) > 0)).astype(np.uint8)
        _, lab = cv2.connectedComponents(trav, connectivity=4)
        ys, xs = np.nonzero(trav)
        if len(xs) == 0:
            rows.append((cm, 0.0, 0, int(frontier.sum())))
            continue
        i = np.argmin((xs - rx) ** 2 + (ys - ry) ** 2)
        comp = lab == lab[ys[i], xs[i]]
        near = cv2.dilate(comp.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        rows.append((cm, round(float(comp.sum()) * RES * RES, 1), int((frontier & near).sum()), int(frontier.sum())))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--no-camera", action="store_true")
    a = ap.parse_args()
    print("margin_cm  reachable_m2  frontier_cells_reachable / total")
    for cm, m2, fr, tot in reach(a.run, a.no_camera):
        print(f"{cm:9d}  {m2:12.1f}  {fr:6d} / {tot}")
