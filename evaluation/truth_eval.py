#!/usr/bin/env python3
"""Score a run against the scene's real geometry (evaluation/data/scene_truth.json, read from CoppeliaSim by scene_truth.py).

  python -m evaluation.truth_eval runs/<run_id> [scene_truth.json]   # writes runs/<run_id>/truth_eval.json;
                                   # default: the truth file the run was scored against at run time

Adds what the sensor-built reference grid cannot give:
  * map accuracy against the real walls and objects (independent of the robot's own sensor),
  * true floor coverage and free space mapped outside the arena,
  * object detection: how many real objects were detected and how many detections are real,
  * the final-result definitions (DECISIONS.md D35): map precision/recall/F1 at 10 cm on the walls the camera can see,
    and the share of the floor the robot body can reach that is mapped as free.
The scene file stores sizes but not orientations, so each footprint's orientation is taken as the one that overlaps the
run's reference grid best (a near-square footprint is unaffected). Used for scoring only; the robot never sees it.
"""
import json
import os
import sys

import cv2
import numpy as np
from scipy import ndimage

from core.planner import NARROW_CLEARANCE_CELLS, kernel_for
from evaluation.accuracy_evaluator import evaluate_grid_accuracy

RES, X0 = 0.05, -5.5
ARENA_HALF = 4.95            # inner face of the 10 x 10 m outer wall (wall centres at +/-5 m, 0.10 m thick)
BAND = (0.04, 0.25)          # obstacle height band above the floor that the robot treats as obstacles (m); the
                             # perception band is 0.04-0.20 m above the body origin, which sits ~0.055 m up
FINAL_TOL_M = 0.10           # tolerance of the final wall scores (D35)
MATCH_M = 0.5                # a detection within this distance of a real object counts as that object
ROBOT_PREFIXES = ("/Base", "/Kinect", "/kinect")


def _centres(n, x0=X0):
    c = x0 + (np.arange(n) + 0.5) * RES
    return np.meshgrid(c, c)  # X[gy, gx], Y[gy, gx]


def _rect(X, Y, cx, cy, sx, sy):
    return (np.abs(X - cx) <= sx / 2 + RES / 2) & (np.abs(Y - cy) <= sy / 2 + RES / 2)


def load_truth(scene_json, ref_logodds):
    N = ref_logodds.shape[0]
    X, Y = _centres(N)
    ref_occ = cv2.dilate((ref_logodds >= 1.0).astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)  # tolerate 10 cm offsets
    objs = json.load(open(scene_json, encoding="utf-8"))["objects"]
    walls, objects = np.zeros((N, N), bool), {}
    for o in objs:
        a, size = o["alias"], o.get("bbox_size")
        # The robot model sits under the wall object guard15 in the scene tree (/guard15/Base/...), so its own parts
        # passed the "guard" wall test below and were scored as wall at the start pose.
        if size is None or a.startswith(ROBOT_PREFIXES) or "/Base" in a or "ResizableFloor" in a:
            continue
        z0, z1 = o["pos"][2] - size[2] / 2, o["pos"][2] + size[2] / 2
        if z1 < BAND[0] or z0 > BAND[1]:
            continue
        cx, cy = o["pos"][:2]
        cand = [_rect(X, Y, cx, cy, size[0], size[1]), _rect(X, Y, cx, cy, size[1], size[0])]
        m = max(cand, key=lambda c: ref_occ[c].mean() if c.any() else 0.0)
        top = a.split("/")[1]
        if top.startswith(("wall_", "guard")):
            walls |= m
        else:
            objects[top] = objects.get(top, np.zeros((N, N), bool)) | m
    return walls, objects


def observable(occ, x0, area, start_xy, clearance_m=0.15, range_m=8.0, step_cells=4, n_rays=1440):
    """Truth obstacle cells a robot on this floor can ever see: those the depth camera's rays first hit from some
    reachable spot (clearance_m from every obstacle, connected to the start). Mesh truth also holds cells inside solid
    rubble that no sensor reaches; against the raw truth recall cannot pass ~89 % on the rescue floor even with
    ground-truth pose and every reachable spot visited. Scene geometry only: the run is not used."""
    from scipy import ndimage as nd
    N = occ.shape[0]
    X, Y = _centres(N, x0)
    inside = (X > area[0]) & (X < area[1]) & (Y > area[2]) & (Y < area[3])
    trav = inside & (nd.distance_transform_edt(~occ) * RES >= clearance_m)
    lab, _ = nd.label(trav)
    sx, sy = int((start_xy[0] - x0) / RES), int((start_xy[1] - x0) / RES)
    reach = lab == lab[sy, sx]
    ys, xs = np.nonzero(reach)
    keep = (ys % step_cells == 0) & (xs % step_cells == 0)
    ang = np.linspace(0.0, 2 * np.pi, n_rays, endpoint=False)
    steps = np.arange(1, int(range_m / RES), dtype=np.float64)
    cos_s, sin_s = np.outer(np.cos(ang), steps), np.outer(np.sin(ang), steps)
    seen = np.zeros_like(occ)
    for gy, gx in zip(ys[keep], xs[keep]):
        px, py = np.rint(gx + cos_s).astype(int), np.rint(gy + sin_s).astype(int)
        ok = (px >= 0) & (px < N) & (py >= 0) & (py < N)
        o = np.zeros(px.shape, bool)
        o[ok] = occ[py[ok], px[ok]]
        has = o.any(axis=1)
        first = np.argmax(o, axis=1)
        seen[py[has, first[has]], px[has, first[has]]] = True
    return seen


def visible_wall_scores(occ, ref, slam):
    """Precision, recall, F1 of the robot's occupied cells against the truth obstacle cells the camera saw: those within
    FINAL_TOL_M of an occupied cell of the reference grid (same depth stream placed with the true pose)."""
    tol = int(round(FINAL_TOL_M / RES))
    seen = cv2.dilate((ref >= 1.0).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, kernel_for(tol)))
    visible = occ & seen.astype(bool)
    m = evaluate_grid_accuracy(np.where(visible, 5.0, 0.0), slam, resolution=RES, tolerance_m=FINAL_TOL_M,
                               save_plots=False)
    return {"precision": m["precision"], "recall": m["recall"], "f1_score": m["f1_score"],
            "visible_wall_cells": int(visible.sum()), "all_wall_cells": int(occ.sum()), "tolerance_m": FINAL_TOL_M}


def reachable_floor(occ, inside, start, clearance_cells=NARROW_CLEARANCE_CELLS):
    """Free floor the robot body can cover from start (row, col): its centre keeps the planner's tightest clearance from
    every truth obstacle (4-connected, as the planner does not cut corners), and the body reaches that far around it."""
    body = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, kernel_for(clearance_cells))
    labels, _ = ndimage.label(inside & (cv2.dilate(occ.astype(np.uint8), body) == 0))
    assert labels[start], f"start cell {start} is not free floor at this clearance"
    return cv2.dilate((labels == labels[start]).astype(np.uint8), body).astype(bool) & inside & ~occ


def evaluate(run_dir, scene_json="evaluation/data/scene_truth.json"):
    art = os.path.join(run_dir, "artifacts")
    slam, ref = np.load(os.path.join(art, "slam_grid.npy")), np.load(os.path.join(art, "true_grid.npy"))
    spec = json.load(open(scene_json, encoding="utf-8"))
    N = ref.shape[0]
    X, Y = _centres(N, spec.get("x0", X0))   # map window origin (scene profile map_half_m)
    if "grid" in spec:   # mesh-based truth (scene_truth_mesh.py): any scene, compound shapes included
        walls, objects = np.load(spec["grid"]).astype(bool), {}
        assert walls.shape == ref.shape, f"truth grid {walls.shape} vs map {ref.shape}: rebuild it for this map window"
        x0, x1, y0, y1 = spec["area_xyxy"]
        inside = (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
    else:                # box-based truth (scene_truth.py): scene 1
        walls, objects = load_truth(scene_json, ref)
        inside = (np.abs(X) < ARENA_HALF) & (np.abs(Y) < ARENA_HALF)
    occ = walls.copy()
    for m in objects.values():
        occ |= m
    truth = np.zeros((N, N), np.float32)
    truth[inside] = -5.0
    truth[occ] = 5.0

    out = {"scene": scene_json, "objects_in_band": sorted(objects), "match_radius_m": MATCH_M}
    out["map_vs_scene"] = evaluate_grid_accuracy(truth, slam, resolution=RES, tolerance_m=0.15, save_plots=False)
    out["reference_vs_scene"] = evaluate_grid_accuracy(truth, ref, resolution=RES, tolerance_m=0.15, save_plots=False)
    if "grid" in spec:
        # Recall against the cells a robot on this floor can see at all (observable()); precision stays against the
        # full truth. The raw scores above are kept unchanged.
        cache = spec["grid"].replace(".npy", "_observable.npy")
        if os.path.exists(cache):
            vis = np.load(cache)
        else:
            traj = np.genfromtxt(os.path.join(run_dir, "trajectory.csv"), delimiter=",", names=True, max_rows=1)
            vis = observable(occ, spec.get("x0", X0), spec["area_xyxy"], (float(traj["gt_x_m"]), float(traj["gt_y_m"])))
            np.save(cache, vis)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))   # same 0.15 m tolerance as evaluate_grid_accuracy
        for name, grid in (("map_vs_observable_scene", slam), ("reference_vs_observable_scene", ref)):
            g_occ = (grid >= 1.0).astype(np.uint8)
            p = out[name.replace("observable_", "")]["precision"]
            r = float((vis & cv2.dilate(g_occ, k).astype(bool)).sum() / max(1, vis.sum()))
            out[name] = {"precision": p, "recall": r, "f1_score": 2 * p * r / (p + r) if p + r else 0.0,
                         "observable_obstacle_cells": int(vis.sum()), "all_obstacle_cells": int(occ.sum())}

    out["map_vs_visible_walls"] = visible_wall_scores(occ, ref, slam)

    first = np.genfromtxt(os.path.join(run_dir, "trajectory.csv"), delimiter=",", names=True, max_rows=1)
    x0 = spec.get("x0", X0)
    start = (int((float(first["gt_y_m"]) - x0) / RES), int((float(first["gt_x_m"]) - x0) / RES))
    reach = reachable_floor(occ, inside, start)
    free_truth = inside & ~occ
    slam_free, slam_known = slam <= -0.5, (slam <= -0.5) | (slam >= 1.0)
    out["true_floor_area_m2"] = float(free_truth.sum() * RES ** 2)
    out["floor_mapped_as_free_pct"] = float(100.0 * (slam_free & free_truth).sum() / free_truth.sum())
    out["arena_observed_pct"] = float(100.0 * (slam_known & inside).sum() / inside.sum())
    out["reachable_floor"] = {"mapped_free_pct": float(100.0 * (slam_free & reach).sum() / reach.sum()),
                              "area_m2": float(reach.sum() * RES ** 2), "clearance_m": NARROW_CLEARANCE_CELLS * RES}
    outside = ~inside if "grid" in spec else ((np.abs(X) > 5.05) | (np.abs(Y) > 5.05))
    out["free_mapped_outside_arena_m2"] = float((slam_free & outside).sum() * RES ** 2)

    kg = json.load(open(os.path.join(art, "knowledge_graph.json"), encoding="utf-8"))
    ents = [e for e in kg["entities"].values() if e["class_name"] != "wall"]
    pts = np.array([e["world_pos"][:2] for e in ents]) if ents else np.empty((0, 2))
    names = sorted(objects)
    dist = np.full((len(pts), len(names)), np.inf)
    for j, nm in enumerate(names):
        cells = np.column_stack([X[objects[nm]], Y[objects[nm]]])
        for i, p in enumerate(pts):
            dist[i, j] = float(np.min(np.hypot(*(cells - p).T)))
    found = [nm for j, nm in enumerate(names) if len(pts) and dist[:, j].min() <= MATCH_M]
    real_det = int((dist.min(axis=1) <= MATCH_M).sum()) if len(pts) and len(names) else 0
    chair_det = [i for i, e in enumerate(ents) if e["class_name"] == "chair"]
    real_chairs = [j for j, nm in enumerate(names) if "chair" in nm.lower()]
    out["detection"] = {
        "real_objects": len(names), "objects_found": len(found), "objects_found_names": found,
        "object_recall_pct": 100.0 * len(found) / max(1, len(names)),
        "detections": len(pts), "detections_on_a_real_object": real_det,
        "detection_precision_pct": 100.0 * real_det / max(1, len(pts)),
        "labelled_chair": len(chair_det), "real_chairs": len(real_chairs),
        "chair_labels_on_the_real_chair": int(sum(1 for i in chair_det for j in real_chairs if dist[i, j] <= MATCH_M)),
        "wall_entities": len(kg["entities"]) - len(ents),
    }
    out["knowledge_graph"] = {"rooms": len(kg["rooms"]), "doorways": len(kg["doorways"]),
                              "rooms_with_centroid_set": sum(1 for r in kg["rooms"].values() if tuple(r["centroid"]) != (0.0, 0.0)),
                              "doorways_connecting_rooms_other_than_1_2": sum(1 for d in kg["doorways"].values() if d["connects_rooms"] != [1, 2])}
    json.dump(out, open(os.path.join(run_dir, "truth_eval.json"), "w", encoding="utf-8"), indent=1)
    print(f"  [SAVED] {os.path.join(run_dir, 'truth_eval.json')}")
    return out


def truth_file_of(run_dir):
    """The scene truth file a run was scored against (its truth_eval.json), else scene 1's."""
    done = os.path.join(run_dir, "truth_eval.json")
    if os.path.exists(done):
        return json.load(open(done, encoding="utf-8"))["scene"]
    return "evaluation/data/scene_truth.json"


if __name__ == "__main__":
    r = evaluate(sys.argv[1], scene_json=sys.argv[2] if len(sys.argv) > 2 else truth_file_of(sys.argv[1]))
    g, f = r["map_vs_scene"], r["reference_vs_scene"]
    print(f"  map vs real scene: accuracy {g['accuracy_meters'] * 100:.1f} cm, completion {g['completion_meters'] * 100:.1f} cm, "
          f"precision {g['precision'] * 100:.1f} %, recall {g['recall'] * 100:.1f} %, F1 {g['f1_score'] * 100:.1f} %")
    print(f"  sensor reference vs real scene: accuracy {f['accuracy_meters'] * 100:.1f} cm, recall {f['recall'] * 100:.1f} %")
    if "map_vs_observable_scene" in r:
        o = r["map_vs_observable_scene"]
        print(f"  map vs observable scene ({o['observable_obstacle_cells']} of {o['all_obstacle_cells']} cells): precision "
              f"{o['precision'] * 100:.1f} %, recall {o['recall'] * 100:.1f} %, F1 {o['f1_score'] * 100:.1f} %")
    print(f"  floor mapped as free {r['floor_mapped_as_free_pct']:.1f} % of {r['true_floor_area_m2']:.1f} m2 | free outside arena "
          f"{r['free_mapped_outside_arena_m2']:.2f} m2")
    v, c = r["map_vs_visible_walls"], r["reachable_floor"]
    print(f"  final (D35): walls seen by the camera ({v['visible_wall_cells']} of {v['all_wall_cells']} cells, 10 cm): "
          f"precision {v['precision'] * 100:.1f} %, recall {v['recall'] * 100:.1f} %, F1 {v['f1_score'] * 100:.1f} %")
    print(f"  final (D35): reachable floor mapped as free {c['mapped_free_pct']:.1f} % of {c['area_m2']:.1f} m2 "
          f"({c['clearance_m'] * 100:.0f} cm clearance)")
    print("  detection:", r["detection"])
    print("  knowledge graph:", r["knowledge_graph"])
