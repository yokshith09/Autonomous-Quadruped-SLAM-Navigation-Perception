"""2-D scan-matching SLAM primitives with Point-to-Line Metric ICP & Loop Closure.

Provides:
- 2D surface normal estimation via local neighborhood PCA
- Point-to-Line Metric ICP (Generalized ICP) for sub-centimeter wall locking
- SVD Point-to-Point ICP for fallback
- KeyframeLoopManager for submap keyframing and loop closure detection
- ICPPoseEstimator: high-precision incremental base pose tracking
"""

from dataclasses import dataclass
import math
import numpy as np
from typing import List, Tuple, Optional, Dict, Any

from core import loop_verify

try:
    from scipy.spatial import cKDTree
except ImportError:  # pragma: no cover
    cKDTree = None


def wrap_angle(angle: float) -> float:
    """Normalise an angle to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _nearest_neighbours(source: np.ndarray, target: np.ndarray):
    if cKDTree is not None:
        return cKDTree(target).query(source)
    delta = source[:, None, :] - target[None, :, :]
    distances = np.linalg.norm(delta, axis=2)
    indices = np.argmin(distances, axis=1)
    return distances[np.arange(len(source)), indices], indices


def estimate_normals_2d(points: np.ndarray, k: int = 5) -> np.ndarray:
    """Estimate 2-D unit surface normals for a point cloud using local PCA/covariance.

    The normal vector points perpendicular to the local wall surface.
    """
    points = np.asarray(points, dtype=np.float64)
    n_points = len(points)
    normals = np.zeros((n_points, 2), dtype=np.float64)
    if n_points < 3:
        return normals

    k = min(k, n_points - 1)
    if cKDTree is not None:
        _, idx_k = cKDTree(points).query(points, k=k + 1)
        for i in range(n_points):
            neighbors = points[idx_k[i, 1:]]
            centroid = np.mean(neighbors, axis=0)
            cov = (neighbors - centroid).T @ (neighbors - centroid)
            eigvals, eigvecs = np.linalg.eigh(cov)
            normal = eigvecs[:, 0]
            norm_len = np.linalg.norm(normal)
            normals[i] = normal / (norm_len + 1e-12)
    else:
        for i in range(n_points):
            dists = np.linalg.norm(points - points[i], axis=1)
            idx_k = np.argsort(dists)[1:k + 1]
            neighbors = points[idx_k]
            centroid = np.mean(neighbors, axis=0)
            cov = (neighbors - centroid).T @ (neighbors - centroid)
            eigvals, eigvecs = np.linalg.eigh(cov)
            normal = eigvecs[:, 0]
            norm_len = np.linalg.norm(normal)
            normals[i] = normal / (norm_len + 1e-12)

    return normals


def best_fit_transform(source: np.ndarray, target: np.ndarray):
    """Return the rigid 2-D transform that maps *source* onto *target* via SVD."""
    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    transform = np.eye(3, dtype=np.float64)
    transform[:2, :2] = rotation
    transform[:2, 2] = translation
    return transform


def icp_point_to_line(source: np.ndarray, target: np.ndarray, target_normals: Optional[np.ndarray] = None,
                       *, initial_guess: Optional[np.ndarray] = None, max_iterations: int = 25,
                       tolerance: float = 1e-6, max_correspondence_distance: float = 0.35,
                       min_correspondences: int = 20, fixed_rotation: bool = False):
    """Point-to-Line Metric ICP.

    Minimizes orthogonal distance between source points and target surface normals:
      e_i = (R * p_i + t - q_i) . n_i
    With fixed_rotation, R stays at the initial guess and only t is solved (2-DoF).
    """
    source = np.asarray(source, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    if len(source) < min_correspondences or len(target) < min_correspondences:
        return np.eye(3, dtype=np.float64), float("inf"), 0

    if target_normals is None or len(target_normals) != len(target):
        target_normals = estimate_normals_2d(target)

    aligned = source.copy()
    if initial_guess is not None:
        total_transform = initial_guess.copy()
        aligned = (total_transform[:2, :2] @ aligned.T).T + total_transform[:2, 2]
    else:
        total_transform = np.eye(3, dtype=np.float64)

    match_count = 0
    # The target is fixed for the whole call: build its search tree once, not once per iteration.
    tree = cKDTree(target) if cKDTree is not None else None
    nearest = (lambda pts: tree.query(pts)) if tree is not None else (lambda pts: _nearest_neighbours(pts, target))

    for _ in range(max_iterations):
        distances, indices = nearest(aligned)
        valid = distances <= max_correspondence_distance
        match_count = int(np.count_nonzero(valid))
        if match_count < min_correspondences:
            if fixed_rotation:
                # The SVD fallback below solves rotation freely; a caller that holds rotation would silently get a
                # rotated solution and use its translation as if rotation had been held. Report no match instead.
                return np.eye(3, dtype=np.float64), float("inf"), match_count
            # Fall back to SVD point-to-point if too few valid correspondences
            return icp_match(source, target, initial_guess=initial_guess,
                             max_correspondence_distance=max_correspondence_distance,
                             min_correspondences=min_correspondences,
                             mode="point_to_point")

        p = aligned[valid]
        q = target[indices[valid]]
        n = target_normals[indices[valid]]

        # Residual: orthogonal distance to wall normal
        residuals = np.sum((p - q) * n, axis=1)

        # Jacobian: [nx, ny, px*ny - py*nx]
        cross_term = p[:, 0] * n[:, 1] - p[:, 1] * n[:, 0]
        J = n[:, :2] if fixed_rotation else np.column_stack([n[:, 0], n[:, 1], cross_term])

        # Solve normal equations: (J^T * J + lambda * I) * delta = -J^T * r
        H = J.T @ J
        b = -J.T @ residuals
        damping = 1e-4 * np.trace(H) * np.eye(H.shape[0])
        try:
            delta = np.linalg.solve(H + damping, b)
        except np.linalg.LinAlgError:
            break

        dx, dy, dtheta = (delta[0], delta[1], 0.0) if fixed_rotation else delta
        step_c, step_s = math.cos(dtheta), math.sin(dtheta)
        step_R = np.array([[step_c, -step_s], [step_s, step_c]])
        step_t = np.array([dx, dy])

        step_transform = np.eye(3, dtype=np.float64)
        step_transform[:2, :2] = step_R
        step_transform[:2, 2] = step_t

        aligned = (step_R @ aligned.T).T + step_t
        total_transform = step_transform @ total_transform

        if np.linalg.norm(delta) < tolerance:
            break

    distances, indices = nearest(aligned)
    valid = distances <= max_correspondence_distance
    match_count = int(np.count_nonzero(valid))
    if match_count:
        final_residuals = np.sum((aligned[valid] - target[indices[valid]]) * target_normals[indices[valid]], axis=1)
        rmse = float(np.sqrt(np.mean(final_residuals ** 2)))
    else:
        rmse = float("inf")

    return total_transform, rmse, match_count


def icp_match(source: np.ndarray, target: np.ndarray, *, initial_guess: Optional[np.ndarray] = None,
              max_iterations: int = 30, tolerance: float = 1e-4, max_correspondence_distance: float = 0.35,
              min_correspondences: int = 20, mode: str = "point_to_line"):
    """Match 2D scan to previous scan using Point-to-Line ICP (default) or Point-to-Point ICP."""
    if mode == "point_to_line":
        return icp_point_to_line(
            source, target,
            initial_guess=initial_guess,
            max_iterations=max_iterations,
            tolerance=tolerance,
            max_correspondence_distance=max_correspondence_distance,
            min_correspondences=min_correspondences
        )

    # Point-to-Point SVD implementation
    source = np.asarray(source, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    if len(source) < min_correspondences or len(target) < min_correspondences:
        return np.eye(3, dtype=np.float64), float("inf"), 0

    aligned = source.copy()
    if initial_guess is not None:
        total_transform = initial_guess.copy()
        aligned = (total_transform[:2, :2] @ aligned.T).T + total_transform[:2, 2]
    else:
        total_transform = np.eye(3, dtype=np.float64)

    previous_rmse = float("inf")
    for _ in range(max_iterations):
        distances, indices = _nearest_neighbours(aligned, target)
        valid = distances <= max_correspondence_distance
        if int(np.count_nonzero(valid)) < min_correspondences:
            return np.eye(3, dtype=np.float64), float("inf"), 0

        step_transform = best_fit_transform(aligned[valid], target[indices[valid]])
        aligned = (step_transform[:2, :2] @ aligned.T).T + step_transform[:2, 2]
        total_transform = step_transform @ total_transform
        rmse = float(np.sqrt(np.mean(distances[valid] ** 2)))
        if abs(previous_rmse - rmse) < tolerance:
            break
        previous_rmse = rmse

    distances, _ = _nearest_neighbours(aligned, target)
    valid = distances <= max_correspondence_distance
    match_count = int(np.count_nonzero(valid))
    rmse = float(np.sqrt(np.mean(distances[valid] ** 2))) if match_count else float("inf")
    return total_transform, rmse, match_count


def project_out_degenerate(correction: np.ndarray, aligned: np.ndarray, target: np.ndarray,
                           target_normals: np.ndarray, max_dist: float = 0.35, min_ratio: float = 0.15) -> np.ndarray:
    """Keep a 2-D translation correction only along directions the matched wall normals constrain.

    In an open area or a straight corridor the normals point mostly one way, so ICP cannot observe motion
    along the other axis and its estimate there is noise; that component is dropped (odometry keeps it).
    """
    distances, indices = _nearest_neighbours(aligned, target)
    n = target_normals[indices[distances <= max_dist]]
    if len(n) < 3:
        return np.zeros(2)
    eigvals, eigvecs = np.linalg.eigh(n.T @ n)
    kept = np.zeros(2)
    for value, vec in zip(eigvals, eigvecs.T):
        if value >= min_ratio * eigvals[-1]:
            kept += float(vec @ correction) * vec
    return kept


def dominant_wall_angle(normals: np.ndarray, min_points: int = 40, min_concentration: float = 0.6):
    """Dominant wall-normal direction of a scan, folded into [-45, 45) deg; None if no clear rectilinear structure."""
    if len(normals) < min_points:
        return None
    ang = 4.0 * np.arctan2(normals[:, 1], normals[:, 0])
    c, s = float(np.mean(np.cos(ang))), float(np.mean(np.sin(ang)))
    if math.hypot(c, s) < min_concentration:
        return None
    return math.atan2(s, c) / 4.0


def downsample_scan(points: np.ndarray, *, voxel_size: float = 0.05, max_points: int = 900) -> np.ndarray:
    """Voxel-downsample 2-D points to make ICP stable and bounded in cost."""
    points = np.asarray(points, dtype=np.float64)
    if len(points) == 0:
        return np.empty((0, 2), dtype=np.float64)
    keys = np.floor(points / voxel_size).astype(np.int32)
    _, first_indices = np.unique(keys, axis=0, return_index=True)
    reduced = points[np.sort(first_indices)]
    if len(reduced) > max_points:
        reduced = reduced[np.linspace(0, len(reduced) - 1, max_points, dtype=np.int32)]
    return reduced


@dataclass
class Keyframe:
    keyframe_id: int
    timestamp: float
    x: float
    y: float
    yaw: float
    scan_points: np.ndarray
    normals: np.ndarray
    travel: float = 0.0  # metres walked from the start of the run when this keyframe was taken
    visual: Any = None   # ORB features of the camera view at this keyframe (core.loop_verify), or None


class KeyframeLoopManager:
    """Manages submap keyframes and detects loop closure constraints."""

    def __init__(self, keyframe_dist: float = 0.5, keyframe_rot_deg: float = 25.0,
                 loop_search_radius: float = 2.5, min_loop_time_diff: float = 12.0,
                 max_loop_correction: float = 0.10, loop_max_rmse: float = 0.03, loop_min_overlap: float = 0.6,
                 loop_gate_per_m: float = 0.03, max_loop_correction_cap: float = 0.50, max_loop_yaw_deg: float = 5.0,
                 visual_min_inliers: int = 0, visual_min_age_m: float = 10.0,
                 degeneracy_ratio: float = 0.0, confirm_above_m: float = 0.0, confirm_window_s: float = 6.0,
                 confirm_tol_m: float = 0.12, confirm_other_kf: bool = True, map_consistency: bool = False,
                 consistency_radius: float = 3.0, consistency_tol: float = 0.06, robust_pgo: bool = True,
                 pgo_odom_sigma0: float = 0.01, pgo_odom_sigma_per_m: float = 0.01, pgo_closure_sigma: float = 0.05,
                 pgo_dcs_phi: float = 1.0, pgo_iters: int = 8):
        # A closure can only remove drift that can have built up on the path walked between the matched keyframe and
        # now: largest accepted correction = max_loop_correction + loop_gate_per_m * that path length (capped).
        # A fixed gate both rejects the closures that would repair a large drift and accepts impossible ones (a
        # 0.8 m jump against a keyframe 12 s old). Defaults chosen by replaying two recorded runs (FIXES.md F36);
        # the heading limit matches the gyro-led heading error (under 1 deg) instead of 20 deg.
        self.max_loop_correction = max_loop_correction
        self.loop_gate_per_m = loop_gate_per_m
        # 0.70 m (was 1.5): wrong closures of 0.70, 0.87 and 0.87 m ruined runs 12, 13 and 17; the largest closure that was
        # right in any recording is 0.65 m. Replay of 5 recordings: never worse, run 12 34.6 -> 22.8 cm.
        self.max_loop_correction_cap = max_loop_correction_cap
        self.max_loop_yaw = math.radians(max_loop_yaw_deg)
        self.travel = 0.0  # metres walked so far (estimated)
        # Camera check (core.loop_verify): a closure the scan accepts is trusted only when at least this many ORB
        # features of the current view agree with the matched keyframe's view. 0 = off (scan only; recordings
        # without images replay as before). visual_log keeps every check for offline study.
        self.visual_min_inliers = visual_min_inliers
        # Only keyframes older than this many metres of walking are checked: against a recent keyframe the distance
        # gate is already tight and its closures help (run 13 audit: 34 closures, +18 cm net), while against old
        # ones (loose gate) the scan alone accepted a 70 cm wrong jump with 0 agreeing features (9 closures, -52 cm).
        self.visual_min_age_m = visual_min_age_m
        # A scan of long straight walls constrains position only across them: along the wall the match is free to
        # slide, and a closure there is arbitrary. When the weakest direction of the matched geometry is under this
        # fraction of the strongest, the correction along it is dropped (0 = off).
        self.degeneracy_ratio = degeneracy_ratio
        # A large correction is held until a second match (another keyframe if confirm_other_kf) within
        # confirm_window_s agrees within confirm_tol_m. Single wrong 59-87 cm closures broke runs 12, 13, 17, 18;
        # a real drift is seen again by the next match. 0 = off.
        self.confirm_above_m = confirm_above_m
        self.confirm_window_s = confirm_window_s
        self.confirm_tol_m = confirm_tol_m
        self.confirm_other_kf = confirm_other_kf
        self._pending = None  # (time, dx, dy, keyframe_id)
        # A closure must not make the current scan fit the surrounding old keyframes worse. Audit of 799 closures
        # (runs 19, 24, 29, 30, 31): genuine ones raise the fit (0.47 -> 0.95); wrong ones start from a scan that
        # already fits (0.94-1.00) and leave it equal or worse (the 49 cm jump of run 31: 1.00 -> 0.95). Refusing
        # those kept 689 closures (+718 cm) and refused 110 (-368 cm).
        self.map_consistency = map_consistency
        self.consistency_radius = consistency_radius
        self.consistency_tol = consistency_tol
        # Robust pose graph (Suenderhauf & Protzel 2012 switchable constraints; Agarwal et al. 2013 dynamic covariance
        # scaling). Every closure stays a soft link between keyframes; the graph (odometry chain + all closures) is
        # re-solved on each new closure and links that disagree with the rest are scaled down, so a wrong closure can
        # be undone after the fact instead of being applied once and kept forever. Heading is held by gyro and the
        # Manhattan prior, so the graph is linear in x, y.
        self.robust_pgo = robust_pgo
        self.pgo_odom_sigma0, self.pgo_odom_sigma_per_m = pgo_odom_sigma0, pgo_odom_sigma_per_m
        self.pgo_closure_sigma, self.pgo_dcs_phi, self.pgo_iters = pgo_closure_sigma, pgo_dcs_phi, pgo_iters
        self.raw_xy: List[Tuple[float, float]] = []      # keyframe positions with all past corrections removed
        self.corr_offset = np.zeros(2)                    # sum of corrections applied to the live pose
        self.pg_edges: List[Tuple[int, int, float, float]] = []  # (k, L, mx, my): x_L - x_k = (mx, my)
        self.pg_scale: List[float] = []                   # last DCS scale per closure edge (diagnostics)
        self.current_thumb = None
        self.visual_log: List[Dict[str, Any]] = []
        # Closures correct position only; heading stays with the gyro and the Manhattan prior (mean error under
        # 1 deg). Live run 3: eleven same-sign closure yaw corrections of 1.4 to 4.7 deg in 115 s added 31 deg,
        # each one rotating the submap the next scan locks onto.
        self.loop_fix_yaw = True
        self.loop_max_rmse = loop_max_rmse
        self.loop_min_overlap = loop_min_overlap
        self.keyframe_dist = keyframe_dist
        self.keyframe_rot = math.radians(keyframe_rot_deg)
        self.loop_search_radius = loop_search_radius
        self.min_loop_time_diff = min_loop_time_diff
        self.keyframes: List[Keyframe] = []
        self.last_kf_pose = None
        self.loop_closures: List[Dict[str, Any]] = []

    def should_add_keyframe(self, x: float, y: float, yaw: float) -> bool:
        if not self.keyframes or self.last_kf_pose is None:
            return True
        dist = math.hypot(x - self.last_kf_pose[0], y - self.last_kf_pose[1])
        drot = abs(wrap_angle(yaw - self.last_kf_pose[2]))
        return dist >= self.keyframe_dist or drot >= self.keyframe_rot

    def add_keyframe(self, timestamp: float, x: float, y: float, yaw: float, scan: np.ndarray) -> Keyframe:
        normals = estimate_normals_2d(scan)
        kf = Keyframe(
            keyframe_id=len(self.keyframes) + 1,
            timestamp=timestamp,
            x=x, y=y, yaw=yaw,
            scan_points=scan.copy(),
            normals=normals,
            travel=self.travel
        )
        if self.visual_min_inliers > 0 and self.current_thumb is not None:
            kf.visual = loop_verify.describe(self.current_thumb)
        self.keyframes.append(kf)
        self.raw_xy.append((x - self.corr_offset[0], y - self.corr_offset[1]))
        self.last_kf_pose = (x, y, yaw)
        return kf

    def detect_loop_closure(self, current_time: float, current_x: float, current_y: float,
                            current_yaw: float, current_scan: np.ndarray) -> Optional[Tuple[Keyframe, float, float, float]]:
        """Search past keyframes for spatial loop closure."""
        if len(self.keyframes) < 3:
            return None

        candidates = []
        for kf in self.keyframes[:-2]:
            if (current_time - kf.timestamp) >= self.min_loop_time_diff:
                dist = math.hypot(current_x - kf.x, current_y - kf.y)
                if dist <= self.loop_search_radius:
                    candidates.append((kf, dist))

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[1])
        best_kf, _ = candidates[0]

        # ICP maps current base-frame points into the keyframe's base frame: T = T_kf^-1 * T_cur.
        rel_yaw = wrap_angle(current_yaw - best_kf.yaw)
        ck, sk = math.cos(best_kf.yaw), math.sin(best_kf.yaw)
        ox, oy = current_x - best_kf.x, current_y - best_kf.y
        guess_T = np.eye(3, dtype=np.float64)
        guess_T[0, 0], guess_T[0, 1] = math.cos(rel_yaw), -math.sin(rel_yaw)
        guess_T[1, 0], guess_T[1, 1] = math.sin(rel_yaw), math.cos(rel_yaw)
        guess_T[0, 2] = ck * ox + sk * oy
        guess_T[1, 2] = -sk * ox + ck * oy

        transform, rmse, matches = icp_point_to_line(
            current_scan, best_kf.scan_points, best_kf.normals,
            initial_guess=guess_T,
            max_correspondence_distance=0.40,
            min_correspondences=25,
            fixed_rotation=self.loop_fix_yaw
        )

        # Narrow FOV in repetitive rooms makes false matches cheap: demand a tight fit over most of the scan.
        if matches >= max(40, int(self.loop_min_overlap * len(current_scan))) and rmse <= self.loop_max_rmse:
            tx, ty = transform[0, 2], transform[1, 2]
            corrected_x = best_kf.x + ck * tx - sk * ty
            corrected_y = best_kf.y + sk * tx + ck * ty
            corrected_yaw = wrap_angle(best_kf.yaw + math.atan2(transform[1, 0], transform[0, 0]))
            err_dx = corrected_x - current_x
            err_dy = corrected_y - current_y
            err_dyaw = wrap_angle(corrected_yaw - current_yaw)
            if self.degeneracy_ratio > 0.0 and len(best_kf.normals) >= 3:
                nx = ck * best_kf.normals[:, 0] - sk * best_kf.normals[:, 1]   # keyframe normals in the world frame
                ny = sk * best_kf.normals[:, 0] + ck * best_kf.normals[:, 1]
                w, v = np.linalg.eigh(np.array([[nx @ nx, nx @ ny], [nx @ ny, ny @ ny]]))
                if w[1] > 1e-9 and w[0] / w[1] < self.degeneracy_ratio:
                    weak = v[:, 0]
                    along = weak[0] * err_dx + weak[1] * err_dy
                    err_dx, err_dy = err_dx - along * weak[0], err_dy - along * weak[1]
            gate = min(self.max_loop_correction_cap,
                       self.max_loop_correction + self.loop_gate_per_m * (self.travel - best_kf.travel))
            if math.hypot(err_dx, err_dy) > gate or abs(err_dyaw) > self.max_loop_yaw:
                return None

            if self.visual_min_inliers > 0 and self.travel - best_kf.travel > self.visual_min_age_m:
                cur = loop_verify.describe(self.current_thumb) if self.current_thumb is not None else None
                inl = loop_verify.count_inliers(cur, best_kf.visual)
                self.visual_log.append({"t": current_time, "keyframe_id": best_kf.keyframe_id, "inliers": inl,
                                        "correction": (err_dx, err_dy), "accepted": inl >= self.visual_min_inliers})
                if inl < self.visual_min_inliers:
                    return None

            if self.map_consistency and cKDTree is not None:
                cx, cy = current_x + err_dx, current_y + err_dy
                near = [k for k in self.keyframes[:-2] if (current_time - k.timestamp) >= self.min_loop_time_diff
                        and math.hypot(k.x - cx, k.y - cy) <= self.consistency_radius]
                if near:
                    def _world(pts, x, y, yaw):
                        c, s_ = math.cos(yaw), math.sin(yaw)
                        return pts @ np.array([[c, s_], [-s_, c]]) + (x, y)
                    tree = cKDTree(np.vstack([_world(k.scan_points, k.x, k.y, k.yaw) for k in near]))
                    def _fit(x, y, yaw):
                        d, _ = tree.query(_world(current_scan, x, y, yaw), distance_upper_bound=self.consistency_tol)
                        return float(np.isfinite(d).mean())
                    if _fit(cx, cy, current_yaw + err_dyaw) < _fit(current_x, current_y, current_yaw):
                        return None

            if self.confirm_above_m > 0.0 and math.hypot(err_dx, err_dy) > self.confirm_above_m:
                p = self._pending
                ok = (p is not None and current_time - p[0] <= self.confirm_window_s
                      and math.hypot(err_dx - p[1], err_dy - p[2]) <= self.confirm_tol_m
                      and (not self.confirm_other_kf or p[3] != best_kf.keyframe_id))
                if not ok:
                    self._pending = (current_time, err_dx, err_dy, best_kf.keyframe_id)
                    return None
                self._pending = None

            closure_info = {
                "keyframe_id": best_kf.keyframe_id,
                "timestamp": current_time,
                "rmse": rmse,
                "matches": matches,
                "correction": (err_dx, err_dy, err_dyaw)
            }
            self.loop_closures.append(closure_info)
            return best_kf, err_dx, err_dy, err_dyaw

        return None

    def robust_pgo_closure(self, matched_kf: Keyframe, err_dx: float, err_dy: float,
                           cur_x: float, cur_y: float) -> Tuple[float, float]:
        """Add a closure as a soft link, re-solve the graph robustly, move the keyframes. Returns the shift to apply to
        the live pose (that of the newest keyframe)."""
        from scipy.sparse import coo_matrix
        from scipy.sparse.linalg import spsolve
        n = len(self.keyframes)
        k = next(i for i, kf in enumerate(self.keyframes) if kf.keyframe_id == matched_kf.keyframe_id)
        L = n - 1
        last = self.keyframes[L]
        mx = (cur_x + err_dx - matched_kf.x) - (cur_x - last.x)
        my = (cur_y + err_dy - matched_kf.y) - (cur_y - last.y)
        if k == L:
            return err_dx, err_dy
        self.pg_edges.append((k, L, mx, my))
        raw = np.asarray(self.raw_xy)
        d = np.diff(raw, axis=0)                                   # odometry edges i-1 -> i
        w_o = 1.0 / (self.pgo_odom_sigma0 + self.pgo_odom_sigma_per_m * np.hypot(d[:, 0], d[:, 1])) ** 2
        E = np.asarray([(a, b) for a, b, _, _ in self.pg_edges], dtype=np.int64)
        M = np.asarray([(u, v) for _, _, u, v in self.pg_edges])
        x = np.array([[kf.x, kf.y] for kf in self.keyframes])     # warm start: current keyframe positions
        w_c0 = 1.0 / self.pgo_closure_sigma ** 2
        idx = np.arange(1, n)
        rows = np.concatenate([np.arange(n - 1), np.arange(n - 1), [n - 1],
                               n + np.arange(len(E)), n + np.arange(len(E))])
        cols = np.concatenate([idx, idx - 1, [0], E[:, 1], E[:, 0]])
        vals = np.concatenate([np.ones(n - 1), -np.ones(n - 1), [1.0], np.ones(len(E)), -np.ones(len(E))])
        A = coo_matrix((vals, (rows, cols)), shape=(n + len(E), n)).tocsr()
        b = np.vstack([d, [[self.keyframes[0].x, self.keyframes[0].y]], M])
        scale = np.ones(len(E))
        for _ in range(self.pgo_iters):
            r = (x[E[:, 1]] - x[E[:, 0]]) - M
            chi2 = (r[:, 0] ** 2 + r[:, 1] ** 2) * w_c0
            scale = np.minimum(1.0, 2.0 * self.pgo_dcs_phi / (self.pgo_dcs_phi + chi2))
            W = np.concatenate([w_o, [1e8], w_c0 * scale ** 2])
            AtW = A.T.multiply(W).tocsr()
            H = (AtW @ A).tocsc()
            x = np.column_stack([spsolve(H, AtW @ b[:, 0]), spsolve(H, AtW @ b[:, 1])])
        self.pg_scale = scale.tolist()
        shift = (x[L, 0] - last.x, x[L, 1] - last.y)
        for i, kf in enumerate(self.keyframes):
            kf.x, kf.y = float(x[i, 0]), float(x[i, 1])
        self.last_kf_pose = (last.x, last.y, last.yaw)
        self.corr_offset += shift
        return shift

    def optimize_pose_graph(self, matched_kf: Keyframe, err_dx: float, err_dy: float, err_dyaw: float) -> int:
        """Spread the loop-closure correction linearly along the keyframe chain after the anchor."""
        # ponytail: harmonic chain PGO, upgrade to sparse Gauss-Newton if multi-loop cross-links overlap
        try:
            anchor_idx = next(i for i, kf in enumerate(self.keyframes) if kf.keyframe_id == matched_kf.keyframe_id)
        except StopIteration:
            return 0
        span = len(self.keyframes) - 1 - anchor_idx
        if span <= 0:
            return 0
        for i in range(anchor_idx + 1, len(self.keyframes)):
            alpha = (i - anchor_idx) / float(span)
            kf = self.keyframes[i]
            kf.x += alpha * err_dx
            kf.y += alpha * err_dy
            kf.yaw = wrap_angle(kf.yaw + alpha * err_dyaw)
        last_kf = self.keyframes[-1]
        self.last_kf_pose = (last_kf.x, last_kf.y, last_kf.yaw)
        return span


@dataclass
class PoseEstimate:
    x: float
    y: float
    yaw: float
    rmse: float = float("inf")
    correspondences: int = 0
    accepted: bool = False


class ICPPoseEstimator:
    """Incrementally estimate base-frame pose using Point-to-Line Metric ICP with loop closure support."""

    def __init__(self, x: float, y: float, yaw: float, *, max_step_translation: float = 0.80,
                 max_step_rotation: float = math.radians(120.0), max_rmse: float = 0.05,
                 use_point_to_line: bool = True, max_trans_disagreement: float = 0.01,
                 trans_disagreement_ratio: float = 1.0, degeneracy_filter: bool = True,
                 max_yaw_disagreement: float = math.radians(3.0), icp_yaw_weight: float = 0.1,
                 manhattan_gain: float = 0.1):
        self.pose = PoseEstimate(x, y, yaw)
        self.previous_scan = None
        self.previous_normals = None
        self.max_step_translation = max_step_translation
        self.max_step_rotation = max_step_rotation
        self.max_rmse = max_rmse
        self.max_trans_disagreement = max_trans_disagreement
        self.trans_disagreement_ratio = trans_disagreement_ratio
        self.degeneracy_filter = degeneracy_filter
        self.max_yaw_disagreement = max_yaw_disagreement
        self.icp_yaw_weight = icp_yaw_weight
        self.manhattan_gain = manhattan_gain
        self.max_manhattan_error = math.radians(15.0)
        # No leg odometry and less turn than this per update for standing_hold_updates in a row: the robot stands
        # (standing in run 20261229_195124: about 0.005 deg; 60 deg scene 1 turns in place: over 0.1 deg in 99 %).
        # The 1 s wait leaves short stops (first steps of a run, gait pauses) to ICP.
        self.standing_max_turn = math.radians(0.05)
        self.standing_hold_updates = 20
        self.standing_updates = 0
        self.use_point_to_line = use_point_to_line
        self.loop_manager = KeyframeLoopManager()
        # Scan-to-submap: match against the last N keyframes placed in the map instead of only the previous scan.
        # Several views give a 60 deg camera the wall structure one view lacks, and error stops compounding scan
        # by scan while the robot is inside the submap. 0 = scan-to-scan.
        self.submap_keyframes = 8

    def _submap_in_frame(self, x: float, y: float, yaw: float):
        """Recent keyframe scans (and their normals) expressed in the robot frame at pose (x, y, yaw)."""
        c, s = math.cos(yaw), math.sin(yaw)
        pts, nrm = [], []
        for kf in self.loop_manager.keyframes[-self.submap_keyframes:]:
            r = kf.yaw - yaw
            R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
            ox, oy = kf.x - x, kf.y - y
            off = np.array([c * ox + s * oy, -s * ox + c * oy])
            pts.append(kf.scan_points @ R.T + off)
            nrm.append(kf.normals @ R.T)
        return np.vstack(pts), np.vstack(nrm)

    def update(self, local_scan: np.ndarray, odom_dx: float = 0.0, odom_dy: float = 0.0,
               odom_dyaw: float = 0.0, timestamp: float = 0.0) -> PoseEstimate:
        """Incorporate one base-frame scan and return the current pose estimate."""
        still = odom_dx == 0.0 and odom_dy == 0.0 and abs(odom_dyaw) < self.standing_max_turn
        self.standing_updates = self.standing_updates + 1 if still else 0
        scan = downsample_scan(local_scan)
        if len(scan) < 20:
            self.loop_manager.travel += math.hypot(odom_dx, odom_dy)
            self.pose.x += odom_dx
            self.pose.y += odom_dy
            self.pose.yaw = wrap_angle(self.pose.yaw + odom_dyaw)
            return self.pose

        if self.previous_scan is None:
            self.previous_scan = scan
            self.previous_normals = estimate_normals_2d(scan)
            self.pose.x += odom_dx
            self.pose.y += odom_dy
            self.pose.yaw = wrap_angle(self.pose.yaw + odom_dyaw)
            self.loop_manager.add_keyframe(timestamp, self.pose.x, self.pose.y, self.pose.yaw, scan)
            return self.pose

        dx_local = odom_dx * math.cos(-self.pose.yaw) - odom_dy * math.sin(-self.pose.yaw)
        dy_local = odom_dx * math.sin(-self.pose.yaw) + odom_dy * math.cos(-self.pose.yaw)

        initial_guess = np.eye(3, dtype=np.float64)
        initial_guess[0, 0] = math.cos(odom_dyaw)
        initial_guess[0, 1] = -math.sin(odom_dyaw)
        initial_guess[1, 0] = math.sin(odom_dyaw)
        initial_guess[1, 1] = math.cos(odom_dyaw)
        initial_guess[0, 2] = dx_local
        initial_guess[1, 2] = dy_local

        target, target_normals = self.previous_scan, self.previous_normals
        submap = self.submap_keyframes > 0 and len(self.loop_manager.keyframes) >= 2
        if submap:
            target, target_normals = self._submap_in_frame(self.pose.x, self.pose.y, self.pose.yaw)

        if self.use_point_to_line:
            transform, rmse, correspondences = icp_point_to_line(
                scan, target, target_normals, initial_guess=initial_guess
            )
        else:
            transform, rmse, correspondences = icp_match(
                scan, target, initial_guess=initial_guess, mode="point_to_point"
            )

        dx, dy = transform[:2, 2]
        dyaw = math.atan2(transform[1, 0], transform[0, 0])

        full_icp_ok = (
            correspondences >= 20
            and np.isfinite(rmse)
            and rmse <= self.max_rmse
            and math.hypot(dx, dy) <= self.max_step_translation
            and abs(dyaw) <= self.max_step_rotation
        )

        has_odom = (abs(odom_dx) > 1e-6 or abs(odom_dy) > 1e-6 or abs(odom_dyaw) > 1e-6)
        valid = full_icp_ok
        if has_odom:
            # Gyro carries yaw. The 3-DoF ICP yaw only bleeds out gyro bias while the body is not turning
            # fast: with a narrow-FOV camera, rotation and sideways slide are near-degenerate.
            yaw_gap = wrap_angle(dyaw - odom_dyaw)
            slow_turn = abs(odom_dyaw) < math.radians(1.0)
            w = self.icp_yaw_weight if (full_icp_ok and slow_turn and abs(yaw_gap) <= self.max_yaw_disagreement) else 0.0
            dyaw = wrap_angle(odom_dyaw + w * yaw_gap)
            # Translation from ICP with rotation held at the fused yaw; odometry only seeds and gates it.
            valid = False
            if self.use_point_to_line:
                guess = np.array([[math.cos(dyaw), -math.sin(dyaw), dx_local],
                                  [math.sin(dyaw), math.cos(dyaw), dy_local],
                                  [0.0, 0.0, 1.0]])
                t_fixed, rmse_fixed, corr_fixed = icp_point_to_line(
                    scan, target, target_normals, initial_guess=guess, fixed_rotation=True)
                tx, ty = t_fixed[0, 2], t_fixed[1, 2]
                gate = self.max_trans_disagreement + self.trans_disagreement_ratio * math.hypot(dx_local, dy_local)
                if (corr_fixed >= 20 and np.isfinite(rmse_fixed) and rmse_fixed <= self.max_rmse
                        and math.hypot(tx - dx_local, ty - dy_local) <= gate):
                    aligned = (t_fixed[:2, :2] @ scan.T).T + t_fixed[:2, 2]
                    kept = np.array([tx - dx_local, ty - dy_local])
                    if self.degeneracy_filter:
                        kept = project_out_degenerate(kept, aligned, target, target_normals)
                    dx, dy = dx_local + kept[0], dy_local + kept[1]
                    rmse, correspondences, valid = rmse_fixed, corr_fixed, True

        if valid and not submap and self.standing_updates >= self.standing_hold_updates:
            # Standing, scan-to-scan: each accepted step moves the reference, so the gyro-bias rotation that
            # fixed-rotation ICP turns into translation adds up (31 cm in 400 s, 90 deg run 20261229_195124).
            # Position is held; heading still follows ICP and the wall prior. Against a submap, standing ICP is kept:
            # it lowered the error (scene 2 run 115832: 26.5 -> 21.9 cm in 57 s); a hold there made that run
            # 14.6 -> 29.2 cm.
            dx = dy = 0.0
        self.loop_manager.travel += math.hypot(dx, dy) if valid else math.hypot(odom_dx, odom_dy)
        if valid:
            self.pose.x += dx * math.cos(self.pose.yaw) - dy * math.sin(self.pose.yaw)
            self.pose.y += dx * math.sin(self.pose.yaw) + dy * math.cos(self.pose.yaw)
            self.pose.yaw = wrap_angle(self.pose.yaw + dyaw)
            self.previous_scan = scan
            self.previous_normals = estimate_normals_2d(scan)
            self.pose.rmse = rmse
            self.pose.correspondences = correspondences
            self.pose.accepted = True

            # Manhattan-world heading prior: indoor walls meet at right angles, so the dominant wall direction
            # in world frame should be a multiple of 90 deg; nudge heading toward it to cancel gyro drift.
            # Only on steps where ICP matched, i.e. the scan shows real wall structure.
            if self.manhattan_gain > 0.0:
                phi = dominant_wall_angle(self.previous_normals)
                if phi is not None:
                    err = (self.pose.yaw + phi + math.pi / 4) % (math.pi / 2) - math.pi / 4
                    if abs(err) <= self.max_manhattan_error:
                        self.pose.yaw = wrap_angle(self.pose.yaw - self.manhattan_gain * err)

            # Keyframing & Loop Closure
            if self.loop_manager.should_add_keyframe(self.pose.x, self.pose.y, self.pose.yaw):
                self.loop_manager.add_keyframe(timestamp, self.pose.x, self.pose.y, self.pose.yaw, scan)

            # Check loop closure & run Pose Graph Optimization
            closure = self.loop_manager.detect_loop_closure(timestamp, self.pose.x, self.pose.y, self.pose.yaw, scan)
            if closure:
                matched_kf, err_dx, err_dy, err_dyaw = closure
                matched_kf.timestamp = timestamp
                if self.loop_manager.robust_pgo:
                    sx, sy = self.loop_manager.robust_pgo_closure(matched_kf, err_dx, err_dy, self.pose.x, self.pose.y)
                    self.pose.x += sx
                    self.pose.y += sy
                else:
                    self.loop_manager.optimize_pose_graph(matched_kf, err_dx, err_dy, err_dyaw)
                    self.pose.x += err_dx
                    self.pose.y += err_dy
                    self.loop_manager.corr_offset += (err_dx, err_dy)
                self.pose.yaw = wrap_angle(self.pose.yaw + err_dyaw)
        else:
            self.pose.x += odom_dx
            self.pose.y += odom_dy
            self.pose.yaw = wrap_angle(self.pose.yaw + odom_dyaw)
            self.previous_scan = scan
            self.previous_normals = estimate_normals_2d(scan)
            if self.submap_keyframes > 0 and self.loop_manager.should_add_keyframe(self.pose.x, self.pose.y, self.pose.yaw):
                # The submap must follow the robot through rejected steps too, or it freezes behind it and no
                # later scan can match it.
                self.loop_manager.add_keyframe(timestamp, self.pose.x, self.pose.y, self.pose.yaw, scan)
            self.pose.rmse = float("inf")
            self.pose.correspondences = correspondences
            self.pose.accepted = False

        return self.pose


def world_to_base_points(points_world: np.ndarray, *args) -> np.ndarray:
    """Express world points in the robot-base frame.

    Supports either:
    1) world_to_base_points(points, base_matrix_12_or_16)
    2) world_to_base_points(points, robot_x, robot_y, robot_yaw)
    """
    points = np.asarray(points_world, dtype=np.float64)
    if len(points) == 0:
        return np.empty((0, 2), dtype=np.float64)

    if len(args) == 1:
        matrix = np.asarray(args[0], dtype=np.float64)
        rotation = np.array([matrix[0:3], matrix[4:7], matrix[8:11]])
        translation = np.array([matrix[3], matrix[7], matrix[11]])
        return (rotation.T @ (points - translation).T).T[:, :2]
    elif len(args) == 3:
        rx, ry, ryaw = args
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        shifted = points[:, :2] - [rx, ry]
        bx = c * shifted[:, 0] - s * shifted[:, 1]
        by = s * shifted[:, 0] + c * shifted[:, 1]
        return np.column_stack([bx, by])
    else:
        raise ValueError("world_to_base_points requires (points, matrix) or (points, x, y, yaw)")
