"""Depth camera -> low obstacles the 2D lidar cannot see (LIMO Pro: Orbbec Dabai on the front, lidar on top).

The lidar measures one horizontal plane at its own height; a chair seat edge, a low box or a table crossbar below or
above that plane is invisible to it. The depth image sees everything in front of the robot between the floor and the
robot's height. This module turns it into 2D obstacle points (robot frame, x forward, y left) and keeps them in a
camera layer of the occupancy grid that lidar rays cannot erase (a lidar ray passes over a low obstacle and would mark
its cells free); only the camera itself clears them, when it sees floor there.

Camera pose is not assumed: at start (robot still) the floor plane is fitted in the depth image, which gives the
camera's height and tilt. If the fit fails the profile's camera_height_m / camera_pitch_deg are used and the run says so.
Pure NumPy; no ROS here.
"""
import math

import numpy as np


class DepthObstacles:
    def __init__(self, cam_x=0.10, cam_y=0.0, height_m=0.15, pitch_deg=0.0, min_h=0.04, max_h=0.40,
                 min_range=0.25, max_range=2.5, stride=6, slope_slack=0.0, cam_yaw=0.0):
        self.cam_yaw = cam_yaw                  # direction the camera looks in, rad to the left of straight ahead
        self.cam_x, self.cam_y = cam_x, cam_y   # camera position on the robot (m, robot frame); profile values
        self.min_h, self.max_h = min_h, max_h   # obstacle band above the floor (robot is about 0.25 m tall)
        self.min_range, self.max_range = min_range, max_range
        self.stride = stride                    # use every stride-th pixel (640x400 -> ~7000 points)
        self.slope_slack = slope_slack
        self.K = None                           # fx, fy, cx, cy from camera_info
        self.calibrated = False
        self.mount_h, self.mount_pitch = float(height_m), float(pitch_deg)   # how the camera is bolted on (profile)
        self.rejected = None                    # last floor fit rejected as impossible for that mounting
        self.set_floor_from_pose(height_m, pitch_deg)

    def set_floor_from_pose(self, height_m, pitch_deg):
        """Floor plane n.p + d = 0 in the camera optical frame (x right, y down, z forward); n points up."""
        th = math.radians(pitch_deg)   # positive = camera looks down
        self.n = np.array([0.0, -math.cos(th), -math.sin(th)])
        self.d = float(height_m)
        self._axes()

    def _axes(self):
        f = np.array([0.0, 0.0, 1.0]) - self.n[2] * self.n   # optical axis projected on the floor = robot forward
        self.fwd = f / np.linalg.norm(f)
        self.left = np.cross(self.n, self.fwd)

    @property
    def height_m(self):
        return self.d

    @property
    def pitch_deg(self):
        return math.degrees(math.asin(max(-1.0, min(1.0, -self.n[2]))))

    def set_intrinsics(self, k):
        """k: the 9 values of sensor_msgs/CameraInfo.k (row-major 3x3)."""
        if k[0] > 0 and k[4] > 0:
            self.K = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def cloud(self, depth_m):
        """Depth image (metres, 0 = no data) -> (N, 3) points in the camera optical frame, every stride-th pixel."""
        fx, fy, cx, cy = self.K
        s = self.stride
        z = depth_m[::s, ::s]
        v, u = np.mgrid[0:depth_m.shape[0]:s, 0:depth_m.shape[1]:s]
        ok = np.isfinite(z) & (z >= self.min_range) & (z <= self.max_range)
        # Flying pixels: at the edge of a thing the camera reports points between it and the background. They agree with
        # neither neighbour (2 pixels to the left and right). At a door post they drew an obstacle into the free doorway.
        c = np.arange(0, depth_m.shape[1], s)
        a, b = depth_m[::s, np.maximum(c - 2, 0)], depth_m[::s, np.minimum(c + 2, depth_m.shape[1] - 1)]
        with np.errstate(invalid="ignore"):
            ok &= np.minimum(np.abs(z - a), np.abs(z - b)) <= 0.05 * z
        z, u, v = z[ok], u[ok], v[ok]
        return np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z])

    def heights(self, p):
        return p @ self.n + self.d

    def fit_floor(self, depth_m, band=0.12, max_tilt_change_deg=20.0, max_height_err=0.03, max_pitch_err=5.0,
                  max_rms=0.005):
        """Fit the floor plane near the current estimate. Returns a dict (height, pitch, inliers, rms) or None.
        The camera is bolted on, so a fit more than max_height_err / max_pitch_err from the profile's mounting, or with
        residual RMS > max_rms, is rejected (kept in self.rejected) and the mounting values stay. 23 robot runs, 16-21
        Dec 2026: every fit with rms <= 4 mm gave 0.176-0.183 m and -1.4..-2.1 deg; fits with rms 9-11 mm drifted up to
        0.246 m / +4.7 deg (glossy tiles against the window: floor beyond 0.7 m is measured too high). The colour photos
        show that the camera itself never moved."""
        if self.K is None:
            return None
        saved = (self.n.copy(), self.d)
        p = self.cloud(depth_m)
        if len(p) < 200:
            return None
        for b in (band, 0.03, 0.02):                # coarse band around the guess, then tighten on the fit
            sel = p[np.abs(self.heights(p)) < b]
            if len(sel) < 150:
                return None
            c = sel.mean(axis=0)
            n = np.linalg.svd(sel - c, full_matrices=False)[2][2]
            if n[1] > 0:
                n = -n                              # up is -y in the optical frame
            if math.degrees(math.acos(min(1.0, abs(float(n @ self.n))))) > max_tilt_change_deg:
                return None
            self.n, self.d = n, float(-n @ c)
        res = self.heights(sel)
        rms = float(np.sqrt(np.mean(res ** 2)))
        self._axes()
        if (abs(self.d - self.mount_h) > max_height_err
                or abs(self.pitch_deg - self.mount_pitch) > max_pitch_err
                or rms > max_rms):
            self.rejected = {"height_m": round(self.d, 3), "pitch_deg": round(self.pitch_deg, 1),
                             "rms_m": round(rms, 4)}
            self.n, self.d = saved
            self._axes()
            return None
        self.calibrated = True
        return {"height_m": round(self.d, 3), "pitch_deg": round(self.pitch_deg, 1), "inliers": int(len(sel)),
                "rms_m": round(rms, 4)}

    def split(self, depth_m):
        """-> (obstacle_xy, floor_xy): robot-frame 2D points of pixels in the obstacle band and of floor pixels."""
        if self.K is None:
            return np.zeros((0, 2)), np.zeros((0, 2))
        p = self.cloud(depth_m)
        h = self.heights(p)
        f, q, c, s = p @ self.fwd, p @ self.left, math.cos(self.cam_yaw), math.sin(self.cam_yaw)
        xy = np.column_stack([c * f - s * q + self.cam_x, s * f + c * q + self.cam_y])
        slack = self.slope_slack * p[:, 2]   # 1 deg of tilt error is 1.7 cm per metre: be less sure further away
        return xy[(h >= self.min_h + slack) & (h <= self.max_h)], xy[np.abs(h) < 0.02 + slack]


def depth_to_metres(msg_data, height, width, step, encoding):
    """sensor_msgs/Image depth -> float32 metres (16UC1 in mm, 32FC1 in m). None for other encodings."""
    buf = np.frombuffer(bytes(msg_data), np.uint8)
    if encoding in ("16UC1", "mono16"):
        return buf.view(np.uint16).reshape(height, step // 2)[:, :width].astype(np.float32) / 1000.0
    if encoding == "32FC1":
        return buf.view(np.float32).reshape(height, step // 4)[:, :width].copy()
    return None


class CameraLayer:
    """Grid-sized log-odds layer written only by the camera. Occupied cells are forced occupied in the map."""
    HIT, MISS, LO, HI, OCC = 0.85, -0.4, -2.0, 3.5, 1.2     # an obstacle after 2 sightings (3: low bars were touched)

    def __init__(self, shape):
        self.L = np.zeros(shape, np.float32)
        self.last_seen = np.full(shape, -1e9, np.float32)
        self.last_in_view = np.full(shape, -1e9, np.float32)
        self.first_view_since_seen = np.full(shape, 1e9, np.float32)

    def update(self, grid, obstacle_w, floor_w, t=0.0, min_points=1):
        """min_points: obstacle points a cell needs in one frame. Depth cameras give stray points at the edges of things
        (a door post drew marks 15 cm into the free doorway); a real object fills a cell with a dozen.
        Floor points do not clear a cell that has an obstacle point in the same frame: a 3 cm black chair arm gives one
        or two points in its 5 cm cell and the floor beside it many, so the arm was erased (robot run
        limo_20261222_134742; simulation laboffice: 51 touches in 3 of 4 runs, 2 in 1 with this rule)."""
        fv = self.first_view_since_seen.reshape(-1)

        def cells_of(pts):
            if len(pts) == 0:
                return np.zeros(0, int), np.zeros(0, int)
            gx = np.floor((pts[:, 0] - grid.x_min) / grid.res).astype(int)
            gy = np.floor((pts[:, 1] - grid.y_min) / grid.res).astype(int)
            ok = (gx >= 0) & (gx < grid.width) & (gy >= 0) & (gy < grid.height)
            return np.unique(gy[ok] * grid.width + gx[ok], return_counts=True)   # one update per cell per frame

        obs, n_obs = cells_of(obstacle_w)
        free, _ = cells_of(floor_w)
        free = free[~np.isin(free, obs)]
        for cells, n, delta in ((free, None, self.MISS), (obs, n_obs, self.HIT)):
            if len(cells) == 0:
                continue
            if delta > 0:
                cells = cells[n >= min_points]
            flat = self.L.reshape(-1)
            flat[cells] = np.clip(flat[cells] + delta, self.LO, self.HI)
            self.last_in_view.reshape(-1)[cells] = t
            if delta > 0:
                self.last_seen.reshape(-1)[cells] = t
                fv[cells] = 1e9
            else:
                # Start the clear-view clock on the first view after the obstacle disappeared so one late view cannot expire it.
                need = fv[cells] == 1e9
                fv[cells[need]] = t

    def expire(self, t, ttl_s, keep_mask=None):
        """Forget camera marks only when the camera kept looking there for ttl_s without re-seeing the obstacle;
        cells never re-viewed keep their marks because the robot may have turned away."""
        since = np.maximum(self.last_seen, self.first_view_since_seen)
        drop = (self.L >= self.OCC) & ((self.last_in_view - since) > ttl_s)
        if keep_mask is not None:
            drop &= ~keep_mask
        n = int(np.count_nonzero(drop))
        if n:
            self.L[drop] = 0.0
        return n

    def occupied(self):
        return self.L >= self.OCC

    def apply(self, grid):
        """Force camera obstacles into the map (after each lidar update, which would free them)."""
        occ = self.occupied()
        grid.grid_log_odds[occ] = np.maximum(grid.grid_log_odds[occ], grid.l_max)
        return int(np.count_nonzero(occ))


def filter_near_lidar(grid, pts_w, cam_occupied, radius_m=0.10):
    """Drop camera hits within radius_m of an existing lidar-occupied cell so depth never thickens doorframes."""
    if len(pts_w) == 0 or radius_m <= 0.0:
        return pts_w
    lidar_occ = (grid.grid_log_odds > grid.thresh_occ) & ~cam_occupied
    if not np.any(lidar_occ):
        return pts_w
    import cv2
    r = max(1, int(round(radius_m / grid.res)))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    near_lidar = cv2.dilate(lidar_occ.astype(np.uint8), k) > 0
    gx = np.floor((pts_w[:, 0] - grid.x_min) / grid.res).astype(int)
    gy = np.floor((pts_w[:, 1] - grid.y_min) / grid.res).astype(int)
    in_bounds = (gx >= 0) & (gx < grid.width) & (gy >= 0) & (gy < grid.height)
    keep = np.ones(len(pts_w), dtype=bool)
    keep[in_bounds] = ~near_lidar[gy[in_bounds], gx[in_bounds]]
    return pts_w[keep]
