"""Run the seven agents on the AgileX LIMO Pro (ROS 2 Foxy, Python 3.8). The simulator version is main_agentic.py.

On the robot, in one terminal (choose ROS 2 when asked):
    ros2 launch limo_bringup limo_start.launch.py
In a second terminal, from this repository:
    source /opt/ros/foxy/setup.bash
    python3 ros2_main.py --check                # sensors only: rates, scan size, no agents, no motion
    python3 ros2_main.py --no-drive             # map while you drive it with the app or keyboard teleop
    python3 ros2_main.py --max-time 300         # autonomous exploration, 0.20 m/s cap, returns to start
Stop at any time with Ctrl+C (sends zero velocity). Keep the LIMO app or remote at hand as the hardware stop.
Live map and camera: open http://<robot-ip>:8080 in a browser on your PC (same Wi-Fi).
Results: runs/limo_<YYYYMMDD_HHMMSS>/ (summary.json, trajectory.csv, map, knowledge graph, timeline).
"""
import argparse
import builtins
from collections import deque
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

from agents import (MessageBus, SLAMAgent, MappingAgent, FrontierAgent, PlanningAgent, LocomotionAgent,
                    SupervisorAgent)
from agents.bus import MissionEventMsg
from agents.coverage_agent import CoverageAgent
from agents.lidar_perception_agent import LidarPerceptionAgent
from core import limo
from core.depth import DepthObstacles, CameraLayer, depth_to_metres, filter_near_lidar
from core.recovery import Recovery, SPIN_W
from core import local_motion
from core import planner as planner_module
from core.scan_map import ScanMapEstimator

ROOT = os.path.dirname(os.path.abspath(__file__))
GRID_RES = 0.05
STALE_S = 0.5          # no /scan or /odom for this long: stop the robot and pause the agents
SENSOR_WAIT_S = 15.0
STAR_BASE_M = 0.35     # reach of a stool / office chair base around its centre post (about 0.30 m, plus a cell)


def load_profile(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def git_state():
    def run(*a):
        try:
            return subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True, timeout=10).stdout
        except Exception:
            return ""
    return run("rev-parse", "--short", "HEAD").strip(), run("diff", "HEAD")


def spin(io, rclpy, n=50):
    for _ in range(n):   # drain queued callbacks without blocking
        rclpy.spin_once(io, timeout_sec=0.0)


def wait_for_sensors(io, rclpy, timeout_s):
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        rclpy.spin_once(io, timeout_sec=0.1)
        if all(io.last_rx[k] is not None for k in ("scan", "odom", "imu")):
            return []
    return [k for k in ("scan", "odom", "imu") if io.last_rx[k] is None]


def check_sensors(io, rclpy, seconds=5.0):
    """Count messages per topic for a few seconds and describe the scan."""
    counts = {"scan": io.scan_seq, "odom": 0, "imu": 0}
    seen = dict(io.last_rx)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(io, timeout_sec=0.05)
        for k in ("odom", "imu"):
            if io.last_rx[k] != seen[k]:
                counts[k] += 1
                seen[k] = io.last_rx[k]
    counts["scan"] = io.scan_seq - counts["scan"]
    s = io.scan
    pts = limo.scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
    print(f"  /scan {counts['scan'] / seconds:.1f} Hz, {len(s.ranges)} beams, angle {math.degrees(s.angle_min):.0f}.."
          f"{math.degrees(s.angle_max):.0f} deg, range {s.range_min:.2f}..{s.range_max:.1f} m, "
          f"{len(pts)} usable points, frame '{s.header.frame_id}'")
    print(f"  /odom {counts['odom'] / seconds:.1f} Hz, pose {tuple(round(v, 3) for v in io.odom_pose)}")
    print(f"  /imu  {counts['imu'] / seconds:.1f} Hz, upright {limo.up_z_from_quat(*io.imu_quat):.2f} (1 = level)")
    if len(pts):
        front = pts[(pts[:, 0] > 0) & (np.abs(pts[:, 1]) < 0.15)]
        d = float(np.min(front[:, 0])) if len(front) else float("nan")
        print(f"  Nearest return straight ahead: {d:.2f} m  <- hold a box in front of the robot: this must drop")
        r = np.hypot(pts[:, 0], pts[:, 1])
        print(f"  Nearest return in any direction: {r.min():.2f} m at {math.degrees(math.atan2(pts[r.argmin(), 1], pts[r.argmin(), 0])):+.0f} deg"
              f"  <- with nothing near the robot this must be the nearest wall; a value under 0.25 m is the robot itself"
              f" (raise --self-mask-m above it)")
    return counts


def build_agents(bus, io, profile, args):
    h = float(profile.get("map_half_m", 8.0))
    perception = LidarPerceptionAgent(bus, io, yaw_offset=math.radians(args.lidar_yaw_offset_deg))
    slam = SLAMAgent(bus, initial_x=0.0, initial_y=0.0, initial_yaw=0.0)
    slam.zupt = True
    if profile.get("scan_map", True):
        # Same window as the map: with its own 10 m window the matcher lost the robot 9.5 m from the start (simulation,
        # 6 rooms, 600 s: 1.3 m off). The lab hall reaches 9.5-10.8 m from the start.
        slam.pose_estimator = ScanMapEstimator(0.0, 0.0, 0.0, half_m=h)
    est = slam.pose_estimator
    for key, attr, cast in (("manhattan_gain", "manhattan_gain", float),
                            ("submap_keyframes", "submap_keyframes", int),
                            ("icp_yaw_weight", "icp_yaw_weight", float)):
        if key in profile:
            setattr(est, attr, cast(profile[key]))
    mapping = MappingAgent(bus, -h, h, -h, h, resolution=GRID_RES)
    mapping.ray_sample_rate = 1
    mapping.grid.lidar = True
    mapping.segmentation_interval = 200     # only for the knowledge graph; CoverageAgent finds the rooms itself
    frontier = (CoverageAgent(bus, grid_ref=mapping.grid, speed=0.8 * limo.MAX_V) if profile.get("coverage", True)
                else FrontierAgent(bus, grid_ref=mapping.grid))
    planning = PlanningAgent(bus, grid_ref=mapping.grid)
    robot = limo.LimoRobot(io, yaw_offset=math.radians(args.lidar_yaw_offset_deg))
    locomotion = LocomotionAgent(bus, robot_driver=robot)
    locomotion.reactive = False      # obstacles are handled by core/local_motion.py
    locomotion.turn_exit_rad = 0.15
    locomotion.arc_rad = 1.0
    locomotion.final_radius = 0.04
    locomotion.calibrate_until = float(profile.get("gyro_calibration_s", 0.0))
    supervisor = SupervisorAgent(bus)
    mapping.small_blob_label = "obstacle"    # blobs are labelled by size only; on a real robot "chair" is misleading
    supervisor.announce_objects = False      # one line per blob flooded the terminal

    planner_module.NARROW_GAPS = bool(profile.get("narrow_gaps", False))
    planner_module.GRADED_COST = bool(profile.get("graded_cost", False))
    # Clearance from obstacles to the robot's centre. The planner default (0.20 m) was set for the small quadruped; the
    # LIMO's half-diagonal is 0.195 m (322 x 220 mm), so it needs more.
    cells = int(round(float(profile.get("clearance_m", 0.30)) / GRID_RES))
    planner_module.CLEARANCE_CELLS = cells
    narrow_cells = int(round(float(profile.get("narrow_clearance_m", 0.15)) / GRID_RES))
    planner_module.NARROW_CLEARANCE_CELLS = narrow_cells
    planner_module.LETHAL_CLEARANCE_CELLS = narrow_cells
    planner_module.SOFT_CLEARANCE_M = float(profile.get("clearance_m", 0.30)) + GRID_RES
    if "min_door_dist" in profile:
        mapping.min_door_dist = int(profile["min_door_dist"])
    frontier.room_sweep = bool(profile.get("room_sweep", True))
    frontier.no_corner_cut = bool(profile.get("no_corner_cut", False))
    frontier.keep_exploring = bool(profile.get("keep_exploring", False))
    frontier.turn_cost_m = float(profile.get("turn_cost_m", frontier.turn_cost_m))
    far_m = profile.get("far_target_m")
    frontier.far_m = float(far_m) if far_m is not None else None
    frontier.far_cost_per_m = float(profile.get("far_target_cost_per_m", 0.0))
    frontier.route = [tuple(map(float, p)) for p in profile.get("route", [])]
    frontier.route_after = float(profile.get("gyro_calibration_s", 0.0))
    if profile.get("return_home", True):
        frontier.return_point = tuple(map(float, profile.get("return_point", (0.0, 0.0))))
    # Runs limo_20261211_161534: the return goal snapped to a cell 0.41-0.46 m away (obstacles near the start), the
    # robot stopped there and the 0.40 m check never passed.
    frontier.return_radius = float(profile.get("return_radius_m", 0.50))

    agents = [perception, slam, mapping, frontier, planning, locomotion, supervisor]
    for a in agents:
        a.initialize()
    g = mapping.grid   # the area the robot stands on is free (it cannot see under itself)
    cx, cy = g.world_to_grid(0.0, 0.0)
    r = int(round(0.25 / GRID_RES))
    g.grid_log_odds[max(0, cy - r):cy + r + 1, max(0, cx - r):cx + r + 1] = g.l_min
    return agents


AGENT_MS = {}


def return_reserve_s(dist_m, max_v, mean_v=None):
    """Time reserve for return home: the way home (measured on the map) at 80 % of the speed cap plus 18 s for turns, or
    at the mean speed of this run when that is lower (people in the way, narrow places), but not under 45 %."""
    v = 0.8 * max(0.05, max_v)
    if mean_v is not None:
        v = min(v, max(0.45 * max_v, mean_v))
    return 18.0 + dist_m / v


def turning_too_fast(prev, yaw, t, max_rate):
    """True when |dyaw/dt| exceeds max_rate; lagged depth frames smear walls during turns."""
    if prev is None:
        return False
    prev_yaw, prev_t = prev
    dt = t - prev_t
    if dt <= 0.0:
        return False
    dyaw = (yaw - prev_yaw + math.pi) % (2.0 * math.pi) - math.pi
    return abs(dyaw) / dt > max_rate


def step_agent(agent, t, errors):
    t0 = time.perf_counter()
    try:
        agent.step(t)
    except Exception as e:   # contain any agent failure; the loop keeps the robot stopped or moving safely
        agent.handle_error(e)
        errors[agent.name] = errors.get(agent.name, 0) + 1
    finally:
        # Append floats only to keep loop overhead negligible.
        AGENT_MS.setdefault(type(agent).__name__, []).append((time.perf_counter() - t0) * 1000.0)


def msg_stamp_s(m):
    """ROS header stamp in seconds, or None when unavailable/zero."""
    st = getattr(getattr(m, "header", None), "stamp", None)
    if st is None:
        return None
    s = st.sec + st.nanosec * 1e-9
    return s if s > 0.0 else None


def lookup_pose(pose_hist, stamp_s, max_age_s=0.40):
    """Interpolate (x, y, yaw, yaw_rate) from pose_hist at stamp_s, or return None if unavailable/stale."""
    if not pose_hist or stamp_s is None:
        return None
    if stamp_s < pose_hist[0][0] - 0.10 or stamp_s > pose_hist[-1][0] + 0.15 or pose_hist[-1][0] - stamp_s > max_age_s:
        return None
    if stamp_s <= pose_hist[0][0]:
        _, x, y, yaw, wz = pose_hist[0]
        return x, y, yaw, abs(wz)
    if stamp_s >= pose_hist[-1][0]:
        _, x, y, yaw, wz = pose_hist[-1]
        return x, y, yaw, abs(wz)
    for idx in range(len(pose_hist) - 1, 0, -1):
        t0, x0, y0, yaw0, wz0 = pose_hist[idx - 1]
        t1, x1, y1, yaw1, wz1 = pose_hist[idx]
        if t0 <= stamp_s <= t1:
            dt = t1 - t0
            a = 0.0 if dt <= 1e-6 else (stamp_s - t0) / dt
            dyaw = (yaw1 - yaw0 + math.pi) % (2.0 * math.pi) - math.pi
            rate = max(abs(wz0), abs(wz1), 0.0 if dt <= 1e-6 else abs(dyaw) / dt)
            return x0 + a * (x1 - x0), y0 + a * (y1 - y0), limo.norm_angle(yaw0 + a * dyaw), rate
    return None


def warmup_all():
    """Run every compiled part once on a toy map, so nothing compiles while the robot is driving (the first start after
    an update takes about a minute on the robot; later starts load numba's cache)."""
    from agents.bus import PoseMsg
    from core.grid import BayesianOccupancyGrid
    planner_module.warmup()
    local_motion.warmup()
    a = np.linspace(-2.0, 2.0, 200)
    pts = np.column_stack([1.5 * np.cos(a), 1.5 * np.sin(a)])
    g = BayesianOccupancyGrid(-3.0, 3.0, -3.0, 3.0, GRID_RES)
    g.lidar = True
    for _ in range(3):
        g.update_from_depth_points(np.column_stack([pts, np.full(200, limo.LIDAR_Z)]), (0.0, 0.0), sample_rate=1)
    agent = CoverageAgent(MessageBus(), grid_ref=g)
    agent.no_corner_cut = True
    agent.on_pose(PoseMsg(timestamp=0.0, x=0.0, y=0.0, yaw=0.0))
    agent.step(1.0)
    est = ScanMapEstimator(0.0, 0.0, 0.0, half_m=3.0)
    est.update(pts)
    est.update(pts, odom_dx=0.01)
    if agent.error_count:
        raise RuntimeError("the coverage agent failed its self-test, see the message above")


class DepthInput:
    """Depth camera -> camera obstacle layer of the map (core/depth.py). Fed from the ROS callbacks, stepped by the loop."""

    def __init__(self, profile, grid):
        self.cam = DepthObstacles(cam_x=float(profile.get("camera_x_m", 0.10)), cam_y=float(profile.get("camera_y_m", 0.0)),
                                  cam_yaw=math.radians(float(profile.get("camera_yaw_deg", 0.0))),
                                  height_m=float(profile.get("camera_height_m", 0.15)),
                                  pitch_deg=float(profile.get("camera_pitch_deg", 0.0)),
                                  max_range=float(profile.get("camera_max_range_m", 1.8)), slope_slack=0.03)
        self.cam_near_lidar_m = float(profile.get("camera_near_lidar_m", 0.10))
        self.layer = CameraLayer(grid.grid_log_odds.shape)
        self.grid = grid
        self.msg, self.seq, self.done_seq = None, 0, 0
        self.frames = 0
        self.last_frame_t = self.last_msg_t = -1e9
        self.last_frame_yaw = None      # heading of the last frame used (core/limo.py LOOK_RAD)
        self.fit = None                 # floor fit result (camera height and tilt measured at start)
        self.last_obstacles = 0         # obstacle pixels (sampled) in the last frame
        self._near = (None, -1)
        self.lidar_n = np.zeros(grid.grid_log_odds.shape, np.uint16)    # scans in which the lidar itself hit a cell
        self.fit_reported = False
        self.max_turn_rate = 0.35
        self.skipped_turning = 0
        self._last_yaw_t = None

    def on_image(self, m):
        self.msg, self.seq = m, self.seq + 1

    def on_info(self, m):
        if self.cam.K is None:
            self.cam.set_intrinsics(list(m.k))

    def step(self, pose, calibrating, t=0.0, pose_hist=None, wz=0.0):
        """Process the newest frame once. While the robot stands still at the start, fit the floor plane."""
        prev = self._last_yaw_t
        self._last_yaw_t = (pose.yaw, t)
        if self.msg is None or self.seq == self.done_seq or self.cam.K is None:
            return False
        self.done_seq = self.seq
        self.last_msg_t = t
        m = self.msg
        looked = lookup_pose(pose_hist, msg_stamp_s(m))
        if looked is not None:
            px, py, pyaw, pwz = looked
        else:
            px, py, pyaw, pwz = pose.x, pose.y, pose.yaw, abs(wz)
        # Skip depth frames captured while turning fast so lagged frames cannot smear across doorways.
        if not calibrating and (pwz > self.max_turn_rate
                                or (looked is None and turning_too_fast(prev, pose.yaw, t, self.max_turn_rate))):
            self.skipped_turning += 1
            return False
        self.cam.stride = max(1, m.width // 106)    # about 7000 points whatever the image size
        d = depth_to_metres(m.data, m.height, m.width, m.step, m.encoding)
        if d is None:
            return False
        if calibrating:
            fit = self.cam.fit_floor(d)
            if fit is not None:
                self.fit = fit
            return False
        obs, floor = self.cam.split(d)
        self.frames += 1
        c, s = math.cos(pyaw), math.sin(pyaw)
        to_w = lambda q: np.column_stack([c * q[:, 0] - s * q[:, 1] + px, s * q[:, 0] + c * q[:, 1] + py])
        obs_w = filter_near_lidar(self.grid, to_w(obs), self.layer.occupied(), self.cam_near_lidar_m)
        self.last_obstacles = len(obs_w)
        self.layer.update(self.grid, obs_w, to_w(floor), t=t, min_points=3)
        self.last_frame_t = t
        self.last_frame_yaw = pyaw
        return True

    def turned_since_frame(self, yaw, t):
        """Radians turned since the last frame used; None while no image has come for 1 s (no camera: no waiting)."""
        if self.last_frame_yaw is None or t - self.last_msg_t > 1.0:
            return None
        return abs(math.remainder(yaw - self.last_frame_yaw, 2 * math.pi))

    def saw_lidar(self, pts, pose):
        """Count the lidar hits per cell: what the lidar sees as well is no low obstacle."""
        g, c, s = self.grid, math.cos(pose.yaw), math.sin(pose.yaw)
        gx = np.floor((c * pts[:, 0] - s * pts[:, 1] + pose.x - g.x_min) / g.res).astype(int)
        gy = np.floor((s * pts[:, 0] + c * pts[:, 1] + pose.y - g.y_min) / g.res).astype(int)
        ok = (gx >= 0) & (gy >= 0) & (gx < g.width) & (gy < g.height)
        cells = np.unique(gy[ok] * g.width + gx[ok])
        flat = self.lidar_n.reshape(-1)
        flat[cells] = np.minimum(flat[cells] + 1, 60000)

    def low_cells(self, region=np.s_[:, :]):
        """Camera obstacles more than 10 cm from everything the lidar hits: only the camera knows them."""
        import cv2
        near = cv2.dilate((self.lidar_n[region] >= 3).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        return self.layer.occupied()[region] & ~near

    def forget_specks(self, pose, keep_m=0.45):
        """Forget camera marks of less than 3 cells, except close to the robot (too near for the camera to see again).
        A real thing is marked again as soon as the camera looks there; a stray pixel in a doorway is not."""
        import cv2
        occ = self.layer.occupied()
        _, lab, st, _ = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
        drop = occ & (st[lab, cv2.CC_STAT_AREA] < 3)
        ys, xs = disk_cells(self.grid, pose.x, pose.y, keep_m)
        drop[ys, xs] = False
        # Lone marks around a thin post the lidar sees are the arms of a stool or chair base, not stray pixels: robot
        # run limo_20261231_142654 forgot them at 727.4 s and bumped the stool base at 730.3 s.
        _, plab, pst, _ = cv2.connectedComponentsWithStats((self.lidar_n >= 3).astype(np.uint8), connectivity=8)
        size = np.maximum(pst[:, cv2.CC_STAT_WIDTH], pst[:, cv2.CC_STAT_HEIGHT]) * self.grid.res
        post = (plab > 0) & (size[plab] < limo.OBJ_SIZE)
        r = int(round(STAR_BASE_M / self.grid.res))
        drop &= ~(cv2.dilate(post.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1,) * 2)) > 0)
        self.layer.L[drop] = 0.0
        self.grid.grid_log_odds[drop & (self.lidar_n < 3)] = 2 * self.grid.l_free      # free, as the lidar saw it
        return int(np.count_nonzero(drop))

    def low_marks(self, region=np.s_[:, :]):
        """Camera obstacle cells and what they hide. A low box shows only the faces the camera looked at, and the lidar
        passes over it, so the floor behind its edge looks free: up to 20 cm of floor next to a mark that the camera has
        not seen at least twice (nor the robot driven over) counts as part of the obstacle."""
        import cv2
        occ = self.layer.occupied()[region]
        # What the lidar sees too (door posts, chair legs, walls) hides nothing from it: only low things do. Applied to
        # door posts, this rule had closed all three room doors in robot run limo_20261221_150122.
        hidden = (self.layer.L[region] > -0.7).astype(np.uint8)
        # A speck hides no more than itself: only things at least 3 cells big do.
        low = self.low_cells(region).astype(np.uint8)
        _, lab, st, _ = cv2.connectedComponentsWithStats(low, connectivity=8)
        grown = (low & (st[lab, cv2.CC_STAT_AREA] >= 3)).astype(np.uint8)
        for _ in range(4):                  # up to 20 cm (30 cm did not help: simulation 22 Dec, doors world)
            grown = cv2.dilate(grown, np.ones((3, 3), np.uint8)) & hidden
        return occ | (grown > 0)

    def near_points_base(self, pose, radius_m=1.2):
        """Camera-layer obstacles within radius_m, in the robot frame: used by the bumper stop and the obstacle
        envelope, so an obstacle the camera saw stays known when it is too close for the camera (< ~0.25 m)."""
        key = (round(pose.x, 2), round(pose.y, 2), round(pose.yaw, 2))
        if self._near[1] == key:
            return self._near[0]
        g = self.grid
        cx, cy = g.world_to_grid(pose.x, pose.y)
        r = int(radius_m / g.res)
        y0, x0 = max(0, cy - r), max(0, cx - r)
        win = np.s_[y0:cy + r + 1, x0:cx + r + 1]
        ys, xs = np.nonzero(self.low_marks(win))
        # All four corners of each cell: the obstacle may be anywhere in its 5 cm. Things only the camera knows are low
        # separate things: 1.5 cm more (its marks are 2-3 cm uncertain, no lidar point corrects them) plus the margin of
        # small things (core/limo.py OBJ_EXTRA; simulation: a 9 cm box grazed while curving past its corner).
        e = np.where(self.low_cells(win)[ys, xs], 0.35 + limo.OBJ_EXTRA / g.res, 0.05)[:, None]
        wx = (xs[:, None] + x0 + np.hstack([-e + 0.1, 0.9 + e, -e + 0.1, 0.9 + e])).ravel() * g.res + g.x_min
        wy = (ys[:, None] + y0 + np.hstack([-e + 0.1, -e + 0.1, 0.9 + e, 0.9 + e])).ravel() * g.res + g.y_min
        dx, dy = wx - pose.x, wy - pose.y
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        pts = np.column_stack([c * dx + s * dy, -s * dx + c * dy])
        self._near = (pts, key)
        return pts


def measurements(robot, depth, grid, rows, driven_m, pose):
    """Numbers for the terminal and the web page; each comes straight from a sensor or the map (see keys)."""
    from core.live_view import visited_area_m2
    def nearest(pts):
        if pts is None or len(pts) == 0:
            return "none"
        r = np.hypot(pts[:, 0], pts[:, 1])
        i = int(np.argmin(r))
        return f"{r[i]:.2f} m at {math.degrees(math.atan2(pts[i, 1], pts[i, 0])):+.0f} deg"
    cam_pts = depth.near_points_base(pose, radius_m=2.0) if depth is not None else None
    return {
        "pose": f"({pose.x:+.2f}, {pose.y:+.2f}) m, {math.degrees(pose.yaw):+.0f} deg",   # SLAM estimate
        "driven_m": round(driven_m, 1),                                                    # wheel odometry
        "mapped_m2": round(float(np.count_nonzero(grid.grid_log_odds <= grid.thresh_free)) * grid.res ** 2, 1),
        "visited_m2": round(visited_area_m2(grid, [(r[1], r[2]) for r in rows[::10]]), 1),
        "nearest_lidar": nearest(robot.scan_points()),       # from the robot centre, this scan
        "nearest_camera": nearest(cam_pts) if depth is not None else "camera off",   # camera layer, within 2 m
        "camera_cells": int(np.count_nonzero(depth.layer.occupied())) if depth is not None else 0,
    }


def disk_cells(grid, x, y, r_m):
    """Index arrays of the grid cells within r_m of (x, y)."""
    cx, cy = grid.world_to_grid(x, y)
    r = int(math.ceil(r_m / grid.res))
    ys, xs = np.mgrid[max(0, cy - r):min(grid.height, cy + r + 1), max(0, cx - r):min(grid.width, cx + r + 1)]
    wx, wy = (xs + 0.5) * grid.res + grid.x_min, (ys + 0.5) * grid.res + grid.y_min
    keep = np.hypot(wx - x, wy - y) <= r_m
    return ys[keep], xs[keep]


def recovery_clear(grid, depth, frontier, driven, pose, radius_m=1.0, t=None):
    """Recovery rung "clear" (Nav2's clear-costmap recovery): the floor the robot drove over is free; lidar marks within
    radius_m IN FRONT of the robot (inside the lidar's 220 deg view, so the next scan re-measures them) are forgotten;
    failed targets are forgiven. Camera marks older than 5 s in front (0.30..radius_m) are also forgotten (run
    limo_20261217_131439: permanent camera marks kept pockets closed); marks within 0.30 m are below the camera's
    0.25 m minimum range + body so they cannot be re-seen and stay, along with recent or rear marks."""
    grid.grid_log_odds[driven] = grid.l_min
    ys, xs = disk_cells(grid, pose.x, pose.y, radius_m)
    wx, wy = (xs + 0.5) * grid.res + grid.x_min, (ys + 0.5) * grid.res + grid.y_min
    bearing = np.abs((np.arctan2(wy - pose.y, wx - pose.x) - pose.yaw + np.pi) % (2 * np.pi) - np.pi)
    near = (grid.grid_log_odds[ys, xs] > grid.thresh_free) & (bearing < np.radians(100))
    if depth is not None:
        if t is not None:
            dist = np.hypot(wx - pose.x, wy - pose.y)
            stale_front = (depth.layer.occupied()[ys, xs] & (bearing < np.radians(100))
                           & (dist > 0.30) & ((t - depth.layer.last_seen[ys, xs]) > 5.0))
            depth.layer.L[ys[stale_front], xs[stale_front]] = 0.0
        near &= ~depth.layer.occupied()[ys, xs]
        depth.layer.L[driven & ~depth.layer.occupied()] = depth.layer.LO
    grid.grid_log_odds[ys[near], xs[near]] = 0.0
    from agents.spatial_memory import SpatialMemory
    frontier.retired = SpatialMemory(bucket=frontier.retired.bucket)
    frontier.failed_places = SpatialMemory(bucket=1.0)
    frontier.patrol_failed = SpatialMemory(bucket=1.0)
    frontier.committed_target = None
    return int(np.count_nonzero(near))


def seen_floor_window(grid, driven, pose):
    """Floor that has been seen or driven, sampled in the robot frame (the window core.local_motion searches)."""
    n = 2 * int(round(local_motion.WIN / local_motion.RES)) + 1
    q = (np.arange(n) - n // 2) * local_motion.RES
    bx, by = np.meshgrid(q, q)
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    gx = ((c * bx - s * by + pose.x - grid.x_min) / grid.res).astype(int)
    gy = ((s * bx + c * by + pose.y - grid.y_min) / grid.res).astype(int)
    ok = (gx >= 0) & (gx < grid.width) & (gy >= 0) & (gy < grid.height)
    out = np.zeros((n, n), bool)
    out[ok] = (grid.grid_log_odds[gy[ok], gx[ok]] <= grid.thresh_free) | driven[gy[ok], gx[ok]]
    return out


def room_to_turn(pts, r=0.25):
    """True when nothing is within r of the robot's centre: it can turn in place here (body corners reach 0.195 m)."""
    return len(pts) == 0 or float(np.min(np.hypot(pts[:, 0], pts[:, 1]))) > r


def back_out_target(roomy, pose):
    """Where backing out should lead, in the robot frame: the last place it had room to turn in (roomy, world x, y),
    else 0.9 m straight back. Run limo_20261230_144914 (353.8 s), facing out of an aisle, backed 0.8 m into its dead end."""
    if roomy is not None:
        dx, dy = roomy[0] - pose.x, roomy[1] - pose.y
        if 0.4 < math.hypot(dx, dy) < 3.0:
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            return (c * dx + s * dy, -s * dx + c * dy)
    return (-0.9, 0.0)


def path_target(path, target_msg, pose, ahead_m=0.8):
    """Where a manoeuvre should lead, in the robot frame: the path point ahead_m further on, else the current target."""
    if path:
        d = [math.hypot(x - pose.x, y - pose.y) for x, y in path]
        i = int(np.argmin(d))
        while i < len(path) - 1 and d[i] < ahead_m:
            i += 1
        wx, wy = path[i]
    elif target_msg is not None:
        wx, wy = target_msg.target_wx, target_msg.target_wy
    else:
        return None
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    dx, dy = wx - pose.x, wy - pose.y
    return c * dx + s * dy, -s * dx + c * dy


MAP_EVERY_S = 60.0       # maps/<t>.npz: occupancy and camera layer (float16, compressed)


def route_agent_prints(log_path, clock):
    """Agents' own messages go to agent_log.txt (all of them, with the mission time of clock[0], the same as
    log_event; run limo_20261230_144914 had them 10 s ahead); the terminal keeps the decisions and warnings, not the
    periodic statistics lines that hid them."""
    log = open(log_path, "a", encoding="utf-8")
    quiet = ("[MAPPING] Grid:", "Knowledge Graph:", "] State:", "[SLAM", "A* Path computed", "Detected new object",
             "Proximity safety envelope")

    def agent_print(*a, **k):
        line = " ".join(str(x) for x in a)
        log.write(f"{time.monotonic() - clock[0]:9.2f} {line.strip()}\n")
        log.flush()
        if not any(q in line for q in quiet):
            builtins.print(*a, **k)

    import agents as pkg
    for name in ("slam_agent", "mapping_agent", "frontier_agent", "planning_agent", "locomotion_agent",
                 "supervisor_agent", "base", "lidar_perception_agent", "coverage_agent"):
        mod = sys.modules.get(f"{pkg.__name__}.{name}")
        if mod is not None:
            mod.print = agent_print
    return log


def log_event(log, t, line):
    """Print a run event to the terminal and write it to agent_log.txt with the mission time."""
    print(line)
    if log is not None:
        log.write(f"{t:9.2f} {line.strip()}\n")
        log.flush()


def map_image(agents, rows, depth=None, info_lines=()):
    from core import live_view
    slam, mapping, planning = agents[1], agents[2], agents[4]
    p = slam.pose_estimator.pose
    trail = [(r[1], r[2]) for r in rows[::5]]
    passes = getattr(agents[3], "passes", None)
    path = list(planning.current_path or [])
    return live_view.render_map(mapping.grid, depth.layer.occupied() if depth else None, (p.x, p.y, p.yaw), trail, path,
                                info_lines=info_lines, covered=passes[0] if passes else None,
                                target=path[-1] if path else None)


def save_results(run_dir, agents, rows, summary, depth=None):
    perception, slam, mapping, frontier, planning, locomotion, supervisor = agents
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, "trajectory.csv"), "w", encoding="utf-8") as f:
        f.write("t_s,est_x_m,est_y_m,est_yaw_rad,odom_x_m,odom_y_m,odom_yaw_rad,state\n")
        for r in rows:
            f.write(",".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in r) + "\n")
    np.save(os.path.join(run_dir, "occupancy_log_odds.npy"), mapping.grid.grid_log_odds)
    try:
        import cv2
        cv2.imwrite(os.path.join(run_dir, "map.png"), map_image(agents, rows, depth))
        if depth is not None:
            np.save(os.path.join(run_dir, "camera_layer_log_odds.npy"), depth.layer.L)
    except Exception as e:
        print(f"  [WARN] map image not written: {e}")
    rep = supervisor.export_mission_report()
    with open(os.path.join(run_dir, "knowledge_graph.json"), "w", encoding="utf-8") as f:
        json.dump(rep["knowledge_graph"], f, indent=1, default=str)
    with open(os.path.join(run_dir, "mission_timeline.md"), "w", encoding="utf-8") as f:
        f.write(rep["timeline_markdown"])
    with open(os.path.join(run_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--max-time", type=float, default=300.0, help="mission length in seconds (default 300)")
    ap.add_argument("--max-speed", type=float, default=0.20, help="linear speed cap in m/s (default 0.20)")
    ap.add_argument("--no-drive", action="store_true", help="never publish /cmd_vel (map while you drive it)")
    ap.add_argument("--check", action="store_true", help="only check the sensor topics, then exit")
    ap.add_argument("--profile", default=os.path.join(ROOT, "config", "scenes", "limo.json"))
    ap.add_argument("--lidar-yaw-offset-deg", type=float, default=0.0,
                    help="rotation of the lidar about z if 'ahead' in --check is not straight ahead")
    ap.add_argument("--self-mask-m", type=float, default=limo.SELF_MASK_M,
                    help="ignore lidar returns closer than this (the robot's own parts; see --check)")
    ap.add_argument("--scan-topic", default="/scan")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--imu-topic", default="/imu")
    ap.add_argument("--cmd-topic", default="/cmd_vel")
    ap.add_argument("--rate", type=float, default=20.0, help="control loop rate in Hz (default 20)")
    ap.add_argument("--view-port", type=int, default=8080, help="live map web page port, 0 = off (default 8080)")
    ap.add_argument("--camera-topic", default="/camera/color/image_raw",
                    help="colour image for the web page and the snapshots (not used for mapping); '' = off")
    ap.add_argument("--depth-topic", default="/camera/depth/image_raw",
                    help="depth image: obstacles below/above the lidar plane go into the map; '' = off")
    ap.add_argument("--allow-no-camera", action="store_true", help="drive although the depth camera sends nothing")
    ap.add_argument("--depth-info-topic", default="/camera/depth/camera_info")
    ap.add_argument("--record", action="store_true",
                    help="also record /scan /odom /imu /cmd_vel /tf with 'ros2 bag record' into the run folder (for replay)")
    ap.add_argument("--snapshot-every-m", type=float, default=1.0,
                    help="save a colour photo with its map pose every this many metres driven (0 = off)")
    args = ap.parse_args(argv)

    import rclpy
    limo.MAX_V = max(0.0, min(args.max_speed, 0.5))
    limo.SELF_MASK_M = args.self_mask_m
    profile = load_profile(args.profile)
    drive = not (args.no_drive or args.check)

    rclpy.init()
    io = limo.make_io(args.scan_topic, args.odom_topic, args.imu_topic, args.cmd_topic, drive=drive)
    print(f"  Waiting up to {SENSOR_WAIT_S:.0f} s for {args.scan_topic}, {args.odom_topic}, {args.imu_topic} ...")
    missing = wait_for_sensors(io, rclpy, SENSOR_WAIT_S)
    if missing:
        print(f"  [ERROR] No data on: {', '.join(missing)}. Is 'ros2 launch limo_bringup limo_start.launch.py' running,"
              f" and is ROS_DOMAIN_ID the same in both terminals?")
        io.destroy_node()
        rclpy.shutdown()
        return 2
    if args.check:
        check_sensors(io, rclpy)
        io.destroy_node()
        rclpy.shutdown()
        return 0

    import cv2
    cv2.setNumThreads(1)     # small pictures gain nothing from more; leaves the robot's other cores to the drivers and ssh
    bus = MessageBus()
    agents = build_agents(bus, io, profile, args)
    perception, slam, mapping, frontier, planning, locomotion, supervisor = agents
    commit, diff = git_state()
    run_id = "limo_" + time.strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.join(ROOT, "runs", run_id)
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump({"run_id": run_id, "commit": commit, "uncommitted_changes": bool(diff.strip()),
                   "args": vars(args), "profile": profile, "max_v": limo.MAX_V, "max_w": limo.MAX_W}, f, indent=1)
    if diff.strip():
        with open(os.path.join(run_dir, "uncommitted.diff"), "w", encoding="utf-8") as f:
            f.write(diff)
    print(f"  Run {run_id}: {'DRIVING' if drive else 'NOT DRIVING (--no-drive)'}, cap {limo.MAX_V:.2f} m/s, "
          f"{args.max_time:.0f} s. Ctrl+C stops.")

    if args.camera_topic:
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        io.camera = None
        io.camera_t = None

        def _on_camera(m):
            io.camera, io.camera_t = m, time.monotonic()
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        # Reliable, newest frame only: best-effort dropped every 0.9 MB colour frame on the robot (16 Dec: "no image").
        io.create_subscription(Image, args.camera_topic, _on_camera,
                               QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                          history=HistoryPolicy.KEEP_LAST))
    depth = None
    if args.depth_topic:
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo
        depth = DepthInput(profile, mapping.grid)
        io.create_subscription(Image, args.depth_topic, depth.on_image, qos_profile_sensor_data)
        io.create_subscription(CameraInfo, args.depth_info_topic, depth.on_info, qos_profile_sensor_data)
        perception.extra_obstacles = lambda: depth.near_points_base(slam.pose_estimator.pose)
        locomotion.robot.extra_points = perception.extra_obstacles
        locomotion.robot.camera_turned = lambda: depth.turned_since_frame(slam.pose_estimator.pose.yaw, t)
    clock = [time.monotonic()]             # set to the mission start below
    agent_log = route_agent_prints(os.path.join(run_dir, "agent_log.txt"), clock)
    bag = None
    if args.record:
        bag = subprocess.Popen(["ros2", "bag", "record", "-o", os.path.join(run_dir, "bag"), args.scan_topic,
                                args.odom_topic, args.imu_topic, args.cmd_topic, "/tf", "/tf_static"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"  Recording raw sensor data to {os.path.join(run_dir, 'bag')}")
    recovery = Recovery()
    driven = np.zeros(mapping.grid.grid_log_odds.shape, bool)   # floor the robot's body has been on
    planner_module.PASSABLE = driven   # the planner and the frontier's reachability treat it as passable

    def map_points_near(radius_m=0.45):
        """Occupied lidar map cells behind the robot, where the lidar is blind (|bearing| > 105 deg), and unseen
        obstacles the body was stopped by, in the robot frame."""
        pz, g = slam.pose_estimator.pose, mapping.grid
        ys, xs = disk_cells(g, pz.x, pz.y, radius_m)
        dx = (xs + 0.5) * g.res + g.x_min - pz.x
        dy = (ys + 0.5) * g.res + g.y_min - pz.y
        c, s_ = math.cos(pz.yaw), math.sin(pz.yaw)
        bx, by = dx * c + dy * s_, -dx * s_ + dy * c
        mx, my, ma = limo.LIDAR_MOUNT
        bearing = (np.arctan2(by - my, bx - mx) - ma + np.pi) % (2 * np.pi) - np.pi       # as the lidar sees it
        occ = (g.grid_log_odds[ys, xs] > g.thresh_occ) & (np.abs(bearing) > np.radians(105))
        if depth is not None:
            occ &= ~depth.layer.occupied()[ys, xs]    # camera marks come through robot.extra_points
        pts = np.column_stack([bx[occ], by[occ]])
        if bumps.points:
            q = np.array(bumps.points)[:, :2] - (pz.x, pz.y)
            pts = np.vstack([pts, np.column_stack([q[:, 0] * c + q[:, 1] * s_, -q[:, 0] * s_ + q[:, 1] * c])])
        return pts

    def moving_now():
        """Lidar points of moving things (robot frame), from the newest scan and the newest pose."""
        pts = locomotion.robot.scan_points()
        if pts is None or len(pts) == 0:
            return np.zeros((0, 2))
        if moving_cache[0] != io.scan_seq:
            pz, g = slam.pose_estimator.pose, mapping.grid
            c, s_ = math.cos(pz.yaw), math.sin(pz.yaw)
            gx = np.floor((c * pts[:, 0] - s_ * pts[:, 1] + pz.x - g.x_min) / g.res).astype(int)
            gy = np.floor((s_ * pts[:, 0] + c * pts[:, 1] + pz.y - g.y_min) / g.res).astype(int)
            moving_cache[:] = [io.scan_seq, moving.points(pts, gx, gy)]
        return moving_cache[1]

    def lidar_xy():
        pz, (mx, my, _) = slam.pose_estimator.pose, limo.LIDAR_MOUNT
        return (pz.x + mx * math.cos(pz.yaw) - my * math.sin(pz.yaw), pz.y + mx * math.sin(pz.yaw) + my * math.cos(pz.yaw))

    mapping.grid.ray_origin = lidar_xy
    moving, moving_cache = local_motion.MovingObstacles(), [-1, None]
    locomotion.robot.moving, locomotion.robot.moving_points = moving, moving_now
    bumps = local_motion.BumpSensor()
    locomotion.robot.map_points = map_points_near
    stall = {"anchor": None, "longest_s": 0.0}
    snaps = []
    status = {"run": run_id, "state": "starting"}
    info_lines = []
    view = None
    if args.view_port:
        from core import live_view
        try:
            view = live_view.start(args.view_port, lambda: map_image(agents, rows, depth, info_lines),
                            lambda: getattr(io, "camera", None), lambda: status)
            print(f"  Live map: http://<robot-ip>:{args.view_port}  (robot IP: hostname -I)")
        except OSError as e:
            print(f"  [WARN] live map not started on port {args.view_port}: {e}")
    calib = float(profile.get("gyro_calibration_s", 0.0))
    if calib > 0:
        print(f"  Calibrating for {calib:.0f} s (gyro bias{', camera floor plane' if depth else ''}): keep the robot "
              f"still.")

    def _stop_on_signal(signum, frame):   # SSH closed (SIGHUP) or kill (SIGTERM): stop and save like Ctrl+C
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, _stop_on_signal)

    period = 1.0 / args.rate
    AGENT_MS.clear()
    errors, rows, loop_ms = {}, [], []
    step, stale_steps, overruns = 0, 0, 0
    end_reason = "interrupted"
    print("  Preparing (first start after an update: about a minute) ...", flush=True)
    warmup_all()
    if depth is not None and drive and not args.allow_no_camera:
        t_end = time.monotonic() + SENSOR_WAIT_S
        while (depth.seq == 0 or depth.cam.K is None) and time.monotonic() < t_end:
            rclpy.spin_once(io, timeout_sec=0.1)
        if depth.seq == 0 or depth.cam.K is None:
            print(f"  [ERROR] No depth image on {args.depth_topic}: low obstacles would be invisible, so the robot does not "
                  f"start.\n          Restart the camera: pkill -f orbbec_camera_node; sleep 2; ros2 launch orbbec_camera "
                  f"dabai.launch.py enable_ir:=false\n          (--allow-no-camera drives without it: only on a floor "
                  f"without low obstacles)")
            if bag is not None:
                bag.send_signal(signal.SIGINT)
            io.destroy_node()
            rclpy.shutdown()
            return 2
    spin(io, rclpy)
    io.take_gyro_dyaw()
    t0 = clock[0] = time.monotonic()
    next_tick = t0
    last_print = last_safety_print = last_status = -1e9
    last_map_save = -1e9
    roomy = None
    cam_ttl_s = float(profile.get("camera_mark_ttl_s", 0))
    last_cam_expire = 0.0
    driven_m, prev_odom, return_started, retreat = 0.0, None, None, None
    man, man_tries, man_wait, man_count, man_fail = None, 0, 0.0, 0, 0
    man_spots = []                     # (t, x, y) where manoeuvres started: three in one place mean the way is not there
    gave_up = []                       # (t, x, y) where targets were given up: twice in one place, back off the way it came
    cam_warn_t = -1e9
    bump_odom, live_prev, man_back_until, last_wait, replan, started = None, False, -1.0, -1.0, False, False
    pose_hist = deque(maxlen=128)
    snap_dir = os.path.join(run_dir, "snapshots")
    try:
        while True:
            spin(io, rclpy)
            t = time.monotonic() - t0
            if t > args.max_time:
                end_reason = (f"mission time {args.max_time:.0f} s reached"
                              + (" while returning" if return_started is not None else ""))
                break
            if getattr(frontier, "returned", False):
                end_reason = "exploration complete, back at the start point"
                break
            tick0 = time.perf_counter()
            if io.age("scan") > STALE_S or io.age("odom") > STALE_S:
                io.stop()
                stale_steps += 1
                if t - last_safety_print > 2.0:
                    last_safety_print = t
                    print(f"  [SAFETY] sensor data stale (scan {io.age('scan'):.1f} s, odom {io.age('odom'):.1f} s):"
                          f" stopped, agents paused")
            else:
                seq = perception._seen_seq
                step_agent(perception, t, errors)
                if perception._seen_seq != seq:   # SLAM and mapping only on a new scan; odometry accumulates between
                    step_agent(slam, t, errors)
                    step_agent(mapping, t, errors)
                    if depth is not None and locomotion.robot.scan_points() is not None:
                        depth.saw_lidar(locomotion.robot.scan_points(), slam.pose_estimator.pose)
                pz_now = slam.pose_estimator.pose
                wz_now = getattr(io, "imu_wz", 0.0) - getattr(slam, "gyro_bias", 0.0)
                stamp_now = getattr(io, "sensor_stamp", None)
                pose_hist.append((
                    stamp_now if stamp_now is not None else t,
                    pz_now.x + slam.accum_odom_dx,
                    pz_now.y + slam.accum_odom_dy,
                    limo.norm_angle(pz_now.yaw + slam.accum_odom_dyaw),
                    wz_now,
                ))
                if depth is not None:
                    calibrating = t < calib
                    try:
                        dt0 = time.perf_counter()
                        try:
                            depth.step(pz_now, calibrating, t, pose_hist=pose_hist, wz=wz_now)
                        finally:
                            AGENT_MS.setdefault("Depth", []).append((time.perf_counter() - dt0) * 1000.0)
                    except Exception as e:
                        errors["DepthInput"] = errors.get("DepthInput", 0) + 1
                        if errors["DepthInput"] == 1:
                            log_event(agent_log, t, f"  [CAMERA] depth frame failed: {e}")
                    if t - max(depth.last_frame_t, depth.last_msg_t, calib) > 3.0 and t - cam_warn_t > 10.0:
                        cam_warn_t = t
                        log_event(agent_log, t, "  [CAMERA] no depth image for 3 s: low obstacles are not seen now")
                    if not calibrating and not depth.fit_reported:
                        depth.fit_reported = True
                        if depth.fit:
                            log_event(agent_log, t, f"  [CAMERA] floor plane fitted: camera {depth.fit['height_m']:.3f} m above the "
                                      f"floor, tilted {depth.fit['pitch_deg']:+.1f} deg, {depth.fit['inliers']} floor "
                                      f"points, rms {depth.fit['rms_m'] * 1000:.0f} mm")
                        elif depth.cam.rejected:
                            log_event(agent_log, t, f"  [CAMERA] floor fit REJECTED: {depth.cam.rejected['height_m']:.3f} m, "
                                      f"{depth.cam.rejected['pitch_deg']:+.1f} deg is impossible for the mounted camera "
                                      f"({depth.cam.mount_h:.2f} m, {depth.cam.mount_pitch:+.1f} deg); something in front "
                                      f"of the camera or a sloped floor at the start? Using the mounted values.")
                        else:
                            log_event(agent_log, t, f"  [CAMERA] no floor fit (no depth/camera_info, or floor not visible): using profile "
                                      f"values {depth.cam.height_m:.2f} m, {depth.cam.pitch_deg:+.1f} deg - not measured")
                    # Skip expiry when no depth frame was processed recently so stale camera downtime cannot drop marks.
                    if cam_ttl_s > 0 and t - last_cam_expire >= 1.0 and t - depth.last_frame_t <= 2.0:
                        last_cam_expire = t
                        pz_cam = slam.pose_estimator.pose
                        kys, kxs = disk_cells(mapping.grid, pz_cam.x, pz_cam.y, 0.6)
                        keep = np.zeros(depth.layer.L.shape, bool)
                        keep[kys, kxs] = True
                        depth.layer.expire(t, cam_ttl_s, keep_mask=keep)
                    depth.layer.apply(mapping.grid)
                moving.update_map(t, mapping.grid.grid_log_odds, mapping.grid.thresh_occ)
                # Footprint clearing (Nav2 obstacle layer): the robot stands here, so these cells are free. The driven strip
                # is remembered for the recovery rung "clear".
                pz = slam.pose_estimator.pose
                ys, xs = disk_cells(mapping.grid, pz.x, pz.y, 0.12)
                mapping.grid.grid_log_odds[ys, xs] = np.minimum(mapping.grid.grid_log_odds[ys, xs], mapping.grid.l_min)
                if depth is not None:
                    depth.layer.L[ys, xs] = depth.layer.LO
                dys, dxs = disk_cells(mapping.grid, pz.x, pz.y, 0.10)
                driven[dys, dxs] = True
                a = stall["anchor"]
                if a is None or t < calib or math.hypot(pz.x - a[0], pz.y - a[1]) >= 0.25:
                    stall["anchor"] = (pz.x, pz.y, t)
                else:
                    stall["longest_s"] = max(stall["longest_s"], t - a[2])
                # Keep time for the way home: start returning when the time left is what the trip back needs
                # (length of the way home on the map, see return_reserve_s).
                pz = slam.pose_estimator.pose
                need = return_reserve_s(max(math.hypot(pz.x, pz.y), getattr(frontier, "home_len", 0.0)), limo.MAX_V,
                                        driven_m / (t - calib) if t > calib + 40.0 else None)
                frontier.time_left = args.max_time - need - t     # room by room: each room gets a share of this
                if return_started is None and frontier.return_point is not None and t > args.max_time - need:
                    return_started = t
                    frontier.force_return = True
                    man = None
                    log_event(agent_log, t, f"  [RETURN] {args.max_time - t:.0f} s left, {math.hypot(pz.x, pz.y):.1f} m from the start: "
                              f"returning now")
                # End temporary recovery backoff once the robot moves >= 1 m away or 20 s elapse (16 Dec: P4)
                if frontier.temp_return and retreat is not None and (
                        math.hypot(pz.x - retreat[0], pz.y - retreat[1]) >= 1.0 or t - retreat[2] >= 20.0):
                    frontier.temp_return = False
                    retreat = None
                    log_event(agent_log, t, "  [RECOVERY] moved away from where it was stuck: exploring again")
                if step % 20 == 3:              # not in the same step as the path planner (steps 0, 5, 10, 15)
                    if depth is not None:
                        planner_module.LOW_MARKS = (depth.low_cells(), depth.low_marks())
                    step_agent(frontier, t, errors)
                    if frontier.recheck:
                        frontier.recheck = False
                        n = depth.forget_specks(slam.pose_estimator.pose) if depth is not None else 0
                        log_event(agent_log, t, f"  [CAMERA] a door closed on the map: {n} lone camera marks forgotten, looking again")
                if step % 5 == 0 or replan:
                    replan = False
                    step_agent(planning, t, errors)
                robot = locomotion.robot
                q0, q1 = (pose_hist[-2], pose_hist[-1]) if len(pose_hist) > 1 else (pose_hist[-1],) * 2
                od, od_prev = io.odom_pose, bump_odom
                bump_odom = od
                if live_prev and od_prev is not None and bumps.step(
                        t, robot.v_sent, robot.w_sent, math.hypot(od[0] - od_prev[0], od[1] - od_prev[1]), wz_now * period,
                        period, (q1[1], q1[2], q1[3])):
                    log_event(agent_log, t, f"  [BUMP] pushing (v {robot.v_sent:+.2f}, w {robot.w_sent:+.2f}) without moving: "
                              f"something unseen is touching the robot; backing away")
                    # First 10 cm straight back the way it came, then plan around the touched side (run 151556: after
                    # held curves at 141 s and 238 s the next manoeuvre went on forward and touched again 1-3 s later).
                    # Refused for 0.5 s (something behind too), it ends and the manoeuvre planner takes over.
                    man = local_motion.Manoeuvre([("drive", 0.10 if robot.v_sent < -0.04 else -0.10)], pz.x, pz.y, pz.yaw)
                    robot.blocked_s = 0.0
                # The planner sees bumps too, but only while they are kept: a person's foot must not close a doorway.
                mapping.contact_cells = {mapping.grid.world_to_grid(bx_, by_) for bx_, by_, _ in bumps.points}
                live = drive and t >= calib and not getattr(frontier, "returned", False)
                live_prev = live
                waiting = 0.0 < robot.waiting_s <= limo.WAIT_S      # for a person: neither a blockage nor a stall
                if waiting:
                    last_wait = t
                if step % 5 == 2 and room_to_turn(robot.near_points()):
                    roomy = (pz.x, pz.y)               # the last place it could turn in: backing out leads there
                if math.hypot(pz.x - stall["anchor"][0], pz.y - stall["anchor"][1]) < 1e-9 and man is None:
                    man_tries = 0                      # real progress since the last manoeuvre
                if live and man is None and recovery.action is None and t >= man_wait and (
                        robot.blocked_s >= 0.6 or getattr(frontier, "boxed_in", False) or (
                            planning.current_path and t - max(stall["anchor"][2], last_wait) >= 6.0)):
                    tgt = path_target(planning.current_path, bus.get_latest("frontier/target"), pz)
                    # Nothing can be reached from here, or the last plans led nowhere: get to a place with room to turn.
                    back_out = getattr(frontier, "boxed_in", False) or t < man_back_until or (
                        tgt is None and robot.blocked_s > 0.0)
                    if back_out:
                        tgt = back_out_target(roomy, pz)
                    seen = seen_floor_window(mapping.grid, driven, pz)
                    plan = lambda: [] if tgt is None else local_motion.plan_manoeuvre(
                        np.vstack([robot.near_points(), map_points_near(1.2)]), tgt, seen, back_out)
                    moves = plan()
                    if not moves and bumps.points:
                        bumps.drop_guesses(t)          # where it was touched once is a guess: do not let it lock the robot in
                        moves = plan()
                    if moves and moves[-1][0] == "drive" and moves[-1][1] > 0.15:
                        moves[-1] = ("drive", 0.15)    # open floor from there on: back to normal path following
                    man_wait = t + 1.0
                    man_tries += 1
                    man_spots = [q for q in man_spots if t - q[0] < 40.0 and math.hypot(q[1] - pz.x, q[2] - pz.y) < 1.0]
                    if moves and len(man_spots) >= 2 and not getattr(frontier, "force_return", False):
                        man_spots, moves = [], []      # third time here (run 112426: 3 in 10 s among chairs)
                        man_wait = t + 2.0
                        log_event(agent_log, t, "  [MANOEUVRE] three manoeuvres here without getting through: another target")
                        bus.publish("mission/event", MissionEventMsg(timestamp=t, event_type="ROBOT_STUCK",
                                                                     details={"x": pz.x, "y": pz.y}))
                        planning.current_path, planning.last_planned_goal = [], None
                        gave_up.append((t, pz.x, pz.y))
                    elif moves and man_tries <= 5:
                        man_spots.append((t, pz.x, pz.y))
                        man_count += 1
                        man = local_motion.Manoeuvre(moves, pz.x, pz.y, pz.yaw)
                        log_event(agent_log, t, "  [MANOEUVRE] " + ", ".join(
                            f"drive {a:+.2f} m" if k == "drive" else f"{k} {math.degrees(a):+.0f} deg" for k, a in moves))
                    elif tgt is not None:
                        man_fail += 1
                        man_tries, man_wait, man_back_until = 0, t + 2.0, t + 12.0
                        near = lambda q: 0 if q is None or len(q) == 0 else int(np.count_nonzero(np.maximum(
                            np.abs(q[:, 0]) - local_motion.HL, np.abs(q[:, 1]) - local_motion.HW) < 0.15))
                        log_event(agent_log, t, "  [MANOEUVRE] no way towards this target from here: choosing another "
                                  f"(points within 15 cm of the body: lidar {near(robot.scan_points())}, camera "
                                  f"{near(robot.extra_points() if robot.extra_points else None)}, map and bump marks "
                                  f"{near(map_points_near(1.2))}, bump marks kept {len(bumps.points)})")
                        bus.publish("mission/event", MissionEventMsg(timestamp=t, event_type="ROBOT_STUCK",
                                                                     details={"x": pz.x, "y": pz.y}))
                        gave_up.append((t, pz.x, pz.y))
                    # Targets given up twice in one place: the next target leads out the same way (run 134742: 14 give-ups in
                    # 120 s among office chairs). Back off along the way it came in, as the way home does, then explore again.
                    gave_up = [q for q in gave_up if t - q[0] < 60.0 and math.hypot(q[1] - pz.x, q[2] - pz.y) < 1.0]
                    if len(gave_up) >= 2 and not frontier.temp_return and not getattr(frontier, "force_return", False):
                        gave_up, man = [], None
                        frontier.temp_return = True
                        retreat = (pz.x, pz.y, t)
                        if hasattr(frontier, "stuck_at"):
                            frontier.stuck_at.append((pz.x, pz.y))     # no room or target here again this run
                        log_event(agent_log, t, "  [RECOVERY] targets given up twice here: backing off along the way it came for "
                                  "up to 20 s, then exploring again")
                if live and not started:
                    started = True
                    ahead = local_motion.straight_start(robot.near_points())
                    if ahead > 0.0:
                        man = local_motion.Manoeuvre([("drive", ahead)], pz.x, pz.y, pz.yaw)
                        log_event(agent_log, t, f"  [START] {ahead:.2f} m straight ahead first: the lidar has not seen beside the rear yet")
                act = recovery.step(t, pz.x, pz.y, active=live) if man is None else None
                if act == "clear":
                    n = recovery_clear(mapping.grid, depth, frontier, driven, pz, t=t)
                    log_event(agent_log, t, f"  [RECOVERY] no progress for 10 s: driven floor marked free, {n} nearby marks forgotten, "
                              f"failed targets forgiven; replanning")
                elif act == "return":
                    frontier.temp_return = True
                    retreat = (pz.x, pz.y, t)
                    log_event(agent_log, t, "  [RECOVERY] still stuck after clear and spin: backing off along the way home for up to "
                              "20 s")
                elif recovery.fired == "spin":
                    log_event(agent_log, t, "  [RECOVERY] still no progress: turning once round to look again")
                if man is not None:
                    q = pose_hist[-1]
                    cmd = man.step(q[1], q[2], q[3], robot.refused and not waiting)
                    if cmd is None or man.refused_s >= 0.5:
                        man = None
                        robot.blocked_s = 0.0
                        robot.stop_motors()
                        locomotion.stuck_ticks, locomotion.waypoints, locomotion.wp_idx = 0, [], 0
                        planning.current_path, planning.last_planned_goal = [], None    # plan afresh from here
                        replan = True
                        recovery.anchor = (pz.x, pz.y, t)
                    else:
                        robot.drive(*cmd, margin=local_motion.EXEC_MARGIN)
                    locomotion.publish_odometry_only(t, "MANOEUVRE")
                elif act == "spin":
                    locomotion.robot.turn_in_place(SPIN_W)
                    locomotion.publish_odometry_only(t)
                else:
                    step_agent(locomotion, t, errors)
                if step % 10 == 0:
                    step_agent(supervisor, t, errors)
                # The map and camera marks as the robot knew them, every MAP_EVERY_S: decisions can be replayed later
                # (run limo_20261230_144914 kept only the final map, so the choice of targets under tables could not be).
                if t - last_map_save >= MAP_EVERY_S:
                    last_map_save = t
                    os.makedirs(os.path.join(run_dir, "maps"), exist_ok=True)
                    np.savez_compressed(os.path.join(run_dir, "maps", f"{t:06.0f}.npz"), t=t,
                                        occupancy=mapping.grid.grid_log_odds.astype(np.float16),
                                        camera=(depth.layer.L if depth is not None else np.zeros(1)).astype(np.float16))
                p = bus.get_latest("pose/slam")
                if p is not None and io.odom_pose is not None:
                    rows.append((round(t, 3), p.x, p.y, p.yaw, *io.odom_pose, locomotion.state_str))
                    if prev_odom is not None:
                        driven_m += math.hypot(io.odom_pose[0] - prev_odom[0], io.odom_pose[1] - prev_odom[1])
                    prev_odom = io.odom_pose
                    cam = getattr(io, "camera", None)
                    if args.snapshot_every_m > 0 and cam is not None and (
                            not snaps or driven_m - snaps[-1][1] >= args.snapshot_every_m):
                        from core.live_view import image_to_bgr
                        img = image_to_bgr(cam)
                        if img is not None:
                            import cv2
                            os.makedirs(snap_dir, exist_ok=True)
                            name = f"{len(snaps):04d}.jpg"
                            cv2.imwrite(os.path.join(snap_dir, name), img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                            if depth is not None and depth.msg is not None:   # raw depth (16-bit PNG, mm) for offline study
                                dm = depth_to_metres(depth.msg.data, depth.msg.height, depth.msg.width, depth.msg.step,
                                                     depth.msg.encoding)
                                if dm is not None:
                                    cv2.imwrite(os.path.join(snap_dir, f"{len(snaps):04d}_depth.png"),
                                                np.clip(np.nan_to_num(dm) * 1000.0, 0, 65535).astype(np.uint16))
                            snaps.append((round(t, 2), round(driven_m, 2), round(p.x, 3), round(p.y, 3),
                                          round(p.yaw, 3), name))
                if t - last_status > 1.0:
                    last_status = t
                    m = measurements(locomotion.robot, depth, mapping.grid, rows, driven_m, slam.pose_estimator.pose)
                    tgt = bus.get_latest("frontier/target")
                    goal = "returning to start" if return_started is not None or (frontier.state == "MISSION_COMPLETE" and not frontier.keep_exploring) \
                        else "backing off after being stuck" if frontier.temp_return else (f"exploring, target ({tgt.target_wx:+.1f}, {tgt.target_wy:+.1f})" if tgt else "exploring")
                    status.clear()
                    status.update({"run": run_id, "t_s": round(t), "goal": goal, "motion": locomotion.state_str,
                                   **m, "cmd": f"v {io.last_cmd[0]:.2f} m/s, w {io.last_cmd[1]:+.2f} rad/s",
                                   "safety_stops": locomotion.robot.safety_stops,
                                   "camera_image_age_s": (round(time.monotonic() - io.camera_t, 1)
                                                          if getattr(io, "camera_t", None) else "no image")})
                    info_lines[:] = [f"t {t:.0f} s | {goal} | driven {m['driven_m']} m | mapped free {m['mapped_m2']} m2"
                                     f" | visited {m['visited_m2']} m2 | camera obstacle cells {m['camera_cells']}"]
                if t - last_print > 5.0:
                    last_print = t
                    st = status
                    print(f"  t={t:4.0f}s {st.get('goal', '')} | pose {st.get('pose', '')} | driven {st.get('driven_m')} m"
                          f" | mapped {st.get('mapped_m2')} m2, visited {st.get('visited_m2')} m2\n"
                          f"         nearest: lidar {st.get('nearest_lidar')}, camera {st.get('nearest_camera')}"
                          f" | {st.get('motion')} {st.get('cmd')} | stops {st.get('safety_stops')}", flush=True)
            loop_ms.append((time.perf_counter() - tick0) * 1000.0)
            step += 1
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                overruns += 1
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        end_reason = "stopped with Ctrl+C"
    finally:
        io.stop()
        spin(io, rclpy, 5)
        p = bus.get_latest("pose/slam")
        lm = np.array(loop_ms) if loop_ms else np.array([0.0])
        summary = {
            "run_id": run_id, "end_reason": end_reason, "duration_s": round(time.monotonic() - t0, 1),
            "steps": step, "loop_ms_p50": round(float(np.percentile(lm, 50)), 1),
            "loop_ms_p95": round(float(np.percentile(lm, 95)), 1), "loop_overruns": overruns,
            "stale_sensor_steps": stale_steps, "agent_errors": errors,
            "agent_error_counts": {a.name: a.error_count for a in agents},
            "final_estimate": [round(p.x, 3), round(p.y, 3), round(p.yaw, 3)] if p else None,
            "final_odometry": [round(v, 3) for v in io.odom_pose] if io.odom_pose else None,
            "returned_to_start": bool(getattr(frontier, "returned", False)),
            "distance_from_start_estimate_m": round(math.hypot(p.x, p.y), 3) if p else None,
            "explored_pct": round(bus.get_latest("map/grid").explored_pct, 1) if bus.get_latest("map/grid") else None,
            "free_area_m2": round(float(np.count_nonzero(
                mapping.grid.grid_log_odds <= mapping.grid.thresh_free)) * GRID_RES ** 2, 1),
            "loop_closures": len(slam.pose_estimator.loop_manager.loop_closures),
            "safety_stops": locomotion.robot.safety_stops,
            "driven_m_odometry": round(driven_m, 2),
            "visited_area_m2": round(__import__("core.live_view", fromlist=["x"]).visited_area_m2(
                mapping.grid, [(r[1], r[2]) for r in rows[::10]]), 1),
            "return_started_s": round(return_started, 1) if return_started is not None else None,
            "return_mode": frontier.return_mode,
            "camera": None if depth is None else {
                "frames_used": depth.frames, "floor_fit": depth.fit, "floor_fit_rejected": depth.cam.rejected,
                "height_m_used": round(depth.cam.height_m, 3), "pitch_deg_used": round(depth.cam.pitch_deg, 1),
                "obstacle_cells": int(np.count_nonzero(depth.layer.occupied())),
                "skipped_turning": depth.skipped_turning},
            "camera_intrinsics": None if depth is None else depth.cam.K,
            "scan_match": {"updates": getattr(slam.pose_estimator, "updates_n", None),
                           "accepted": getattr(slam.pose_estimator, "accepted_n", None)},
            "covered_m2": round(getattr(frontier, "covered_m2", 0.0), 1),
            "agent_ms_p95": {k: round(float(np.percentile(v, 95)), 1) for k, v in AGENT_MS.items() if v},
            "snapshots": len(snaps),
            "recoveries": recovery.log,
            "bumps": bumps.count,
            "waits_for_people": locomotion.robot.waits,
            "manoeuvres": man_count,
            "manoeuvres_failed": man_fail,
            "longest_stall_s": round(stall["longest_s"], 1),
        }
        status["state"] = "finished: " + end_reason
        try:
            save_results(run_dir, agents, rows, summary, depth)
            if snaps:
                with open(os.path.join(run_dir, "snapshots", "index.csv"), "w", encoding="utf-8") as f:
                    f.write("t_s,driven_m,est_x_m,est_y_m,est_yaw_rad,file\n")
                    f.writelines(",".join(map(str, r)) + "\n" for r in snaps)
            agent_log.close()
            if bag is not None:
                bag.send_signal(signal.SIGINT)
                try:
                    bag.wait(timeout=10)
                except BaseException:   # also a second Ctrl+C (robot 16 Dec: it aborted the program here)
                    bag.kill()
            print(f"  [DONE] {end_reason}. Results in {run_dir}")
            print("  " + json.dumps({k: summary[k] for k in ("duration_s", "returned_to_start", "driven_m_odometry",
                                                             "free_area_m2", "visited_area_m2", "safety_stops",
                                                             "longest_stall_s", "recoveries",
                                                             "loop_ms_p95", "agent_errors")}))
        finally:
            if view is not None:
                live_view.stop(view)
            io.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
