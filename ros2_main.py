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
from agents.lidar_perception_agent import LidarPerceptionAgent
from core import limo
from core.depth import DepthObstacles, CameraLayer, depth_to_metres, filter_near_lidar
from core.recovery import Recovery, SPIN_W
from core import planner as planner_module

ROOT = os.path.dirname(os.path.abspath(__file__))
GRID_RES = 0.05
STALE_S = 0.5          # no /scan or /odom for this long: stop the robot and pause the agents
SENSOR_WAIT_S = 15.0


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
    est = slam.pose_estimator
    for key, attr, cast in (("manhattan_gain", "manhattan_gain", float),
                            ("submap_keyframes", "submap_keyframes", int),
                            ("icp_yaw_weight", "icp_yaw_weight", float)):
        if key in profile:
            setattr(est, attr, cast(profile[key]))
    mapping = MappingAgent(bus, -h, h, -h, h, resolution=GRID_RES)
    mapping.ray_sample_rate = 1
    frontier = FrontierAgent(bus, grid_ref=mapping.grid)
    planning = PlanningAgent(bus, grid_ref=mapping.grid)
    robot = limo.LimoRobot(io, yaw_offset=math.radians(args.lidar_yaw_offset_deg))
    locomotion = LocomotionAgent(bus, robot_driver=robot)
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


def return_reserve_s(dist_m, max_v):
    """Time reserve for return home: ~25% longer path at the speed cap plus 15 s for turns."""
    return 15.0 + 1.25 * dist_m / max(0.05, max_v)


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


class DepthInput:
    """Depth camera -> camera obstacle layer of the map (core/depth.py). Fed from the ROS callbacks, stepped by the loop."""

    def __init__(self, profile, grid):
        self.cam = DepthObstacles(cam_x=float(profile.get("camera_x_m", 0.10)),
                                  height_m=float(profile.get("camera_height_m", 0.15)),
                                  pitch_deg=float(profile.get("camera_pitch_deg", 0.0)),
                                  max_range=float(profile.get("camera_max_range_m", 1.8)))
        self.cam_near_lidar_m = float(profile.get("camera_near_lidar_m", 0.10))
        self.layer = CameraLayer(grid.grid_log_odds.shape)
        self.grid = grid
        self.msg, self.seq, self.done_seq = None, 0, 0
        self.frames = 0
        self.last_frame_t = -1e9
        self.fit = None                 # floor fit result (camera height and tilt measured at start)
        self.last_obstacles = 0         # obstacle pixels (sampled) in the last frame
        self._near = (None, -1)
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
        self.layer.update(self.grid, obs_w, to_w(floor), t=t)
        self.last_frame_t = t
        return True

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
        ys, xs = np.nonzero(self.layer.occupied()[y0:cy + r + 1, x0:cx + r + 1])
        wx, wy = (xs + x0 + 0.5) * g.res + g.x_min, (ys + y0 + 0.5) * g.res + g.y_min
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


def _robot_points(robot):
    """Combined robot-frame lidar and camera obstacle points for escape direction checks."""
    extra = robot.extra_points() if robot.extra_points is not None else None
    pts = [q for q in (robot.scan_points(), extra) if q is not None and len(q)]
    return np.vstack(pts) if pts else np.zeros((0, 2))


def route_agent_prints(log_path):
    """Agents' own messages go to agent_log.txt (all of them, with time); the terminal keeps the decisions and
    warnings, not the periodic statistics lines that hid them."""
    log = open(log_path, "a", encoding="utf-8")
    t0 = time.monotonic()
    quiet = ("[MAPPING] Grid:", "Knowledge Graph:", "] State:", "[SLAM", "A* Path computed", "Detected new object",
             "Proximity safety envelope")

    def agent_print(*a, **k):
        line = " ".join(str(x) for x in a)
        log.write(f"{time.monotonic() - t0:9.2f} {line.strip()}\n")
        log.flush()
        if not any(q in line for q in quiet):
            builtins.print(*a, **k)

    import agents as pkg
    for name in ("slam_agent", "mapping_agent", "frontier_agent", "planning_agent", "locomotion_agent",
                 "supervisor_agent", "base", "lidar_perception_agent"):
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
    return live_view.render_map(mapping.grid, depth.layer.occupied() if depth else None, (p.x, p.y, p.yaw), trail,
                                list(planning.current_path or []), info_lines=info_lines)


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


def step_escape(escape, pz, pts, t, robot):
    """Run one tick of LOOK_AND_GO; aborts early after 2.5 s with no motion/turn so Recovery can act."""
    px0, py0, pyaw0, pt0 = escape["prog"]
    if math.hypot(pz.x - px0, pz.y - py0) >= 0.03 or abs(limo.norm_angle(pz.yaw - pyaw0)) >= 0.05:
        escape["prog"] = (pz.x, pz.y, pz.yaw, t)
        pt0 = t
    err = limo.norm_angle(escape["target_yaw"] - pz.yaw)
    aligned = abs(err) <= math.radians(10.0)
    moved = math.hypot(pz.x - escape["start"][0], pz.y - escape["start"][1])
    if (not aligned) and (t - pt0 >= 2.0) and not escape["tried_fwd"] and limo.clear_straight_ahead(pts):
        escape["target_yaw"] = pz.yaw
        escape["drive"] = True
        escape["tried_fwd"] = True
        escape["prog"] = (pz.x, pz.y, pz.yaw, t)
        err, aligned = 0.0, True
    done = (t - escape["t0"] >= 10.0
            or (t - pt0 >= 2.5)
            or (escape["drive"] and moved >= 0.8)
            or (aligned and (not escape["drive"] or limo.blocked_ahead(pts))))
    if done:
        robot.stop_motors()
    elif not aligned:
        robot.turn_in_place(0.6 if err > 0.0 else -0.6)
    elif escape["drive"]:
        robot.drive_straight(0.10)
    return done, moved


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
    agent_log = route_agent_prints(os.path.join(run_dir, "agent_log.txt"))
    bag = None
    if args.record:
        bag = subprocess.Popen(["ros2", "bag", "record", "-o", os.path.join(run_dir, "bag"), args.scan_topic,
                                args.odom_topic, args.imu_topic, args.cmd_topic, "/tf", "/tf_static"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"  Recording raw sensor data to {os.path.join(run_dir, 'bag')}")
    recovery = Recovery()
    driven = np.zeros(mapping.grid.grid_log_odds.shape, bool)   # floor the robot's body has been on
    planner_module.PASSABLE = driven   # the planner and the frontier's reachability treat it as passable

    def map_points_near():
        """Occupied map cells (lidar or camera) within 0.30 m, in the robot frame: what a turn on the spot could clip,
        including what is behind the robot where the lidar cannot see."""
        pz = slam.pose_estimator.pose
        ys, xs = disk_cells(mapping.grid, pz.x, pz.y, 0.30)
        wx = (xs + 0.5) * mapping.grid.res + mapping.grid.x_min - pz.x
        wy = (ys + 0.5) * mapping.grid.res + mapping.grid.y_min - pz.y
        c, s_ = math.cos(pz.yaw), math.sin(pz.yaw)
        bx, by = wx * c + wy * s_, -wx * s_ + wy * c
        # Lidar marks only where the lidar is blind (behind, |bearing| > 105 deg); in its view the live scan decides.
        # Mock 16 Dec: marks 0.20 m ahead left by a passing person (too close for the lidar to clear) boxed it in.
        occ = (mapping.grid.grid_log_odds[ys, xs] > mapping.grid.thresh_occ) & (np.abs(np.arctan2(by, bx)) > np.radians(105))
        if depth is not None:
            occ |= depth.layer.occupied()[ys, xs]   # camera memory: low objects the lidar never sees
        if not np.any(occ):
            return None
        return np.column_stack([bx[occ], by[occ]])

    locomotion.robot.map_points = map_points_near

    def rear_clear_now():
        """True when the strip 0.10..0.35 m behind the robot (body width + 0.04 m each side) is driven floor with no
        occupied cell in the lidar grid or camera layer (run limo_20261217_131439)."""
        pz = slam.pose_estimator.pose
        ys, xs = disk_cells(mapping.grid, pz.x, pz.y, 0.42)
        if len(xs) == 0:
            return False
        wx = (xs + 0.5) * mapping.grid.res + mapping.grid.x_min - pz.x
        wy = (ys + 0.5) * mapping.grid.res + mapping.grid.y_min - pz.y
        c, s_ = math.cos(pz.yaw), math.sin(pz.yaw)
        bx, by = wx * c + wy * s_, -wx * s_ + wy * c
        in_len = (bx >= -0.35) & (bx <= -0.10)
        core = in_len & (np.abs(by) <= 0.08)
        strip = in_len & (np.abs(by) <= limo.HALF_WIDTH + 0.04)
        if not np.any(core) or not np.all(driven[ys[core], xs[core]]):
            return False
        occ = mapping.grid.grid_log_odds[ys[strip], xs[strip]] > mapping.grid.thresh_occ
        if depth is not None:
            occ |= depth.layer.occupied()[ys[strip], xs[strip]]
        return not bool(np.any(occ))

    locomotion.robot.rear_clear = rear_clear_now
    stall = {"anchor": None, "longest_s": 0.0}
    snaps = []
    status = {"run": run_id, "state": "starting"}
    info_lines = []
    if args.view_port:
        from core import live_view
        try:
            live_view.start(args.view_port, lambda: map_image(agents, rows, depth, info_lines),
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
    from core import planner as _planner
    _planner.warmup()
    t0 = time.monotonic()
    next_tick = t0
    last_print = last_safety_print = last_status = -1e9
    cam_ttl_s = float(profile.get("camera_mark_ttl_s", 0))
    last_cam_expire = 0.0
    driven_m, prev_odom, return_started, retreat = 0.0, None, None, None
    escape = None
    last_escape_end = -1e9
    escapes = 0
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
                # (~25 % longer than straight-line distance at the speed cap, plus 15 s for turns).
                pz = slam.pose_estimator.pose
                need = return_reserve_s(math.hypot(pz.x, pz.y), limo.MAX_V)
                if return_started is None and frontier.return_point is not None and t > args.max_time - need:
                    return_started = t
                    frontier.force_return = True
                    log_event(agent_log, t, f"  [RETURN] {args.max_time - t:.0f} s left, {math.hypot(pz.x, pz.y):.1f} m from the start: "
                              f"returning now")
                # End temporary recovery backoff once the robot moves >= 1 m away or 20 s elapse (16 Dec: P4)
                if frontier.temp_return and retreat is not None and (
                        math.hypot(pz.x - retreat[0], pz.y - retreat[1]) >= 1.0 or t - retreat[2] >= 20.0):
                    frontier.temp_return = False
                    retreat = None
                    log_event(agent_log, t, "  [RECOVERY] moved away from where it was stuck: exploring again")
                if step % 20 == 0:
                    step_agent(frontier, t, errors)
                if step % 5 == 0:
                    step_agent(planning, t, errors)
                # Trigger look-and-go at 5 s before recovery's 10 s clear so the robot leaves pockets on its own.
                if (drive and t >= calib and not getattr(frontier, "returned", False)
                        and escape is None and recovery.action is None
                        and t - stall["anchor"][2] >= 5.0 and t - last_escape_end >= 10.0):
                    pts = _robot_points(locomotion.robot)
                    tgt = bus.get_latest("frontier/target")
                    goal_deg = math.degrees(limo.norm_angle(
                        math.atan2(tgt.target_wy - pz.y, tgt.target_wx - pz.x) - pz.yaw)) if tgt is not None else 0.0
                    b, free = limo.pick_escape_bearing(pts, goal_deg)
                    esc_drive = b is not None
                    if not esc_drive:
                        d_pos, d_neg = limo.free_distances(pts, [90.0, -90.0])
                        b = 90.0 if d_pos >= d_neg else -90.0
                        free = float(max(d_pos, d_neg))
                    escape = {"target_yaw": limo.norm_angle(pz.yaw + math.radians(b)),
                              "start": (pz.x, pz.y), "t0": t, "drive": esc_drive,
                              "prog": (pz.x, pz.y, pz.yaw, t), "tried_fwd": False}
                    escapes += 1
                    log_event(agent_log, t, f"  [ESCAPE] stuck 5 s: turning to {b:+.0f} deg ({free:.1f} m free)"
                              f"{' and driving' if esc_drive else ', looking again'}")
                act = recovery.step(t, pz.x, pz.y,
                                    active=drive and t >= calib and not getattr(frontier, "returned", False))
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
                    escape = None
                    log_event(agent_log, t, "  [RECOVERY] still no progress: turning once round to look again")
                if escape is not None:
                    done, moved = step_escape(escape, pz, _robot_points(locomotion.robot), t, locomotion.robot)
                    locomotion.publish_odometry_only(t, "LOOK_AND_GO")
                    locomotion.state_str = "LOOK_AND_GO"
                    if done:
                        if moved >= 0.25:
                            stall["anchor"] = (pz.x, pz.y, t)
                        old_tgt = getattr(frontier, "committed_target", None)
                        frontier.committed_target = None
                        if old_tgt is not None and hasattr(frontier, "failed_places"):
                            fg = getattr(frontier, "grid", None) or mapping.grid
                            wx, wy = fg.grid_to_world(int(old_tgt[0]), int(old_tgt[1]))
                            frontier.failed_places.add("fail", wx, wy, t=t)
                        log_event(agent_log, t, f"  [ESCAPE] done: moved {moved:.2f} m")
                        escape = None
                        last_escape_end = t
                elif act == "spin":
                    locomotion.robot.turn_in_place(SPIN_W)
                    locomotion.publish_odometry_only(t)
                else:
                    step_agent(locomotion, t, errors)
                if step % 10 == 0:
                    step_agent(supervisor, t, errors)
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
                            snaps.append((round(t, 2), round(driven_m, 2), round(p.x, 3), round(p.y, 3),
                                          round(p.yaw, 3), name))
                if t - last_status > 1.0:
                    last_status = t
                    m = measurements(locomotion.robot, depth, mapping.grid, rows, driven_m, slam.pose_estimator.pose)
                    tgt = bus.get_latest("frontier/target")
                    goal = "returning to start" if return_started is not None or frontier.temp_return or (frontier.state == "MISSION_COMPLETE" and not frontier.keep_exploring) \
                        else (f"exploring, target ({tgt.target_wx:+.1f}, {tgt.target_wy:+.1f})" if tgt else "exploring")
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
            "agent_ms_p95": {k: round(float(np.percentile(v, 95)), 1) for k, v in AGENT_MS.items() if v},
            "snapshots": len(snaps),
            "recoveries": recovery.log,
            "escapes": escapes,
            "turns_edged_clear": locomotion.robot.turn_blocks,
            "reverse_steps": locomotion.robot.reverse_steps,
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
            io.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
