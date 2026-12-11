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
    # Clearance from obstacles to the robot's centre. The planner default (0.20 m) was set for the small quadruped; the
    # LIMO's half-diagonal is 0.195 m (322 x 220 mm), so it needs more.
    cells = int(round(float(profile.get("clearance_m", 0.30)) / GRID_RES))
    planner_module.CLEARANCE_CELLS = cells
    frontier.room_sweep = bool(profile.get("room_sweep", True))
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


def step_agent(agent, t, errors):
    try:
        agent.step(t)
    except Exception as e:   # contain any agent failure; the loop keeps the robot stopped or moving safely
        agent.handle_error(e)
        errors[agent.name] = errors.get(agent.name, 0) + 1


def map_image(agents, rows):
    slam, mapping, planning = agents[1], agents[2], agents[4]
    p = slam.pose_estimator.pose
    trail = [(r[1], r[2]) for r in rows[::10]]
    return mapping.grid.to_debug_image((p.x, p.y), p.yaw, path=list(planning.current_path or []), trajectory=trail)


def save_results(run_dir, agents, rows, summary):
    perception, slam, mapping, frontier, planning, locomotion, supervisor = agents
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, "trajectory.csv"), "w", encoding="utf-8") as f:
        f.write("t_s,est_x_m,est_y_m,est_yaw_rad,odom_x_m,odom_y_m,odom_yaw_rad,state\n")
        for r in rows:
            f.write(",".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in r) + "\n")
    np.save(os.path.join(run_dir, "occupancy_log_odds.npy"), mapping.grid.grid_log_odds)
    try:
        import cv2
        cv2.imwrite(os.path.join(run_dir, "map.png"), map_image(agents, rows))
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
                    help="camera image shown on the web page only (not used for mapping); '' = off")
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
        io.create_subscription(Image, args.camera_topic, lambda m: setattr(io, "camera", m), qos_profile_sensor_data)
    status = {"run": run_id, "state": "starting"}
    if args.view_port:
        from core import live_view
        try:
            live_view.start(args.view_port, lambda: map_image(agents, rows), lambda: getattr(io, "camera", None),
                            lambda: status)
            print(f"  Live map: http://<robot-ip>:{args.view_port}  (robot IP: hostname -I)")
        except OSError as e:
            print(f"  [WARN] live map not started on port {args.view_port}: {e}")
    calib = float(profile.get("gyro_calibration_s", 0.0))
    if calib > 0:
        print(f"  Calibrating the gyro for {calib:.0f} s: keep the robot still.")

    def _stop_on_signal(signum, frame):   # SSH closed (SIGHUP) or kill (SIGTERM): stop and save like Ctrl+C
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, _stop_on_signal)

    period = 1.0 / args.rate
    errors, rows, loop_ms = {}, [], []
    step, stale_steps, overruns = 0, 0, 0
    end_reason = "interrupted"
    t0 = time.monotonic()
    next_tick = t0
    last_print = last_safety_print = last_status = -1e9
    try:
        while True:
            spin(io, rclpy)
            t = time.monotonic() - t0
            if t > args.max_time:
                end_reason = f"mission time {args.max_time:.0f} s reached"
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
                if step % 10 == 0:
                    step_agent(frontier, t, errors)
                if step % 5 == 0:
                    step_agent(planning, t, errors)
                step_agent(locomotion, t, errors)
                if step % 10 == 0:
                    step_agent(supervisor, t, errors)
                p = bus.get_latest("pose/slam")
                if p is not None and io.odom_pose is not None:
                    rows.append((round(t, 3), p.x, p.y, p.yaw, *io.odom_pose, locomotion.state_str))
                if t - last_status > 1.0:
                    last_status = t
                    g = bus.get_latest("map/grid")
                    status.update({"t_s": round(t), "state": locomotion.state_str,
                                   "frontier": getattr(frontier, "state", "-"),
                                   "pose": f"({p.x if p else 0:+.2f}, {p.y if p else 0:+.2f}, "
                                           f"{math.degrees(p.yaw) if p else 0:+.0f} deg)",
                                   "mapped_m2": round(float(np.count_nonzero(
                                       mapping.grid.grid_log_odds <= mapping.grid.thresh_free)) * GRID_RES ** 2, 1),
                                   "safety_stops": locomotion.robot.safety_stops})
                if t - last_print > 5.0:
                    last_print = t
                    g = bus.get_latest("map/grid")
                    print(f"  t={t:5.0f}s  pose ({p.x if p else 0:+.2f}, {p.y if p else 0:+.2f}, "
                          f"{math.degrees(p.yaw) if p else 0:+.0f} deg)  {locomotion.state_str:<12} "
                          f"frontier {getattr(frontier, 'state', '-'):<20} mapped {status.get('mapped_m2', 0):5.1f} m2  "
                          f"cmd v={io.last_cmd[0]:.2f} w={io.last_cmd[1]:+.2f}", flush=True)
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
        }
        status["state"] = "finished: " + end_reason
        try:
            save_results(run_dir, agents, rows, summary)
            print(f"  [DONE] {end_reason}. Results in {run_dir}")
            print("  " + json.dumps({k: summary[k] for k in ("duration_s", "loop_ms_p50", "loop_ms_p95",
                                                             "loop_overruns", "agent_errors", "returned_to_start")}))
        finally:
            io.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
