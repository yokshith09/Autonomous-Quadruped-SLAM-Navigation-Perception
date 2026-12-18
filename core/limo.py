"""AgileX LIMO Pro over ROS 2 Foxy: the robot interface LocomotionAgent uses (same methods as core.robot.LizardRobot).

Sensors come from the robot's own drivers (`ros2 launch limo_bringup limo_start.launch.py`): /scan (YDLIDAR T-mini Pro,
220 deg field of view measured on the robot), /odom (wheel odometry), /imu (HI226). Motion goes out on /cmd_vel. Nothing here reads a simulator.
The maths is plain Python/NumPy so it can be tested without ROS; rclpy is imported only in make_io().
"""
from collections import deque
import math
import time

import numpy as np

from core.robot import norm_angle

V_PER_CMD = 0.25   # m/s per unit locomotion command (WALK_CMD 0.75 -> 0.19 m/s, AVOID 0.70 -> 0.175 m/s)
MAX_V = 0.20       # hard linear speed cap, m/s (ros2_main --max-speed)
MAX_W = 0.8        # hard turn-rate cap, rad/s
TURN_GAIN = 1.5    # rad/s per rad of heading error
HEADING_DEADBAND = 0.03
LIDAR_Z = 0.10     # height given to lidar points: inside both perception bands (0.04-0.20 map, 0.04-0.60 scan)
SELF_MASK_M = 0.10 # lidar returns closer than this are the robot itself (ros2_main --self-mask-m; check with --check)
HALF_LENGTH, HALF_WIDTH = 0.161, 0.110   # LIMO Pro body 322 x 220 mm, centred on base_link
STOP_AHEAD_M = 0.12  # forward motion is refused while anything is this close in front of the bumper
STOP_SIDE_M = 0.04   # ... within the body width plus this on each side
SWEEP_R = 0.21       # corners sweep a 0.195 m circle when the robot turns on the spot (+ 1.5 cm)
EDGE_V = 0.06        # m/s used to move clear of something inside the sweep circle before turning
EDGE_S = 2.0         # keep one edging direction this long (no back-and-forth along a wall)
EDGE_SIDE_M = 0.01   # driving straight only needs the body width; used only for slow pinned escape (normal keeps STOP_SIDE_M)
REVERSE_V = 0.05     # m/s used to back up along the driven path when pinned (run limo_20261217_131439)
REVERSE_MAX_M = 0.30 # maximum reverse distance per escape before stopping
REVERSE_TOTAL_MAX_M = 1.0  # total reverse cap within REVERSE_WINDOW_S so the robot cannot shuffle back and forth
REVERSE_WINDOW_S = 60.0


TURN_AWAY_W = 0.6    # rad/s used when the bumper stops forward motion and nothing asks for a turn
TURN_AWAY_S = 1.5    # held (while still blocked) up to this long, so the heading controller does not undo it


def turn_clear(points, w, look_deg=30.0):
    """True when turning on the spot at sign(w) for the next look_deg keeps every point outside the body (+1 cm).
    Robot run limo_20261216 (d52fddc): an obstacle 0.17 m front-left blocked every turn, although turning right moves
    the body away from it, and the robot stood 90 s."""
    if points is None or len(points) == 0:
        return True
    hl, hw = HALF_LENGTH + 0.01, HALF_WIDTH + 0.01
    now_in = (np.abs(points[:, 0]) < hl) & (np.abs(points[:, 1]) < hw)
    p = points[~now_in & (np.hypot(points[:, 0], points[:, 1]) < SWEEP_R)]   # under the robot: self-hit or old mark
    if len(p) == 0:
        return True
    for a in np.radians(np.arange(5.0, look_deg + 0.1, 5.0)) * np.sign(w):
        c, s_ = math.cos(a), math.sin(a)   # point in the body frame after the body turned by a
        x, y = p[:, 0] * c + p[:, 1] * s_, -p[:, 0] * s_ + p[:, 1] * c
        if np.any((np.abs(x) < hl) & (np.abs(y) < hw)):
            return False
    return True


def sweep_escape(points, rear_points):
    """Turning on the spot with something inside SWEEP_R clips it with a corner (mock 16 Dec: 35 touches on a chair leg
    behind the robot, which the 220 deg lidar cannot see; the map still has it). Returns None when the turn is safe,
    else the forward speed that moves away: forward when the way ahead is clear, else 0.0 (never backwards)."""
    if points is None or len(points) == 0:
        return None
    body = (np.abs(points[:, 0]) < HALF_LENGTH + 0.01) & (np.abs(points[:, 1]) < HALF_WIDTH + 0.01)
    points = points[~body]   # inside the body: the robot seeing itself (or a map mark it already drove over)
    d = np.hypot(points[:, 0], points[:, 1])
    inside = d < SWEEP_R
    if not np.any(inside):
        return None
    nearest = points[inside][np.argmin(d[inside])]
    if nearest[0] < 0.0 and clear_straight_ahead(points):
        return EDGE_V
    # No reversing: the lidar is blind behind the robot (mock 16 Dec: both remaining touches were while reversing into
    # a person walking behind it). If forward is blocked too, stand still and let the recovery ladder act.
    if clear_straight_ahead(points):
        return EDGE_V
    return 0.0


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, yaw_offset=0.0, mask_r=None):
    """LaserScan ranges -> (N, 2) points in the base frame (x forward, y left). Drops inf/nan, out-of-range and
    self-hits. yaw_offset: lidar mounting rotation about z (0 for the LIMO launch file's base_link -> laser_frame)."""
    mask_r = SELF_MASK_M if mask_r is None else mask_r
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + yaw_offset + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= max(range_min, mask_r)) & (r <= range_max)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def up_z_from_quat(x, y, z, w):
    """z of the body's up vector: 1 upright, 0 on its side (same meaning as LizardRobot.body_up)."""
    return 1.0 - 2.0 * (x * x + y * y)


def odom_delta(prev, cur):
    """(forward, lateral) motion in the previous body frame between two odometry poses (x, y, yaw)."""
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    c, s = math.cos(prev[2]), math.sin(prev[2])
    return c * dx + s * dy, -s * dx + c * dy


def blocked_ahead(points):
    """True when a scan point lies in the box in front of the bumper (the robot would hit it driving forward)."""
    if points is None or len(points) == 0:
        return False
    x, y = points[:, 0], points[:, 1]
    return bool(np.any((x > 0.0) & (x < HALF_LENGTH + STOP_AHEAD_M) & (np.abs(y) < HALF_WIDTH + STOP_SIDE_M)))


def clear_straight_ahead(points, side=EDGE_SIDE_M):
    """True when the body-width strip ahead is clear; ignores self-hits inside the body so slow edging passes a side wall."""
    if points is None or len(points) == 0:
        return True
    x, y = points[:, 0], points[:, 1]
    body = (np.abs(x) < HALF_LENGTH + 0.01) & (np.abs(y) < HALF_WIDTH + 0.01)
    ahead = (x > 0.0) & (x < HALF_LENGTH + STOP_AHEAD_M) & (np.abs(y) < HALF_WIDTH + side)
    return not bool(np.any(~body & ahead))


def free_distances(points, bearings_deg, half_width=HALF_WIDTH + 0.05, max_d=2.0):
    """Free distance (m) along each bearing from the front bumper, capped at max_d."""
    bearings = np.asarray(bearings_deg, dtype=float)
    out = np.full(len(bearings), max_d, dtype=float)
    if points is None or len(points) == 0 or len(bearings) == 0:
        return out
    pts = np.asarray(points, dtype=float)
    px, py = pts[:, 0], pts[:, 1]
    for i, b in enumerate(bearings):
        r = math.radians(float(b))
        c, s = math.cos(r), math.sin(r)
        x = px * c + py * s
        y = -px * s + py * c
        ahead = x[(x > 0.0) & (np.abs(y) < half_width)]
        if len(ahead):
            out[i] = min(max_d, max(0.0, float(np.min(ahead)) - HALF_LENGTH))
    return out


def pick_escape_bearing(points, goal_bearing_deg, min_free=0.8):
    """Pick the free bearing in the lidar's 220 deg view closest to goal_bearing_deg, or (None, best_free)."""
    bearings = np.arange(-110.0, 110.1, 15.0)
    frees = free_distances(points, bearings)
    ok = np.flatnonzero(frees >= min_free)
    if len(ok) == 0:
        return None, float(np.max(frees))
    # Tie-break equal angular distance to goal_bearing_deg toward whichever direction has more room.
    best = min(ok, key=lambda i: (round(abs((bearings[i] - goal_bearing_deg + 180.0) % 360.0 - 180.0), 6),
                                  -frees[i]))
    return float(bearings[best]), float(frees[best])


def turn_rate(current_heading, desired_heading):
    err = norm_angle(desired_heading - current_heading)
    if abs(err) < HEADING_DEADBAND:
        return 0.0, abs(err)
    return max(-MAX_W, min(MAX_W, TURN_GAIN * err)), abs(err)


class LimoRobot:
    """Drop-in for LizardRobot in LocomotionAgent. One /cmd_vel per control step: steer_heading() sets the turn rate,
    then apply_gait()/stop_motors() sends it with the forward speed. A step without steer_heading() sends w = 0."""

    def __init__(self, io, yaw_offset=0.0):
        self.io = io
        self.yaw_offset = yaw_offset
        self.last_odom_lateral = 0.0
        self._w = 0.0
        self._steered = False
        self._prev_odom = None
        self._pts, self._pts_seq = None, -1
        self.safety_stops = 0   # control steps on which forward motion was refused (obstacle at the bumper)
        self.extra_points = None   # callable -> (N, 2) robot-frame camera obstacles, also checked by the bumper stop
        self.map_points = None     # callable -> (N, 2) robot-frame occupied map cells near the robot, all round
        self.turn_blocks = 0       # control steps where a turn on the spot was replaced by edging clear
        self.rear_clear = None     # callable -> bool: driven strip behind the robot is clear of obstacles
        self.reverse_steps = 0     # control steps where the robot backed up along its driven path while pinned
        self._reverse_m = 0.0      # distance reversed in the current escape (capped at REVERSE_MAX_M)
        self._fwd_since_rev = 0.0
        self._turn_since_rev = 0.0
        self._prev_rev_odom = getattr(io, "odom_pose", None)
        self._reverse_hist = deque()   # (monotonic time, metres) reversed within REVERSE_WINDOW_S
        self._last_send_t = None
        self._edge = (0.0, -1.0)   # (speed, until monotonic time)
        self._turn_away = (0.0, -1.0)   # (w, until monotonic time)

    def scan_points(self):
        s = getattr(self.io, "scan", None)
        if s is None:
            return None
        if self.io.scan_seq != self._pts_seq:
            self._pts_seq = self.io.scan_seq
            self._pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                       self.yaw_offset)
        return self._pts

    def orientation(self):
        return None   # LizardRobot needs the simulator orientation for steer_heading; the LIMO does not

    def steer_heading(self, orient, current_heading, desired_heading, step_count=0):
        self._w, err = turn_rate(current_heading, desired_heading)
        self._steered = True
        return err

    def _send(self, v):
        v_req = v
        w = self._w if self._steered else 0.0
        self._steered = False
        w_req = w
        now = time.monotonic()
        dt = 0.05 if self._last_send_t is None else min(0.2, max(0.0, now - self._last_send_t))
        self._last_send_t = now
        scan = self.scan_points()
        extra = self.extra_points() if self.extra_points is not None else None
        blocked = blocked_ahead(scan) or blocked_ahead(extra)
        edging = False
        if now < self._turn_away[1] and blocked:     # keep turning away until the way ahead is clear
            v, w = 0.0, self._turn_away[0]
        elif v > 0.0 and blocked:
            v = 0.0   # hard stop
            self.safety_stops += 1
            if abs(w) < 0.05:
                # Nothing asks for a turn (the avoid steer bias is too small to clear it): turn away from what blocks,
                # held for TURN_AWAY_S. Robot run 16 Dec: 800 bumper stops at v 0, w 0 in front of one obstacle.
                blk = np.vstack([q for q in (scan, extra) if q is not None and len(q)])
                ahead = blk[(blk[:, 0] > 0.0) & (blk[:, 0] < HALF_LENGTH + STOP_AHEAD_M)
                            & (np.abs(blk[:, 1]) < HALF_WIDTH + STOP_SIDE_M)]
                w = -TURN_AWAY_W if float(np.mean(ahead[:, 1])) >= 0.0 else TURN_AWAY_W
                self._turn_away = (w, now + TURN_AWAY_S)
        if abs(w) > 0.05 and abs(v) < 0.02:   # turn on the spot: check where the corners will go
            near = [q for q in (scan, extra, self.map_points() if self.map_points else None)
                    if q is not None and len(q)]
            pts = np.vstack(near) if near else None
            if not turn_clear(pts, w):
                if turn_clear(pts, -w):
                    w = -w                                   # the other way is free: turn that way
                    if now < self._turn_away[1]:
                        self._turn_away = (w, self._turn_away[1])
                else:                                        # both ways clip something: edge clear first
                    esc = self._edge[0] if now < self._edge[1] else sweep_escape(
                        pts, self.map_points() if self.map_points else None)
                    esc = 0.0 if esc is None else esc
                    if now >= self._edge[1]:
                        self._edge = (esc, now + EDGE_S)
                    if esc > 0.0 and pts is not None and not clear_straight_ahead(pts):
                        esc = 0.0
                    # Run limo_20261217_131439: when both turns clip and forward is blocked, back up along driven
                    # floor instead of sitting pinned at v=0, w=0. Never reverse if rear_clear is None or False.
                    while self._reverse_hist and now - self._reverse_hist[0][0] >= REVERSE_WINDOW_S:
                        self._reverse_hist.popleft()
                    rev_total = sum(m for _, m in self._reverse_hist)
                    if (esc == 0.0 and self.rear_clear is not None
                            and self._reverse_m < REVERSE_MAX_M - 1e-6
                            and rev_total < REVERSE_TOTAL_MAX_M - 1e-6):
                        try:
                            rear_ok = bool(self.rear_clear())
                        except Exception:
                            rear_ok = False
                    else:
                        rear_ok = False
                    if rear_ok:
                        step_m = REVERSE_V * dt
                        v, w = -REVERSE_V, 0.0
                        self.reverse_steps += 1
                        self._reverse_m += step_m
                        self._reverse_hist.append((now, step_m))
                        # Any reverse invalidates earlier forward/turn progress toward resetting the escape budget.
                        self._fwd_since_rev = 0.0
                        self._turn_since_rev = 0.0
                    else:
                        v, w = esc, 0.0
                        edging = True
                self.turn_blocks += 1
        v_sent = max(-MAX_V, min(MAX_V, v))
        odom = getattr(self.io, "odom_pose", None)
        if odom is not None:
            step_fwd = 0.0 if self._prev_rev_odom is None else max(0.0, odom_delta(self._prev_rev_odom, odom)[0])
            self._prev_rev_odom = odom
        else:
            self._prev_rev_odom = None
            step_fwd = v_sent * dt
        # Count only accepted agent forward commands so edging escapes and bumper stops cannot re-arm reversing.
        if v_req > 0.0 and v_sent > 0.0 and not edging and not blocked:
            self._fwd_since_rev += step_fwd
        if abs(w) > 0.05:
            if abs(w_req) > 0.05 and w == w_req:
                # Net turn in one direction only: a sign flip cancels prior progress so left/right oscillation cannot re-arm.
                if self._turn_since_rev * w < 0.0:
                    self._turn_since_rev = 0.0
                self._turn_since_rev += w * dt
            elif self._turn_since_rev * w < 0.0:
                self._turn_since_rev = 0.0
        # Reset the escape reverse budget only after real travel/turn away so creeping forward cannot re-arm reversing.
        if (self._fwd_since_rev >= REVERSE_MAX_M - 1e-6
                or abs(self._turn_since_rev) >= math.radians(45.0) - 1e-6):
            self._reverse_m = 0.0
            self._fwd_since_rev = 0.0
            self._turn_since_rev = 0.0
        self.io.cmd_vel(v_sent, w)

    def turn_in_place(self, w):
        """Turn at w on the spot through the same safety checks as the agents' commands (recovery spin)."""
        self._w, self._steered = w, True
        self._send(0.0)

    def drive_straight(self, v):
        """Drive straight at v through the bumper safety checks (LOOK_AND_GO escape)."""
        self._w, self._steered = 0.0, True
        self._send(v)

    def apply_gait(self, t, speed):
        self._send(V_PER_CMD * speed)

    def stop_motors(self):
        self._send(0.0)

    def get_odometry_imu_delta(self, dt, speed_cmd):
        """(forward_m, dyaw_rad) since the last call: forward from wheel odometry, yaw from the integrated gyro."""
        cur = self.io.odom_pose
        dyaw = self.io.take_gyro_dyaw()
        if cur is None:
            return 0.0, dyaw
        if self._prev_odom is None:
            self._prev_odom = cur
            return 0.0, dyaw
        fwd, lat = odom_delta(self._prev_odom, cur)
        self._prev_odom = cur
        self.last_odom_lateral = lat
        return fwd, dyaw

    def leg_load(self):
        return 0.0   # wheels: no hip load; stalls are caught by the progress watchdog instead

    def body_up(self):
        q = self.io.imu_quat
        if q is None or not any(q):
            return 1.0   # no orientation from the IMU: assume upright
        return up_z_from_quat(*q)


def make_io(scan_topic="/scan", odom_topic="/odom", imu_topic="/imu", cmd_topic="/cmd_vel", drive=True):
    """rclpy node holding the latest sensor data. Call rclpy.init() first; spin it with rclpy.spin_once()."""
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist

    class LimoIO(Node):
        def __init__(self):
            super().__init__("agentic_pipeline")
            self.drive = drive
            self.scan = None
            self.scan_seq = 0
            self.odom_pose = None
            self.imu_quat = None
            self.imu_wz = 0.0
            self.sensor_stamp = None
            self._gyro_acc = 0.0
            self._imu_t = None
            self.last_rx = {"scan": None, "odom": None, "imu": None}
            self.last_cmd = (0.0, 0.0)
            # Sensor-data QoS (best effort) matches both best-effort and reliable publishers.
            self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, odom_topic, self._on_odom, qos_profile_sensor_data)
            self.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
            self._pub = self.create_publisher(Twist, cmd_topic, 10) if drive else None
            self._Twist = Twist

        def _note_stamp(self, m):
            st = getattr(getattr(m, "header", None), "stamp", None)
            if st is not None:
                s = st.sec + st.nanosec * 1e-9
                if s > 0.0:
                    self.sensor_stamp = s

        def _on_scan(self, m):
            self._note_stamp(m)
            self.scan = m
            self.scan_seq += 1
            self.last_rx["scan"] = time.monotonic()

        def _on_odom(self, m):
            self._note_stamp(m)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            self.odom_pose = (p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w))
            self.last_rx["odom"] = time.monotonic()

        def _on_imu(self, m):
            self._note_stamp(m)
            now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if now <= 0.0:
                now = time.monotonic()
            if self._imu_t is not None and 0.0 < now - self._imu_t < 0.5:
                self._gyro_acc += m.angular_velocity.z * (now - self._imu_t)
            self._imu_t = now
            self.imu_wz = float(m.angular_velocity.z)
            q = m.orientation
            self.imu_quat = (q.x, q.y, q.z, q.w)
            self.last_rx["imu"] = time.monotonic()

        def take_gyro_dyaw(self):
            d, self._gyro_acc = self._gyro_acc, 0.0
            return d

        def age(self, name):
            t = self.last_rx[name]
            return float("inf") if t is None else time.monotonic() - t

        def cmd_vel(self, v, w):
            self.last_cmd = (v, w)
            if self._pub is not None:
                msg = self._Twist()
                msg.linear.x, msg.angular.z = float(v), float(w)
                self._pub.publish(msg)

        def stop(self):
            for _ in range(3):
                self.cmd_vel(0.0, 0.0)

    return LimoIO()
