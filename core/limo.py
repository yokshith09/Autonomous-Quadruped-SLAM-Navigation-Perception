"""AgileX LIMO Pro over ROS 2 Foxy: the robot interface LocomotionAgent uses (same methods as core.robot.LizardRobot).

Sensors come from the robot's own drivers (`ros2 launch limo_bringup limo_start.launch.py`): /scan (YDLIDAR T-mini Pro,
220 deg field of view measured on the robot), /odom (wheel odometry), /imu (HI226). Motion goes out on /cmd_vel. Nothing here reads a simulator.
The maths is plain Python/NumPy so it can be tested without ROS; rclpy is imported only in make_io().
"""
import math
import time

import numpy as np

from core.local_motion import safe_cmd, MARGIN
from core.robot import norm_angle

WALK = 0.75        # locomotion command for walking (WALK_CMD): driven at MAX_V
WAIT_S = 4.0       # longest wait for a moving obstacle before a way round it is planned
MAX_V = 0.20       # hard linear speed cap, m/s (ros2_main --max-speed)
MAX_W = 0.8        # hard turn-rate cap, rad/s
TURN_GAIN = 1.5    # rad/s per rad of heading error
HEADING_DEADBAND = 0.03
LIDAR_Z = 0.10     # height given to lidar points: inside both perception bands (0.04-0.20 map, 0.04-0.60 scan)
SELF_MASK_M = 0.04 # lidar returns closer than this are ignored. The robot does not see itself (7 recordings: nothing under 0.17 m in
                   # free space); the former 0.10 m hid the table that was touched in run limo_20261218_163527
# Where the lidar sits on the robot: x, y (m from the point the robot turns about) and direction (rad). Measured on 6
# recordings of 17-21 Dec 2026 by comparing wheel motion with scan motion (evaluation/limo_mount.py): x 0.10-0.13 m,
# y -0.02..+0.02 m, -10.3..-10.6 deg. Until 21 Dec it was taken as (0, 0, 0): the robot braked 12 cm too early and the
# camera and lidar drew the same door post in two places.
LIDAR_MOUNT = (0.12, 0.0, math.radians(-10.5))
# Small separate things (chair and table legs, a person's legs, another robot) are kept this much further from the body
# than walls. The lidar sees one slice of them and black parts give the depth camera nothing, while their feet, runners
# and wheels stick out lower down: robot run limo_20261222_112426 spun 9 cm from the visible part of a parked rover and
# pushed it with the front corner (gyro 0.6 rad/s for 0.8 commanded, 1.6 s). Walls and door posts keep the narrow margin.
OBJ_EXTRA = 0.05
OBJ_SIZE = 0.25      # a cluster of scan points shorter than this, end to end, is a small thing
# Forward speed waits until the camera has looked within this angle of the heading. The camera skips frames while the
# robot turns fast and the lidar passes over low bars, so right after a fast turn nothing has looked ahead: simulator
# world tables hit a table's low frame that way in 7 of 8 seeds (31 Dec 2026), each time while following the path.
# Path following and straight manoeuvre drives only: holding a manoeuvre's curves turned them into turns on the spot
# (simulator: stalls of 134 s in pocket, 65 s in people). The camera sees about 30 deg either side.
LOOK_RAD = math.radians(20.0)


def grow_small_things(pts, extra=None, reach=0.8):
    """Points on a circle of radius extra around each scan point (within reach) that belongs to a small separate thing.
    pts: scan points in beam order. A gap of more than 10 cm (12 % of the range) separates two things: less broke walls
    seen at a flat angle into pieces when a beam was lost or noisy (simulation, hard mode). A short piece
    within 8 cm of a long one is the end of a wall (seen end-on at a door post or a pocket), not a separate thing."""
    extra = OBJ_EXTRA if extra is None else extra
    if pts is None or len(pts) < 1 or extra <= 0.0:
        return np.zeros((0, 2))
    p = np.asarray(pts, dtype=np.float64)
    r = np.hypot(p[:, 0], p[:, 1])
    cut = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])) > np.maximum(0.10, 0.12 * r[1:])
    idx = np.concatenate([[0], np.nonzero(cut)[0] + 1, [len(p)]])
    small = np.zeros(len(p), bool)
    for a, b in zip(idx[:-1], idx[1:]):
        # A piece at either edge of the field of view may go on out of sight: not known to be small.
        if 0 < a and b < len(p) and np.hypot(*(p[a:b].max(axis=0) - p[a:b].min(axis=0))) < OBJ_SIZE:
            small[a:b] = True
    near = r < reach + 0.3
    wall = p[~small & near]
    if len(wall):
        for a, b in zip(idx[:-1], idx[1:]):
            if small[a] and r[a:b].min() < reach:
                d = np.hypot(p[a:b, None, 0] - wall[None, :, 0], p[a:b, None, 1] - wall[None, :, 1])
                if d.min() < 0.08:
                    small[a:b] = False
    q = p[small & (r < reach)]
    if len(q) == 0:
        return np.zeros((0, 2))
    a = np.arange(8) * (np.pi / 4)
    return (q[:, None, :] + extra * np.stack([np.cos(a), np.sin(a)], axis=1)[None]).reshape(-1, 2)


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, yaw_offset=0.0, mask_r=None, mount=None):
    """LaserScan ranges -> (N, 2) points in the base frame (x forward, y left). Drops inf/nan, out-of-range and
    self-hits. mount: (x, y, yaw) of the lidar, default LIDAR_MOUNT; yaw_offset: added to its direction."""
    mx, my, myaw = LIDAR_MOUNT if mount is None else mount
    mask_r = SELF_MASK_M if mask_r is None else mask_r
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + yaw_offset + myaw + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= max(range_min, mask_r)) & (r <= range_max)
    return np.column_stack([r[ok] * np.cos(a[ok]) + mx, r[ok] * np.sin(a[ok]) + my])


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
        self.extra_points = None   # callable -> (N, 2) robot-frame camera obstacles
        self.camera_turned = None  # callable -> rad turned since the camera's last used frame, None if no camera
        self.map_points = None     # callable -> (N, 2) robot-frame map obstacles where the lidar is blind (behind)
        self.moving_points = None  # callable -> (N, 2) robot-frame points of people and other moving things
        self.moving = None         # core.local_motion.MovingObstacles
        self.waiting_s = 0.0       # standing still for somebody to pass
        self.waits = 0
        self.safety_stops = 0      # control steps on which forward motion was refused
        self.v_sent = self.w_sent = 0.0
        self.refused = False       # the last command asked for motion and none of it was allowed
        self.blocked_s = 0.0       # how long commands have been refused without a break
        self._last_send_t = None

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

    def near_points(self):
        """Everything the body could hit now: this scan (small things grown by OBJ_EXTRA), camera marks, and map marks
        behind the robot."""
        s = self.scan_points()
        pts = [s, grow_small_things(s)] + [f() for f in (self.extra_points, self.map_points) if f is not None]
        pts = [q for q in pts if q is not None and len(q)]
        return np.vstack(pts) if pts else np.zeros((0, 2))

    def _send(self, v, margin=MARGIN, look=False):
        """The only way to /cmd_vel: the safety check may slow or refuse the command, never replace it."""
        w = self._w if self._steered else 0.0
        self._steered = False
        now = time.monotonic()
        dt = 0.05 if self._last_send_t is None else min(0.2, max(0.0, now - self._last_send_t))
        self._last_send_t = now
        v = max(-MAX_V, min(MAX_V, v))
        turned = self.camera_turned() if look and self.camera_turned is not None else None
        if v > 0.0 and turned is not None and turned > LOOK_RAD:
            v = 0.0                    # look first: the turn goes on, the drive waits for a camera frame this way
        moving = abs(v) > 1e-3 or abs(w) > 1e-3
        v_ok, w_ok = safe_cmd(self.near_points(), v, w, margin) if moving else (0.0, 0.0)
        waiting = (moving and self.moving is not None and (v_ok != 0.0 or w_ok != 0.0)
                   and not self.moving.clear(self.moving_points(), v_ok, w_ok))
        if waiting:
            v_ok = w_ok = 0.0
            self.waits += self.waiting_s == 0.0
        self.waiting_s = self.waiting_s + dt if waiting else 0.0
        if v > 0.0 and v_ok == 0.0:
            self.safety_stops += 1
        # A small steering correction that is still allowed is no progress when the robot was asked to drive.
        self.refused = moving and v_ok == 0.0 and (abs(w_ok) < 1e-3 or (abs(v) > 1e-3 and abs(w_ok) < 0.15))
        # Waiting for a person is no blockage (they move on), unless it takes longer than WAIT_S.
        self.blocked_s = self.blocked_s + dt if self.refused and (not waiting or self.waiting_s > WAIT_S) else (
            self.blocked_s if waiting else 0.0)
        self.v_sent, self.w_sent = v_ok, w_ok
        self.io.cmd_vel(v_ok, w_ok)

    def drive(self, v, w, margin):
        """One command of a manoeuvre, through the same safety check with a smaller margin. Its straight drives (turn rate
        held to 0.25 rad/s, core/local_motion.py Manoeuvre) look first; its curves (0.48 rad/s) keep their shape."""
        self._w, self._steered = w, True
        self._send(v, margin, look=abs(w) <= 0.25)

    def turn_in_place(self, w):
        """Turn at w on the spot (recovery spin)."""
        self._w, self._steered = w, True
        self._send(0.0)

    def apply_gait(self, t, speed):
        self._send(MAX_V * min(1.0, speed / WALK), look=True)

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
