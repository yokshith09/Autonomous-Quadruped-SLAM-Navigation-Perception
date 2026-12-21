"""Stand-in for the AgileX LIMO Pro drivers, for rehearsing ros2_main.py without the robot (ROS 2 Foxy).

Publishes /scan (220 deg like the real lidar, 10 Hz), a depth image (5 Hz), /odom (20 Hz) and /imu (20 Hz) for a simulated differential-drive robot in a small
two-room floor plan, and moves it from /cmd_vel. Not a physics simulator: no wheel slip; the gyro gets a bias and noise.
    source /opt/ros/foxy/setup.bash
    python3 -m evaluation.limo_mock --truth runs/mock_truth.csv     # terminal 1
    python3 ros2_main.py --max-time 240                              # terminal 2
"""
import argparse
import sys
import math
import os
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from core.limo import LIDAR_MOUNT  # noqa: E402

# Floor plan (m): 7 x 4 outer walls, an inner wall at x = 3.5 with a 0.9 m doorway, and a 0.5 m box.
WALLS = [((0, 0), (7, 0)), ((7, 0), (7, 4)), ((7, 4), (0, 4)), ((0, 4), (0, 0)),
         ((3.5, 0), (3.5, 1.6)), ((3.5, 2.5), (3.5, 4)),
         ((5.0, 2.8), (5.5, 2.8)), ((5.5, 2.8), (5.5, 3.3)), ((5.5, 3.3), (5.0, 3.3)), ((5.0, 3.3), (5.0, 2.8))]
# A low obstacle (0.18 m tall, like a chair seat or a low box): below the lidar plane, so only the depth camera sees it.
LOW = [((2.2, 1.6), (2.6, 1.6)), ((2.6, 1.6), (2.6, 2.0)), ((2.6, 2.0), (2.2, 2.0)), ((2.2, 2.0), (2.2, 1.6))]
LOW_TOP = 0.18
WALL_TOP = 1.0
# Depth camera (stands in for the Orbbec Dabai): 160 x 100, ~67 deg wide,
# tilted 10 deg down. ros2_main.py does not get these numbers; it fits the floor plane itself.
CAM_W, CAM_H, CAM_F, CAM_Z, CAM_PITCH = 160, 100, 120.0, 0.19, math.radians(2.0)   # like the real LIMO (fits 0.18-0.19 m, -2..+2 deg)
START = (1.0, 1.0, 0.3)
LEG = 0.04   # chair and table legs, and a person's legs: 4 cm posts, full height


def post(x, y, r=LEG / 2):
    return [((x - r, y - r), (x + r, y - r)), ((x + r, y - r), (x + r, y + r)), ((x + r, y + r), (x - r, y + r)),
            ((x - r, y + r), (x - r, y - r))]


# --clutter: a chair (4 legs, 0.4 m apart) in each room and a person walking up and down the left room, as in the lab
# on 16 Dec (the robot was sealed in by obstacle marks on its own path; people stood and walked around it).
CHAIRS = [(1.8, 2.6), (5.6, 1.0)]


def clutter_segs(t):
    segs = []
    for cx, cy in CHAIRS:
        for dx in (0, 0.4):
            for dy in (0, 0.4):
                segs += post(cx + dx, cy + dy)
    u = (t * 0.4) % 4.0                          # person walks 2 m each way at 0.4 m/s
    py = 0.5 + (u if u < 2.0 else 4.0 - u)
    segs += post(2.8, py) + post(2.8, py + 0.25)
    return segs
RADIUS = 0.195   # LIMO Pro half-diagonal (322 x 220 mm): any wall closer than this to the centre is a collision
N_BEAMS = 247                     # as measured on the robot: 247 beams over -110..110 deg (rear blind)
FOV = math.radians(220.0)
RANGE_MAX = 12.0


def raycast(x, y, yaw, segs):
    a = yaw + np.linspace(-FOV / 2, FOV / 2, N_BEAMS)
    dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
    p, q = segs[:, 0], segs[:, 1]
    ex, ey = (q - p)[:, 0][None], (q - p)[:, 1][None]
    wx, wy = (p[:, 0] - x)[None], (p[:, 1] - y)[None]
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (wx * ey - wy * ex) / den
        u = (wx * dy - wy * dx) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    return t.min(axis=1)


HALF_L, HALF_W = 0.161, 0.110   # LIMO Pro body 322 x 220 mm


def body_hits(x, y, yaw, segs):
    """True when any segment enters the robot's rectangular body (Liang-Barsky clip in the robot frame). The old circle
    of RADIUS counted a chair leg 0.15 m beside the robot as a collision, which the real 220 mm wide body never touches."""
    c, s_ = math.cos(yaw), math.sin(yaw)
    p = segs[:, 0] - (x, y)
    q = segs[:, 1] - (x, y)
    px, py = p[:, 0] * c + p[:, 1] * s_, -p[:, 0] * s_ + p[:, 1] * c
    qx, qy = q[:, 0] * c + q[:, 1] * s_, -q[:, 0] * s_ + q[:, 1] * c
    dx, dy = qx - px, qy - py
    t0, t1 = np.zeros(len(segs)), np.ones(len(segs))
    ok = np.ones(len(segs), bool)
    for pk, qk in ((-dx, px + HALF_L), (dx, HALF_L - px), (-dy, py + HALF_W), (dy, HALF_W - py)):
        par = np.abs(pk) < 1e-12
        ok &= ~(par & (qk < 0))
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(par, 0.0, qk / np.where(par, 1.0, pk))
        t0 = np.where(~par & (pk < 0), np.maximum(t0, r), t0)
        t1 = np.where(~par & (pk > 0), np.minimum(t1, r), t1)
    return bool(np.any(ok & (t0 <= t1)))


def seg_dist(x, y, segs):
    p, q = segs[:, 0], segs[:, 1]
    d = q - p
    s = np.clip(((x - p[:, 0]) * d[:, 0] + (y - p[:, 1]) * d[:, 1]) / (d ** 2).sum(1), 0, 1)
    return float(np.min(np.hypot(p[:, 0] + s * d[:, 0] - x, p[:, 1] + s * d[:, 1] - y)))


def depth_image(x, y, yaw, segs_tall, segs_low):
    """Depth (mm, uint16) seen by the camera: floor, full-height walls and the low obstacle; 0 beyond 6 m."""
    c, s, ct, st = math.cos(yaw), math.sin(yaw), math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    zc = np.array([ct * c, ct * s, -st])          # optical axis
    yc = np.array([-st * c, -st * s, -ct])        # image down
    xc = np.array([s, -c, 0.0])                   # image right
    o = np.array([x, y, CAM_Z])
    v, u = np.mgrid[0:CAM_H, 0:CAM_W]
    d = (((u - CAM_W / 2) / CAM_F)[..., None] * xc + ((v - CAM_H / 2) / CAM_F)[..., None] * yc + zc).reshape(-1, 3)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(d[:, 2] < 0, -o[2] / d[:, 2], np.inf)
        for segs, top in ((segs_tall, WALL_TOP), (segs_low, LOW_TOP)):
            for (px, py), (qx, qy) in segs:
                ex, ey = qx - px, qy - py
                wx, wy = px - o[0], py - o[1]
                den = d[:, 0] * ey - d[:, 1] * ex
                tt = (wx * ey - wy * ex) / den
                uu = (wx * d[:, 1] - wy * d[:, 0]) / den
                z = o[2] + tt * d[:, 2]
                ok = (np.abs(den) > 1e-12) & (tt > 0) & (uu >= 0) & (uu <= 1) & (z >= 0) & (z <= top)
                t = np.where(ok & (tt < t), tt, t)
    mm = np.where(np.isfinite(t) & (t < 6.0), t * 1000.0, 0.0)   # depth along the optical axis = t (unit z)
    return mm.reshape(CAM_H, CAM_W).astype(np.uint16)


CAMERA_MOUNT = (0.14, -0.03, math.radians(3.0))      # as measured on the robot (evaluation/limo_mount.py)


def mounted(x, y, yaw, mount):
    """World pose of a sensor that sits at mount (x, y, yaw) on the robot."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * mount[0] - s * mount[1], y + s * mount[0] + c * mount[1], yaw + mount[2]


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--truth", default=None, help="write the true path to this CSV on exit")
    ap.add_argument("--gyro-bias-deg-s", type=float, default=0.2)
    ap.add_argument("--no-low-obstacle", action="store_true", help="leave out the low box")
    ap.add_argument("--no-camera", action="store_true", help="do not publish the depth camera")
    ap.add_argument("--clutter", action="store_true", help="add chairs and a walking person")
    ap.add_argument("--trap", action="store_true",
                    help="pocket like robot run limo_20261217_131439: start 1.0,1.0 facing +x with a wall 0.04 m from "
                         "the left side and a block 0.13 m ahead of the bumper; the way out is backwards")
    ap.add_argument("--trap-drive-in", action="store_true", help="with --trap: start 0.70 m back (clear of the walls), facing the pocket")
    ap.add_argument("--doors", action="store_true",
                    help="three rooms joined by 0.75 m and 0.65 m doorways (open problem O1)")
    ap.add_argument("--start", default=None, help="start pose x,y,yaw_deg (default 1.0,1.0,17); e.g. 0.35,1.0,90 puts "
                    "the robot 0.35 m from the left wall, like the robot runs 164553/164745/164921 that failed early")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan, Imu, Image, CameraInfo
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist

    walls = list(WALLS)
    low = [] if args.no_low_obstacle else list(LOW)
    if args.doors:
        # 8.0 x 4.0 m floor split by inner walls at x = 2.6 (0.75 m door) and x = 5.3 (0.65 m door).
        walls = [((0, 0), (8, 0)), ((8, 0), (8, 4)), ((8, 4), (0, 4)), ((0, 4), (0, 0)),
                 ((2.6, 0), (2.6, 1.625)), ((2.6, 2.375), (2.6, 4)),
                 ((5.3, 0), (5.3, 1.675)), ((5.3, 2.325), (5.3, 4))]
        low = [] if args.no_low_obstacle else [
            ((3.7, 0.6), (4.1, 0.6)), ((4.1, 0.6), (4.1, 1.0)), ((4.1, 1.0), (3.7, 1.0)), ((3.7, 1.0), (3.7, 0.6))
        ]
    if args.trap:
        walls.extend([((0.55, 1.15), (1.45, 1.15)),                                   # left wall, 0.04 m from the body
                      ((1.26, 0.75), (1.26, 1.15)), ((1.26, 0.75), (1.45, 0.75)),     # block 0.10 m ahead of the bumper
                      ((1.45, 0.75), (1.45, 1.15))])
    t_start = time.monotonic()

    def tall_now():
        extra = clutter_segs(time.monotonic() - t_start) if args.clutter else []
        return np.array(walls + extra, dtype=float), np.array(walls + low + extra, dtype=float)
    rng = np.random.default_rng(0)

    class Mock(Node):
        def __init__(self):
            super().__init__("limo_mock")
            self.x, self.y, self.yaw = START
            if args.doors:
                self.x, self.y, self.yaw = 1.0, 2.0, 0.0
            if args.trap:
                self.x, self.y, self.yaw = 1.0, 1.0, 0.0   # inside the pocket; behind it is never-seen floor
            if args.trap_drive_in:
                self.x, self.y, self.yaw = 0.30, 1.0, 0.0  # 0.70 m back, clear of the pocket walls, facing in
            if args.start:
                sx, sy, syaw = (float(v) for v in args.start.split(","))
                self.x, self.y, self.yaw = sx, sy, math.radians(syaw)
            self.ox = self.oy = self.oyaw = 0.0   # odometry frame starts at zero, like the real driver
            self.v = self.w = 0.0
            self.cmd_t = 0.0
            self.collisions = 0
            self.in_contact = False
            self.truth = []
            self.t_prev = time.monotonic()
            self.n = 0
            self.p_scan = self.create_publisher(LaserScan, "/scan", 10)
            self.p_odom = self.create_publisher(Odometry, "/odom", 10)
            self.p_imu = self.create_publisher(Imu, "/imu", 10)
            self.p_depth = self.create_publisher(Image, "/camera/depth/image_raw", 5)
            self.p_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", 5)
            self.p_color = self.create_publisher(Image, "/camera/color/image_raw", 5)
            self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
            self.create_timer(0.05, self.tick)

        def on_cmd(self, m):
            self.v, self.w, self.cmd_t = m.linear.x, m.angular.z, time.monotonic()

        def tick(self):
            now = time.monotonic()
            dt, self.t_prev = now - self.t_prev, now
            if now - self.cmd_t > 0.5:
                self.v = self.w = 0.0   # like a real base: stop when commands stop
            nyaw = self.yaw + self.w * dt
            nx, ny = self.x + self.v * dt * math.cos(nyaw), self.y + self.v * dt * math.sin(nyaw)
            tall, solid_now = tall_now()
            hit = body_hits(nx, ny, nyaw, solid_now)
            if hit and not self.in_contact:
                self.collisions += 1
                self.get_logger().warn(f"COLLISION at ({nx:.2f}, {ny:.2f}), heading {math.degrees(nyaw):+.0f} deg, "
                                       f"v {self.v:+.2f} w {self.w:+.2f}")
            self.in_contact = hit
            if not hit:
                ds = math.hypot(nx - self.x, ny - self.y) * (1 if self.v >= 0 else -1)
                self.x, self.y = nx, ny
                self.oyaw += self.w * dt
                self.ox += ds * math.cos(self.oyaw)
                self.oy += ds * math.sin(self.oyaw)
            self.yaw = nyaw if not hit else self.yaw
            stamp = self.get_clock().now().to_msg()
            self.truth.append((round(now, 3), self.x, self.y, self.yaw))

            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = quat(self.oyaw)
            o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
            self.p_odom.publish(o)

            i = Imu()
            i.header.stamp, i.header.frame_id = stamp, "imu_link"
            i.angular_velocity.z = (self.w if not hit else 0.0) + math.radians(args.gyro_bias_deg_s) \
                + float(rng.normal(0, math.radians(0.1)))
            i.orientation.x, i.orientation.y, i.orientation.z, i.orientation.w = quat(self.yaw)
            self.p_imu.publish(i)

            self.n += 1
            if self.n % 2 == 0:
                r = raycast(*mounted(self.x, self.y, self.yaw, LIDAR_MOUNT), tall) + rng.normal(0, 0.01, N_BEAMS)
                s = LaserScan()
                s.header.stamp, s.header.frame_id = stamp, "laser_frame"
                s.angle_min, s.angle_max = -FOV / 2, FOV / 2
                s.angle_increment = FOV / (N_BEAMS - 1)
                s.range_min, s.range_max = 0.12, RANGE_MAX
                s.ranges = [float(v) if v < RANGE_MAX else float("inf") for v in r]
                self.p_scan.publish(s)
            if self.n % 4 == 0 and not args.no_camera:   # 5 Hz depth
                dm = depth_image(*mounted(self.x, self.y, self.yaw, CAMERA_MOUNT), [tuple(map(tuple, q)) for q in tall], low)
                im = Image()
                im.header.stamp, im.header.frame_id = stamp, "camera_depth_optical_frame"
                im.height, im.width, im.encoding, im.step = CAM_H, CAM_W, "16UC1", CAM_W * 2
                im.data = dm.tobytes()
                self.p_depth.publish(im)
                ci = CameraInfo()
                ci.header = im.header
                ci.height, ci.width = CAM_H, CAM_W
                ci.k = [CAM_F, 0.0, CAM_W / 2, 0.0, CAM_F, CAM_H / 2, 0.0, 0.0, 1.0]
                self.p_info.publish(ci)
                g = np.where(dm > 0, 255 - np.clip(dm / 6000.0 * 255, 0, 255), 0).astype(np.uint8)
                col = Image()   # stand-in colour picture: grey shade by distance (no textures in this mock)
                col.header = im.header
                col.height, col.width, col.encoding, col.step = CAM_H, CAM_W, "rgb8", CAM_W * 3
                col.data = np.dstack([g, g, g]).tobytes()
                self.p_color.publish(col)
            if self.n % 100 == 0:
                self.get_logger().info(f"true pose ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.yaw):.0f} deg) "
                                       f"cmd v={self.v:.2f} w={self.w:+.2f} collisions {self.collisions}")

    import signal
    signal.signal(signal.SIGTERM, signal.default_int_handler)   # `kill` ends it like Ctrl+C (truth file written)
    rclpy.init()
    node = Mock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"collisions: {node.collisions}")
        if args.truth:
            with open(args.truth, "w") as f:
                f.write("t_wall,true_x_m,true_y_m,true_yaw_rad\n")
                f.writelines(f"{t},{x:.4f},{y:.4f},{a:.4f}\n" for t, x, y, a in node.truth)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
