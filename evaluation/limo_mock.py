"""Stand-in for the AgileX LIMO Pro drivers, for rehearsing ros2_main.py without the robot (ROS 2 Foxy).

Publishes /scan (360 deg, 10 Hz), /odom (20 Hz) and /imu (20 Hz) for a simulated differential-drive robot in a small
two-room floor plan, and moves it from /cmd_vel. Not a physics simulator: no wheel slip; the gyro gets a bias and noise.
    source /opt/ros/foxy/setup.bash
    python3 -m evaluation.limo_mock --truth runs/mock_truth.csv     # terminal 1
    python3 ros2_main.py --max-time 240                              # terminal 2
"""
import argparse
import math
import time

import numpy as np

# Floor plan (m): 7 x 4 outer walls, an inner wall at x = 3.5 with a 0.9 m doorway, and a 0.5 m box.
WALLS = [((0, 0), (7, 0)), ((7, 0), (7, 4)), ((7, 4), (0, 4)), ((0, 4), (0, 0)),
         ((3.5, 0), (3.5, 1.6)), ((3.5, 2.5), (3.5, 4)),
         ((5.0, 2.8), (5.5, 2.8)), ((5.5, 2.8), (5.5, 3.3)), ((5.5, 3.3), (5.0, 3.3)), ((5.0, 3.3), (5.0, 2.8))]
START = (1.0, 1.0, 0.3)
RADIUS = 0.195   # LIMO Pro half-diagonal (322 x 220 mm): any wall closer than this to the centre is a collision
N_BEAMS = 450
RANGE_MAX = 12.0


def raycast(x, y, yaw, segs):
    a = yaw + np.linspace(-math.pi, math.pi, N_BEAMS, endpoint=False)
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


def seg_dist(x, y, segs):
    p, q = segs[:, 0], segs[:, 1]
    d = q - p
    s = np.clip(((x - p[:, 0]) * d[:, 0] + (y - p[:, 1]) * d[:, 1]) / (d ** 2).sum(1), 0, 1)
    return float(np.min(np.hypot(p[:, 0] + s * d[:, 0] - x, p[:, 1] + s * d[:, 1] - y)))


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--truth", default=None, help="write the true path to this CSV on exit")
    ap.add_argument("--gyro-bias-deg-s", type=float, default=0.2)
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist

    segs = np.array(WALLS, dtype=float)
    rng = np.random.default_rng(0)

    class Mock(Node):
        def __init__(self):
            super().__init__("limo_mock")
            self.x, self.y, self.yaw = START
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
            hit = seg_dist(nx, ny, segs) < RADIUS
            if hit and not self.in_contact:
                self.collisions += 1
                self.get_logger().warn(f"COLLISION at ({nx:.2f}, {ny:.2f})")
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
                r = raycast(self.x, self.y, self.yaw, segs) + rng.normal(0, 0.01, N_BEAMS)
                s = LaserScan()
                s.header.stamp, s.header.frame_id = stamp, "laser_frame"
                s.angle_min, s.angle_max = -math.pi, math.pi - 2 * math.pi / N_BEAMS
                s.angle_increment = 2 * math.pi / N_BEAMS
                s.range_min, s.range_max = 0.12, RANGE_MAX
                s.ranges = [float(v) if v < RANGE_MAX else float("inf") for v in r]
                self.p_scan.publish(s)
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
