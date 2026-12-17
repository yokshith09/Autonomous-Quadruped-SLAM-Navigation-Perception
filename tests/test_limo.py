"""LIMO Pro adapter (core/limo.py, agents/lidar_perception_agent.py): the maths, without ROS."""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from agents.bus import MessageBus  # noqa: E402
from agents.lidar_perception_agent import LidarPerceptionAgent  # noqa: E402
from core import limo  # noqa: E402


class FakeIO:
    def __init__(self):
        self.odom_pose, self.imu_quat, self.sent, self.gyro = None, None, [], 0.0
        self.scan, self.scan_seq = None, 0

    def cmd_vel(self, v, w):
        self.sent.append((v, w))

    def take_gyro_dyaw(self):
        d, self.gyro = self.gyro, 0.0
        return d


def test_scan_points_front_is_plus_x_and_bad_beams_dropped():
    ranges = [1.0, float("inf"), 0.05, 2.0, float("nan")]   # beams at 0, 90, 180, 270, 360 deg
    pts = limo.scan_to_points(ranges, 0.0, math.pi / 2, 0.1, 10.0)
    assert pts.shape == (2, 2)
    assert np.allclose(pts[0], [1.0, 0.0]) and np.allclose(pts[1], [0.0, -2.0], atol=1e-9)


def test_odom_delta_is_in_the_previous_body_frame():
    fwd, lat = limo.odom_delta((1.0, 1.0, math.pi / 2), (1.0, 1.5, math.pi / 2))
    assert abs(fwd - 0.5) < 1e-9 and abs(lat) < 1e-9


def test_one_cmd_vel_per_step_with_the_steered_turn_rate():
    io = FakeIO()
    r = limo.LimoRobot(io)
    r.steer_heading(None, 0.0, 0.5)
    r.apply_gait(0.0, 0.75)
    r.stop_motors()                      # next step without steering: no turn
    (v1, w1), (v2, w2) = io.sent
    assert abs(v1 - min(limo.V_PER_CMD * 0.75, limo.MAX_V)) < 1e-9 and 0 < w1 <= limo.MAX_W
    assert v2 == 0.0 and w2 == 0.0


def test_speed_and_turn_are_capped():
    io = FakeIO()
    r = limo.LimoRobot(io)
    r.steer_heading(None, 0.0, 3.0)
    r.apply_gait(0.0, 10.0)
    v, w = io.sent[0]
    assert v == limo.MAX_V and w == limo.MAX_W


def test_odometry_and_gyro_deltas_from_the_topics():
    io = FakeIO()
    r = limo.LimoRobot(io)
    io.odom_pose = (0.0, 0.0, 0.0)
    assert r.get_odometry_imu_delta(0.05, 0.0) == (0.0, 0.0)
    io.odom_pose, io.gyro = (0.10, 0.02, 0.0), 0.01
    fwd, dyaw = r.get_odometry_imu_delta(0.05, 0.0)
    assert abs(fwd - 0.10) < 1e-9 and abs(r.last_odom_lateral - 0.02) < 1e-9 and dyaw == 0.01


def test_upright_from_imu_and_no_hip_load():
    io = FakeIO()
    r = limo.LimoRobot(io)
    assert r.body_up() == 1.0 and r.leg_load() == 0.0
    io.imu_quat = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))   # rolled 90 deg
    assert abs(r.body_up()) < 1e-9


def test_lidar_agent_publishes_one_scan_msg_per_new_scan():
    bus, io = MessageBus(), FakeIO()
    got = []
    bus.subscribe("sensor/scan", got.append)
    agent = LidarPerceptionAgent(bus, io)
    agent.initialize()
    n = 360
    io.scan = SimpleNamespace(ranges=[2.0] * n, angle_min=-math.pi, angle_increment=2 * math.pi / n,
                              range_min=0.1, range_max=12.0)
    io.scan_seq = 1
    agent.step(0.0)
    agent.step(0.05)                     # same scan: nothing new
    assert len(got) == 1
    m = got[0]
    assert m.points_2d.shape == (n, 2) and np.allclose(np.hypot(*m.points_2d.T), 2.0)
    assert np.all(m.base_points_3d[:, 2] == limo.LIDAR_Z) and 0.04 <= limo.LIDAR_Z <= 0.20


def test_forward_motion_refused_with_an_obstacle_at_the_bumper():
    io = FakeIO()
    r = limo.LimoRobot(io)
    io.scan = SimpleNamespace(ranges=[0.25, 3.0, 3.0, 3.0], angle_min=0.0, angle_increment=math.pi / 2,
                              range_min=0.05, range_max=10.0)   # 0.25 m straight ahead
    io.scan_seq = 1
    r.apply_gait(0.0, 0.75)
    io.scan = SimpleNamespace(ranges=[3.0, 0.25, 3.0, 3.0], angle_min=0.0, angle_increment=math.pi / 2,
                              range_min=0.05, range_max=10.0)   # 0.25 m to the left: not in the way
    io.scan_seq = 2
    r.apply_gait(0.0, 0.75)
    assert io.sent[0][0] == 0.0 and io.sent[1][0] > 0.0 and r.safety_stops == 1


def test_camera_image_decoding_for_the_live_view():
    from types import SimpleNamespace
    from core.live_view import image_to_bgr
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 200                      # red in RGB order, row padding of 2 bytes
    data = np.hstack([rgb.reshape(2, 9), np.zeros((2, 2), np.uint8)]).tobytes()
    img = image_to_bgr(SimpleNamespace(height=2, width=3, step=11, encoding="rgb8", data=data))
    assert img.shape == (2, 3, 3) and img[0, 0, 2] == 200 and img[0, 0, 0] == 0
    depth = np.full((2, 3), 2000, np.uint16).tobytes()
    assert image_to_bgr(SimpleNamespace(height=2, width=3, step=6, encoding="16UC1", data=depth))[0, 0, 0] == 127
    assert image_to_bgr(SimpleNamespace(height=1, width=1, step=1, encoding="yuv422", data=b"\0")) is None


def _synthetic_depth(h=0.15, pitch_deg=10.0, box_x=1.0, box_half_w=0.2, box_top=0.2, w=160, hgt=120, f=120.0):
    """Depth image (m) of a flat floor and the front face of a low box, from a camera at (0.1, 0, h) tilted down."""
    th = math.radians(pitch_deg)
    zc = np.array([math.cos(th), 0, -math.sin(th)])
    yc = np.array([-math.sin(th), 0, -math.cos(th)])
    xc = np.array([0.0, -1.0, 0.0])
    o = np.array([0.1, 0.0, h])
    v, u = np.mgrid[0:hgt, 0:w]
    rx, ry = (u - w / 2) / f, (v - hgt / 2) / f
    d = rx[..., None] * xc + ry[..., None] * yc + zc
    with np.errstate(divide="ignore", invalid="ignore"):
        t_floor = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
        t_box = (box_x - o[0]) / d[..., 0]
        hit = o + t_box[..., None] * d
        on_box = (t_box > 0) & (np.abs(hit[..., 1]) < box_half_w) & (hit[..., 2] >= 0) & (hit[..., 2] <= box_top)
    t = np.where(on_box & (t_box < t_floor), t_box, t_floor)
    return np.where(np.isfinite(t), t, 0.0).astype(np.float32), [f, 0, w / 2, 0, f, hgt / 2, 0, 0, 1]


def test_depth_camera_finds_floor_and_a_low_box_the_lidar_misses():
    from core.depth import DepthObstacles
    depth, k = _synthetic_depth()
    cam = DepthObstacles(cam_x=0.1, height_m=0.18, pitch_deg=7.0, stride=2)   # starting guess off by 3 cm / 3 deg
    cam.set_intrinsics(k)
    fit = cam.fit_floor(depth)
    assert fit is not None and abs(fit["height_m"] - 0.15) < 0.01 and abs(fit["pitch_deg"] - 10.0) < 1.0
    obs, floor = cam.split(depth)
    assert len(obs) > 50 and len(floor) > 500
    assert np.all(np.abs(obs[:, 0] - 1.0) < 0.06) and np.all(np.abs(obs[:, 1]) < 0.22)


def test_camera_layer_survives_lidar_and_is_cleared_by_camera_floor():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid as OccupancyGrid
    g = OccupancyGrid(-2, 2, -2, 2, 0.05)
    layer = CameraLayer(g.grid_log_odds.shape)
    box = np.array([[1.0, 0.0], [1.0, 0.12]])
    layer.update(g, box, np.zeros((0, 2)))
    layer.update(g, box, np.zeros((0, 2)))
    g.grid_log_odds[:] = g.l_min                     # lidar rays passing over the box marked it free
    assert layer.apply(g) == 2
    gx, gy = g.world_to_grid(1.0, 0.0)
    assert g.grid_log_odds[gy, gx] >= g.thresh_occ
    for _ in range(4):                               # box removed: camera now sees floor there
        layer.update(g, np.zeros((0, 2)), box)
    assert layer.apply(g) == 0


def test_recovery_ladder_climbs_only_without_progress():
    from core.recovery import Recovery, STALL_S, SPIN_S
    r = Recovery()
    assert r.step(0.0, 0, 0) is None
    assert r.step(STALL_S - 0.1, 0.1, 0) is None                 # 0.1 m is not progress, but not stalled yet
    assert r.step(STALL_S + 0.1, 0.1, 0) == "clear"
    t = 2 * STALL_S + 0.2
    assert r.step(t, 0.1, 0) == "spin" and r.fired == "spin"
    assert r.step(t + SPIN_S - 0.1, 0.1, 0) == "spin" and r.fired is None       # still turning
    t2 = t + SPIN_S + 0.1
    assert r.step(t2, 0.1, 0) is None                             # manoeuvre over: fresh stall window
    assert r.step(t2 + STALL_S + 0.1, 0.1, 0) == "return"
    assert r.step(t2 + 2 * STALL_S + 0.2, 0.1, 0) == "clear"      # after "return" the ladder starts again
    assert r.step(t2 + 2 * STALL_S + 1.0, 1.0, 0) is None         # progress resets the ladder
    assert r.step(t2 + 3 * STALL_S + 1.1, 1.0, 0) == "clear"
    q = Recovery()
    assert q.step(0, 0, 0, active=False) is None and q.step(100, 0, 0, active=False) is None   # paused: never fires


def test_sweep_escape_moves_away_before_turning():
    import numpy as np
    from core.limo import sweep_escape, EDGE_V
    assert sweep_escape(None, None) is None
    assert sweep_escape(np.array([[0.5, 0.0]]), None) is None                 # far: turning is safe
    assert sweep_escape(np.array([[-0.10, 0.15]]), None) == EDGE_V            # leg behind-left: edge forward
    assert sweep_escape(np.array([[0.10, 0.15]]), None) == EDGE_V             # leg ahead-left, way ahead clear: forward
    behind = np.array([[-0.2, 0.0]])
    box = np.array([[0.10, 0.15], [0.20, 0.0]])
    assert sweep_escape(box, behind) == 0.0                                   # boxed in: do not move or turn
    assert sweep_escape(np.array([[0.09, -0.095]]), None) is None             # inside the body: self-hit, ignored


def test_turn_clear_is_directional():
    import numpy as np
    from core.limo import turn_clear
    front_left = np.array([[0.13, 0.15]])        # 0.20 m at +49 deg, like the robot run of 16 Dec
    assert turn_clear(front_left, -0.6)          # turning right moves the body away from it
    assert not turn_clear(front_left, +0.6)      # turning left swings the front-left corner into it
    assert turn_clear(np.array([[0.05, -0.05]]), 0.6)   # inside the body: ignored (self-hit / old mark)
    assert turn_clear(None, 0.6)


def test_bumper_stop_turns_away_instead_of_freezing():
    import numpy as np
    from core.limo import LimoRobot

    class IO:
        def __init__(self):
            self.sent = []
        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    io = IO()
    r = LimoRobot(io)
    r.scan_points = lambda: np.array([[0.22, 0.05]])   # obstacle ahead, slightly left
    r._send(0.15)
    v, w = io.sent[-1]
    assert v == 0.0 and w < 0.0                         # stopped and turning right, away from it


def test_floor_fit_impossible_for_the_mounting_is_rejected():
    from core.depth import DepthObstacles
    depth, k = _synthetic_depth()                     # true camera 0.15 m, 10 deg
    cam = DepthObstacles(cam_x=0.1, height_m=0.15, pitch_deg=0.0, stride=2)   # profile says 0 deg: 10 deg is impossible
    cam.set_intrinsics(k)
    assert cam.fit_floor(depth) is None and cam.rejected is not None
    assert abs(cam.height_m - 0.15) < 1e-9 and abs(cam.pitch_deg) < 1e-9   # profile plane kept


def test_wavefront_no_corner_cut_blocks_diagonal_gap():
    from agents import FrontierAgent
    import agents.frontier_agent as fam
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-1.0, 1.0, -1.0, 1.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    grid.grid_log_odds[4, 5] = grid.l_max
    grid.grid_log_odds[5, 4] = grid.l_max
    diag = float(np.float32(grid.res * 1.41421356))
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.no_corner_cut = False
    d_cut, _ = fa._compute_geodesic_field(4, 4)
    assert abs(float(d_cut[5, 5]) - diag) < 1e-6
    fa.no_corner_cut = True
    d_nocut, _ = fa._compute_geodesic_field(4, 4)
    assert np.isfinite(d_nocut[5, 5]) and float(d_nocut[5, 5]) > diag + 1e-4
    if fam._wavefront_kernel is not None:
        saved, fam._wavefront_kernel = fam._wavefront_kernel, None
        try:
            d_py, _ = fa._compute_geodesic_field(4, 4)
        finally:
            fam._wavefront_kernel = saved
        assert d_nocut.tobytes() == d_py.tobytes()


def test_finish_keep_exploring_does_not_end_early_until_force_return():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[10:71, 10:71] = grid.l_max
    grid.grid_log_odds[11:70, 11:70] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.keep_exploring = True
    fa.force_return = False
    fa.return_point = (0.0, 0.0)
    dist, infl = fa._compute_geodesic_field(*grid.world_to_grid(0.1, 0.0))
    fa._finish(10.0, 0.1, 0.0, dist, infl, "test")
    assert not fa.returned
    fa.force_return = True
    assert fa._finish(20.0, 0.1, 0.0, dist, infl, "test") is None
    assert fa.returned


def test_finish_forgives_blacklisted_targets_with_cooldown():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[10:71, 10:71] = grid.l_max
    grid.grid_log_odds[11:70, 11:70] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.keep_exploring = True
    fa.retired.add("frontier", 20, 20)
    fa.failed_places.add("fail", 0.5, 0.5)
    fa.patrol_failed.add("fail", -0.5, -0.5)
    fa._last_forgive_t = -100.0
    dist, infl = fa._compute_geodesic_field(*grid.world_to_grid(0.0, 0.0))
    assert fa._finish(20.0, 0.0, 0.0, dist, infl, "No candidate left.") is None
    assert fa.second_chances == 1
    assert fa.retired.count == 0 and fa.failed_places.count == 0 and fa.patrol_failed.count == 0
    assert fa._last_forgive_t == 20.0
    fa.retired.add("frontier", 25, 25)
    fa._finish(30.0, 0.0, 0.0, dist, infl, "No candidate left.")
    assert fa.second_chances == 1 and fa.retired.count == 1


def test_finish_temp_return_clears_on_arrival_without_ending_mission():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.keep_exploring = True
    fa.temp_return = True
    fa.force_return = False
    fa.return_point = (0.0, 0.0)
    assert fa._finish(10.0, 0.1, 0.0, None, None, "Stuck: backing off along the way home.") is None
    assert not fa.temp_return and not fa.returned
