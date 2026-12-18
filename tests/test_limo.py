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


def test_pinned_robot_reverses_when_rear_clear_up_to_limit():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pts = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])

    r0 = limo.LimoRobot(IO())
    r0.scan_points = lambda: pts
    r0._send(0.15)
    assert r0.io.sent[-1] == (0.0, 0.0) and r0.reverse_steps == 0

    r0.rear_clear = lambda: False
    r0._send(0.15)
    assert r0.io.sent[-1] == (0.0, 0.0) and r0.reverse_steps == 0

    io = IO()
    r = limo.LimoRobot(io)
    r.scan_points = lambda: pts
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(150):
            clock[0] += 0.05
            r._send(0.15)
    finally:
        limo.time.monotonic = orig_monotonic
    expected_steps = int(round(limo.REVERSE_MAX_M / (limo.REVERSE_V * 0.05)))
    assert r.reverse_steps == expected_steps
    assert io.sent[0] == (-limo.REVERSE_V, 0.0)
    assert io.sent[expected_steps - 1] == (-limo.REVERSE_V, 0.0)
    assert io.sent[expected_steps] == (0.0, 0.0)
    assert io.sent[-1] == (0.0, 0.0)


def test_camera_layer_expire():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid as OccupancyGrid
    g = OccupancyGrid(-2, 2, -2, 2, 0.05)
    layer = CameraLayer(g.grid_log_odds.shape)
    box = np.array([[1.0, 0.0]])
    for _ in range(4):
        layer.update(g, box, np.zeros((0, 2)), t=0.0)
    gx, gy = g.world_to_grid(1.0, 0.0)
    assert layer.occupied()[gy, gx]
    layer.update(g, np.zeros((0, 2)), box, t=0.5)
    layer.update(g, np.zeros((0, 2)), box, t=29.0)
    assert layer.expire(29.0, 30.0) == 0 and layer.occupied()[gy, gx]
    layer.update(g, np.zeros((0, 2)), box, t=31.0)
    assert layer.occupied()[gy, gx]
    keep = np.zeros(layer.L.shape, bool)
    keep[gy, gx] = True
    assert layer.expire(31.0, 30.0, keep_mask=keep) == 0 and layer.occupied()[gy, gx]
    assert layer.expire(31.0, 30.0) == 1 and not layer.occupied()[gy, gx] and layer.L[gy, gx] == 0.0


def test_frontier_second_chance_limit():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[10:71, 10:71] = grid.l_max
    grid.grid_log_odds[11:70, 11:70] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.keep_exploring = True
    dist, infl = fa._compute_geodesic_field(*grid.world_to_grid(0.0, 0.0))
    for i, t in enumerate((0.0, 16.0, 32.0, 48.0)):
        fa.retired.add("frontier", 20 + i, 20)
        fa._finish(t, 0.0, 0.0, dist, infl, "No candidate left.")
    assert fa.second_chances == 3
    assert fa.retired.count == 1
    assert fa.state == "MISSION_COMPLETE"
    fa._finish(61.0, 0.0, 0.0, dist, infl, "No candidate left.")
    assert fa.second_chances == 4 and fa.retired.count == 0


def test_reverse_budget_requires_real_forward_progress_before_reset():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    pts = [pinned]
    r = limo.LimoRobot(IO())
    r.scan_points = lambda: pts[0]
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(125):
            clock[0] += 0.05
            r._send(0.15)
        expected_steps = int(round(limo.REVERSE_MAX_M / (limo.REVERSE_V * 0.05)))
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)

        # Creep 0.10 m forward (10 steps * 0.20 m/s * 0.05 s): not enough to reset reverse budget.
        pts[0] = None
        for _ in range(10):
            clock[0] += 0.05
            r._send(0.20)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)

        # Travel 0.30 m forward (30 steps * 0.20 m/s * 0.05 s): budget resets and reverse is allowed again.
        pts[0] = None
        for _ in range(30):
            clock[0] += 0.05
            r._send(0.20)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps > expected_steps and r.io.sent[-1] == (-limo.REVERSE_V, 0.0)
    finally:
        limo.time.monotonic = orig_monotonic


def test_reverse_total_cap_per_60s_window():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    pts = [pinned]
    r = limo.LimoRobot(IO())
    r.scan_points = lambda: pts[0]
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(3):
            pts[0] = pinned
            for _ in range(125):
                clock[0] += 0.05
                r._send(0.15)
            pts[0] = None
            for _ in range(30):
                clock[0] += 0.05
                r._send(0.20)
        # 0.90 m reversed so far; 4th escape stops at REVERSE_TOTAL_MAX_M (1.0 m) inside the 60 s window.
        pts[0] = pinned
        for _ in range(60):
            clock[0] += 0.05
            r._send(0.15)
        total_steps = int(round(limo.REVERSE_TOTAL_MAX_M / (limo.REVERSE_V * 0.05)))
        assert r.reverse_steps == total_steps and r.io.sent[-1] == (0.0, 0.0)

        # Even after 0.30 m forward, still capped within 60 s.
        pts[0] = None
        for _ in range(30):
            clock[0] += 0.05
            r._send(0.20)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps == total_steps

        # Once the 60 s window rolls past old entries, reversing is allowed again.
        clock[0] += 60.1
        r._send(0.15)
        assert r.reverse_steps > total_steps and r.io.sent[-1] == (-limo.REVERSE_V, 0.0)
    finally:
        limo.time.monotonic = orig_monotonic


def test_rear_clear_exception_blocks_reverse():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    r = limo.LimoRobot(IO())
    r.scan_points = lambda: pinned

    def boom():
        raise RuntimeError("rear check failed")

    r.rear_clear = boom
    r._send(0.15)
    assert r.io.sent[-1] == (0.0, 0.0) and r.reverse_steps == 0


def test_camera_layer_expire_only_when_reobserved():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid as OccupancyGrid
    g = OccupancyGrid(-2, 2, -2, 2, 0.05)
    layer = CameraLayer(g.grid_log_odds.shape)
    unseen = np.array([[1.0, 0.0]])
    reseen = np.array([[0.5, 0.5]])
    for _ in range(3):
        layer.update(g, np.vstack([unseen, reseen]), np.zeros((0, 2)), t=0.0)
    ux, uy = g.world_to_grid(1.0, 0.0)
    rx, ry = g.world_to_grid(0.5, 0.5)
    assert layer.occupied()[uy, ux] and layer.occupied()[ry, rx]
    assert layer.expire(100.0, 30.0) == 0 and layer.occupied()[uy, ux] and layer.occupied()[ry, rx]
    layer.update(g, np.zeros((0, 2)), reseen, t=40.0)
    assert layer.occupied()[ry, rx]
    assert layer.expire(40.0, 30.0) == 0 and layer.occupied()[ry, rx]
    layer.update(g, np.zeros((0, 2)), reseen, t=71.0)
    assert layer.occupied()[ry, rx]
    assert layer.expire(71.0, 30.0) == 1
    assert layer.occupied()[uy, ux]
    assert not layer.occupied()[ry, rx] and layer.L[ry, rx] == 0.0


def test_flip_flop_turning_does_not_rearm_reverse_budget():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    pts = [pinned]
    r = limo.LimoRobot(IO())
    r.scan_points = lambda: pts[0]
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(125):
            clock[0] += 0.05
            r._send(0.15)
        expected_steps = int(round(limo.REVERSE_MAX_M / (limo.REVERSE_V * 0.05)))
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)

        # Left/right flip-flopping sums > 45 deg in abs(w)*dt but cancels net turn and must not re-arm.
        pts[0] = None
        for i in range(60):
            clock[0] += 0.05
            r.turn_in_place(0.6 if i % 2 == 0 else -0.6)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)

        # A continuous net turn >= 45 deg in one direction does re-arm.
        pts[0] = None
        for _ in range(30):
            clock[0] += 0.05
            r.turn_in_place(0.6)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps > expected_steps and r.io.sent[-1] == (-limo.REVERSE_V, 0.0)
    finally:
        limo.time.monotonic = orig_monotonic


def test_edging_does_not_rearm_reverse_budget():
    class IO:
        def __init__(self):
            self.sent = []

        def cmd_vel(self, v, w):
            self.sent.append((v, w))

    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    edge_pts = np.array([[-0.10, 0.15], [-0.10, -0.15]])
    pts = [pinned]
    r = limo.LimoRobot(IO())
    r.scan_points = lambda: pts[0]
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(125):
            clock[0] += 0.05
            r._send(0.15)
        expected_steps = int(round(limo.REVERSE_MAX_M / (limo.REVERSE_V * 0.05)))
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)

        # Edging at EDGE_V (0.06 m/s) for 0.36 m (> REVERSE_MAX_M) must not re-arm reversing.
        pts[0] = edge_pts
        for _ in range(120):
            clock[0] += 0.05
            r.turn_in_place(0.6)
        assert r.io.sent[-1] == (limo.EDGE_V, 0.0)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps == expected_steps and r.io.sent[-1] == (0.0, 0.0)
    finally:
        limo.time.monotonic = orig_monotonic


def test_odometry_forward_distance_gates_reverse_reset():
    io = FakeIO()
    io.odom_pose = (0.0, 0.0, 0.0)
    a84 = math.radians(84.0)
    pinned = np.array([[0.13 * math.cos(a84), 0.13 * math.sin(a84)], [0.20, 0.0]])
    pts = [pinned]
    r = limo.LimoRobot(io)
    r.scan_points = lambda: pts[0]
    r.rear_clear = lambda: True
    clock = [100.0]
    orig_monotonic = limo.time.monotonic
    limo.time.monotonic = lambda: clock[0]
    try:
        for _ in range(125):
            clock[0] += 0.05
            r._send(0.15)
        expected_steps = int(round(limo.REVERSE_MAX_M / (limo.REVERSE_V * 0.05)))
        assert r.reverse_steps == expected_steps and io.sent[-1] == (0.0, 0.0)

        # Wheels spinning in place (odometry unchanged) must not re-arm reversing.
        pts[0] = None
        for _ in range(40):
            clock[0] += 0.05
            r._send(0.20)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps == expected_steps and io.sent[-1] == (0.0, 0.0)

        # Measured forward odometry >= REVERSE_MAX_M does re-arm.
        pts[0] = None
        for i in range(1, 31):
            clock[0] += 0.05
            io.odom_pose = (0.01 * i, 0.0, 0.0)
            r._send(0.20)
        pts[0] = pinned
        for _ in range(5):
            clock[0] += 0.05
            r._send(0.15)
        assert r.reverse_steps > expected_steps and io.sent[-1] == (-limo.REVERSE_V, 0.0)
    finally:
        limo.time.monotonic = orig_monotonic


def test_camera_layer_single_view_after_absence_does_not_expire():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid as OccupancyGrid
    g = OccupancyGrid(-2, 2, -2, 2, 0.05)
    layer = CameraLayer(g.grid_log_odds.shape)
    box = np.array([[1.0, 0.0]])
    for _ in range(4):
        layer.update(g, box, np.zeros((0, 2)), t=0.0)
    gx, gy = g.world_to_grid(1.0, 0.0)
    assert layer.occupied()[gy, gx]
    layer.update(g, np.zeros((0, 2)), box, t=500.0)
    assert layer.expire(500.0, 30.0) == 0 and layer.occupied()[gy, gx]


def test_camera_layer_continuous_views_expire():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid as OccupancyGrid
    g = OccupancyGrid(-2, 2, -2, 2, 0.05)
    layer = CameraLayer(g.grid_log_odds.shape)
    box = np.array([[1.0, 0.0]])
    for _ in range(4):
        layer.update(g, box, np.zeros((0, 2)), t=0.0)
    gx, gy = g.world_to_grid(1.0, 0.0)
    for t in (100.0, 110.0, 120.0, 130.0):
        layer.update(g, np.zeros((0, 2)), box, t=t)
        assert layer.expire(t, 30.0) == 0 and layer.occupied()[gy, gx]
    layer.update(g, np.zeros((0, 2)), box, t=131.0)
    assert layer.occupied()[gy, gx]
    assert layer.expire(131.0, 30.0) == 1 and not layer.occupied()[gy, gx] and layer.L[gy, gx] == 0.0


def test_publish_odometry_only_feeds_actuation_during_spin():
    from agents import LocomotionAgent

    class FakeRobot:
        def get_odometry_imu_delta(self, dt, speed):
            return 0.0, 0.05

    bus = MessageBus()
    acts = []
    bus.subscribe("control/actuation", acts.append)
    loco = LocomotionAgent(bus, robot_driver=FakeRobot())
    loco.publish_odometry_only(1.0)
    loco.publish_odometry_only(1.05)
    assert len(acts) == 2
    assert all(a.gyro_dyaw == 0.05 and a.state_str == "RECOVERY_SPIN" for a in acts)
    assert loco.state_str == "RECOVERY_SPIN"


def test_backoff_near_start_picks_farthest_visited_point_within_3m():
    from agents import FrontierAgent
    from agents.bus import PoseMsg
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-1.0, 5.0, -1.0, 1.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    bus = MessageBus()
    targets = []
    bus.subscribe("frontier/target", targets.append)
    fa = FrontierAgent(bus, grid_ref=grid)
    fa.keep_exploring = True
    fa.temp_return = True
    fa.force_return = False
    fa.return_point = (0.0, 0.0)
    fa.return_radius = 0.50
    fa.on_pose(PoseMsg(timestamp=1.0, x=0.2, y=0.0, yaw=0.0))
    fa.visited_positions = [(0.7, 0.0), (1.7, 0.0), (2.7, 0.0), (4.2, 0.0)]
    tgt = fa.select_frontier(1.0)
    assert tgt is not None
    assert fa.temp_return is True
    assert abs(tgt.target_wx - 2.7) < 0.06 and abs(tgt.target_wy) < 0.06
    assert len(targets) == 1 and targets[0] == tgt
    tgt2 = fa.select_frontier(2.0)
    assert tgt2 is not None and (tgt2.target_gx, tgt2.target_gy) == (tgt.target_gx, tgt.target_gy)


def test_backoff_near_start_clears_temp_return_when_no_candidate():
    from agents import FrontierAgent
    from agents.bus import PoseMsg
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-1.0, 5.0, -1.0, 1.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.keep_exploring = True
    fa.temp_return = True
    fa.force_return = False
    fa.return_point = (0.0, 0.0)
    fa.return_radius = 0.50
    fa.on_pose(PoseMsg(timestamp=1.0, x=0.2, y=0.0, yaw=0.0))
    fa.visited_positions = [(0.7, 0.0), (4.2, 0.0)]
    tgt = fa.select_frontier(1.0)
    assert tgt is None
    assert fa.temp_return is False and fa.returned is False


def test_slam_zupt_holds_pose_when_still():
    from agents import SLAMAgent
    from agents.bus import ScanMsg
    bus = MessageBus()
    slam = SLAMAgent(bus, initial_x=1.0, initial_y=2.0, initial_yaw=0.3)
    slam.zupt = True
    slam.accum_odom_dx = 0.0
    slam.accum_odom_dy = 0.0
    slam.accum_odom_dyaw = 0.0
    slam.on_scan(ScanMsg(timestamp=1.0, points_2d=np.array([[2.0, 0.0], [2.0, 0.5], [1.5, 1.0]])))

    called = [0]
    orig_update = slam.pose_estimator.update

    def boom(*a, **k):
        called[0] += 1
        raise RuntimeError("pose_estimator.update should not be called")

    slam.pose_estimator.update = boom
    slam.step(1.0)
    p = slam.pose_estimator.pose
    assert called[0] == 0 and slam.error_count == 0
    assert abs(p.x - 1.0) < 1e-9 and abs(p.y - 2.0) < 1e-9 and abs(p.yaw - 0.3) < 1e-9

    slam.zupt = False
    slam.pose_estimator.update = lambda *a, **k: (called.__setitem__(0, called[0] + 1), orig_update(*a, **k))[1]
    slam.step(1.1)
    assert called[0] == 1 and slam.error_count == 0


def test_table_beside_robot_allows_straight_edging_not_turning():
    xs = np.arange(-0.30, 0.301, 0.02)
    table = np.column_stack([xs, np.full_like(xs, 0.14)])
    assert not limo.turn_clear(table, +0.6)
    assert not limo.turn_clear(table, -0.6)
    assert limo.sweep_escape(table, None) == limo.EDGE_V

    io = FakeIO()
    r = limo.LimoRobot(io)
    r.scan_points = lambda: table
    r.turn_in_place(0.6)
    v, w = io.sent[-1]
    assert v == limo.EDGE_V and v > 0.0 and w == 0.0


def test_table_beside_and_wall_in_front_blocks_edging():
    xs = np.arange(-0.30, 0.301, 0.02)
    table = np.column_stack([xs, np.full_like(xs, 0.14)])
    ys = np.arange(-0.20, 0.201, 0.02)
    wall = np.column_stack([np.full_like(ys, 0.22), ys])
    assert limo.sweep_escape(np.vstack([table, wall]), None) == 0.0


def test_clear_straight_ahead_uses_narrow_body_strip():
    assert limo.clear_straight_ahead(np.array([[0.2, 0.125]]))
    assert not limo.clear_straight_ahead(np.array([[0.2, 0.10]]))


def test_return_reserve_s():
    from ros2_main import return_reserve_s
    assert abs(return_reserve_s(3.5, 0.15) - 44.2) < 0.1
    assert return_reserve_s(0, 0.15) == 15.0


def test_depth_input_skips_fast_turns_and_allows_slow_turns():
    from core.grid import BayesianOccupancyGrid
    from ros2_main import DepthInput, turning_too_fast

    assert turning_too_fast(None, 0.5, 0.5, 0.35) is False
    assert turning_too_fast((0.0, 0.5), 0.5, 0.5, 0.35) is False
    assert turning_too_fast((3.1, 0.0), -3.1, 0.5, 0.35) is False   # wrapped delta ~0.083 rad -> 0.17 rad/s

    arr = np.full((12, 16), 1.0, dtype=np.float32)
    msg = SimpleNamespace(data=arr.tobytes(), height=12, width=16, step=16 * 4, encoding="32FC1")
    grid = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)

    d_fast = DepthInput({}, grid)
    d_fast.cam.set_intrinsics([100.0, 0.0, 8.0, 0.0, 100.0, 6.0, 0.0, 0.0, 1.0])
    d_fast.on_image(msg)
    assert d_fast.step(SimpleNamespace(x=0.0, y=0.0, yaw=0.0), False, t=0.0) is True
    d_fast.on_image(msg)
    assert d_fast.step(SimpleNamespace(x=0.0, y=0.0, yaw=0.5), False, t=0.5) is False
    assert d_fast.skipped_turning == 1 and d_fast.done_seq == d_fast.seq and d_fast.frames == 1

    d_slow = DepthInput({}, grid)
    d_slow.cam.set_intrinsics([100.0, 0.0, 8.0, 0.0, 100.0, 6.0, 0.0, 0.0, 1.0])
    d_slow.on_image(msg)
    assert d_slow.step(SimpleNamespace(x=0.0, y=0.0, yaw=0.0), False, t=0.0) is True
    d_slow.on_image(msg)
    assert d_slow.step(SimpleNamespace(x=0.0, y=0.0, yaw=0.05), False, t=0.5) is True
    assert d_slow.skipped_turning == 0 and d_slow.frames == 2


def test_limo_profile_narrow_clearance():
    import json
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "scenes", "limo.json")
    with open(path, encoding="utf-8") as f:
        cfg = json.load(f)
    assert cfg["graded_cost"] is True
    assert cfg["narrow_clearance_m"] == 0.15


def test_score_frontiers_prefers_ahead_with_turn_cost():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-4.0, 4.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.turn_cost_m = 4.0
    ahead = (*grid.world_to_grid(2.0, 0.0), 10)
    behind = (*grid.world_to_grid(-2.0, 0.0), 10)
    assert fa._score_frontiers([(behind, 2.0), (ahead, 2.0)], 0.0, 0.0, r_yaw=0.0) == ahead


def test_score_frontiers_far_penalty_beats_novelty_behind():
    from agents import FrontierAgent
    from core.grid import BayesianOccupancyGrid
    grid = BayesianOccupancyGrid(-12.0, 5.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    fa = FrontierAgent(MessageBus(), grid_ref=grid)
    fa.turn_cost_m = 4.0
    fa.far_m = 4.0
    fa.far_cost_per_m = 1.0
    fa.visited_positions = [(0.0, 0.0)]
    ahead = (*grid.world_to_grid(3.0, 0.0), 10)
    behind = (*grid.world_to_grid(-10.0, 0.0), 20)
    assert fa._score_frontiers([(behind, 10.0), (ahead, 3.0)], 0.0, 0.0, r_yaw=0.0) == ahead


def test_frontier_agent_turn_and_far_defaults():
    from agents.frontier_agent import DOOR_TURN_COST_M, FrontierAgent
    fa = FrontierAgent(MessageBus())
    assert fa.turn_cost_m == DOOR_TURN_COST_M
    assert fa.far_m is None
    assert fa.far_cost_per_m == 0.0


def test_free_distances_wall_ahead_and_open_side():
    ys = np.linspace(-1.0, 1.0, 41)
    wall = np.column_stack([np.full_like(ys, 0.5), ys])
    d0, d90 = limo.free_distances(wall, [0.0, 90.0])
    assert abs(d0 - (0.5 - limo.HALF_LENGTH)) < 0.03
    assert abs(d90 - 2.0) < 1e-9


def test_pick_escape_bearing_avoids_left_wall_and_reports_all_blocked():
    xs, ys = np.meshgrid(np.linspace(0.0, 0.6, 25), np.linspace(0.15, 1.0, 35))
    left_wall = np.column_stack([xs.ravel(), ys.ravel()])
    b, free = limo.pick_escape_bearing(left_wall, 60.0)
    assert b is not None and b <= 0.0 and free >= 0.8

    ang = np.radians(np.arange(0, 360, 5))
    ring = np.column_stack([0.3 * np.cos(ang), 0.3 * np.sin(ang)])
    b_all, free_all = limo.pick_escape_bearing(ring, 0.0)
    assert b_all is None and free_all < 0.8


def test_fit_floor_accepts_dabai_tile_noise_and_rejects_excessive_rms():
    from core.depth import DepthObstacles
    # Accept ~9.5 mm Dabai tile RMS and +2.8 deg / +4 cm tilted fit so floor pixels are not marked as obstacles.
    depth_ok, k = _synthetic_depth(h=0.226, pitch_deg=2.8, box_half_w=0.0)
    rng = np.random.RandomState(0)
    dh_ok = rng.normal(0.0, 0.010, depth_ok.shape).astype(np.float32)
    v = np.mgrid[0:depth_ok.shape[0], 0:depth_ok.shape[1]][0]
    ry = (v - depth_ok.shape[0] / 2) / 120.0
    th_ok = math.radians(2.8)
    dz_cos_ok = math.sin(th_ok) + ry * math.cos(th_ok)
    noisy_ok = np.where(
        depth_ok > 0, np.maximum(0.0, (0.226 - dh_ok) / np.where(dz_cos_ok > 1e-3, dz_cos_ok, 1.0)), 0.0
    ).astype(np.float32)
    cam_ok = DepthObstacles(cam_x=0.1, height_m=0.186, pitch_deg=0.0, stride=2)
    cam_ok.set_intrinsics(k)
    fit = cam_ok.fit_floor(noisy_ok)
    assert fit is not None and 0.006 < fit["rms_m"] <= 0.011
    assert abs(cam_ok.height_m - 0.226) < 0.015 and abs(cam_ok.pitch_deg - 2.8) < 1.0

    # Reject genuinely noisy non-planar cloud (> 11 mm RMS).
    depth, k = _synthetic_depth(h=0.18, pitch_deg=5.0, box_half_w=0.0)
    dh = rng.normal(0.0, 0.025, depth.shape).astype(np.float32)
    th = math.radians(5.0)
    dz_cos = math.sin(th) + ry * math.cos(th)
    noisy = np.where(depth > 0, np.maximum(0.0, (0.18 - dh) / np.where(dz_cos > 1e-3, dz_cos, 1.0)), 0.0).astype(np.float32)
    cam = DepthObstacles(cam_x=0.1, height_m=0.18, pitch_deg=5.0, stride=2)
    cam.set_intrinsics(k)
    assert cam.fit_floor(noisy) is None
    assert cam.rejected is not None and "rms_m" in cam.rejected and cam.rejected["rms_m"] > 0.011
    assert abs(cam.height_m - 0.18) < 1e-9 and abs(cam.pitch_deg - 5.0) < 1e-9


def test_graded_cost_passes_narrow_door_and_stays_clear_in_open():
    from agents import FrontierAgent
    import agents.frontier_agent as fam
    from core import planner
    from core.grid import BayesianOccupancyGrid

    grid = BayesianOccupancyGrid(-3.0, 3.0, -3.0, 3.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    wx, _ = grid.world_to_grid(0.0, 0.0)
    gy0 = grid.world_to_grid(0.0, -0.20)[1]
    grid.grid_log_odds[:, wx] = grid.l_max
    grid.grid_log_odds[gy0:gy0 + 8, wx] = grid.l_min   # 0.40 m free gap (closed by 0.20 m flat margin)

    saved_graded = planner.GRADED_COST
    try:
        planner.GRADED_COST = False
        assert planner.a_star_search(grid, grid.world_to_grid(-1.5, 0.0), grid.world_to_grid(1.5, 0.0),
                                     clearance_cells=4) == []

        planner.GRADED_COST = True
        s = grid.world_to_grid(-1.5, 0.0)
        g = grid.world_to_grid(1.5, 0.0)
        path = planner.a_star_search(grid, s, g)
        assert path and path[-1][0] > 1.3
        fa = FrontierAgent(MessageBus(), grid_ref=grid)
        dist_numba, _ = fa._compute_geodesic_field(*s)
        assert np.isfinite(dist_numba[g[1], g[0]])
        if fam._dijkstra_kernel is not None:
            saved_k, fam._dijkstra_kernel = fam._dijkstra_kernel, None
            try:
                dist_py, _ = fa._compute_geodesic_field(*s)
            finally:
                fam._dijkstra_kernel = saved_k
            assert np.allclose(dist_numba, dist_py, equal_nan=True)

        # In open space around a single obstacle cell, smooth_path keeps >= 0.30 m clearance.
        open_grid = BayesianOccupancyGrid(-3.0, 3.0, -3.0, 3.0, 0.05)
        open_grid.grid_log_odds[:] = open_grid.l_min
        ox, oy = open_grid.world_to_grid(0.0, 0.0)
        open_grid.grid_log_odds[oy, ox] = open_grid.l_max
        p_open = planner.a_star_search(open_grid, open_grid.world_to_grid(-1.5, 0.0),
                                       open_grid.world_to_grid(1.5, 0.0))
        sp = planner.smooth_path(open_grid, p_open)
        assert min(math.hypot(px, py) for px, py in sp) >= 0.30
    finally:
        planner.GRADED_COST = saved_graded


def test_depth_input_uses_timestamped_pose_and_suppresses_lidar_walls():
    from collections import deque
    from core.depth import filter_near_lidar
    from core.grid import BayesianOccupancyGrid
    from ros2_main import DepthInput, lookup_pose

    grid = BayesianOccupancyGrid(-2.0, 3.0, -2.0, 2.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    # Put a lidar wall at x = 2.0
    lx, ly = grid.world_to_grid(2.0, 0.0)
    grid.grid_log_odds[ly - 4:ly + 5, lx] = grid.l_max
    filtered = filter_near_lidar(grid, np.array([[2.04, 0.0], [1.0, 0.0]]), np.zeros(grid.grid_log_odds.shape, bool),
                                 radius_m=0.10)
    assert len(filtered) == 1 and abs(filtered[0, 0] - 1.0) < 1e-9

    # Depth frame stamped at t=10.0 (robot at x=0) processed when robot has moved to x=0.4 at t=10.2.
    arr = np.full((12, 16), 1.0, dtype=np.float32)
    msg = SimpleNamespace(data=arr.tobytes(), height=12, width=16, step=16 * 4, encoding="32FC1",
                          header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0)))
    hist = deque([(10.0, 0.0, 0.0, 0.0, 0.0), (10.2, 0.4, 0.0, 0.0, 0.0)])
    assert lookup_pose(hist, 10.0) == (0.0, 0.0, 0.0, 0.0)

    di = DepthInput({}, grid)
    di.cam.set_intrinsics([100.0, 0.0, 8.0, 0.0, 100.0, 6.0, 0.0, 0.0, 1.0])
    for ts in (10.0, 10.02):
        msg.header = SimpleNamespace(stamp=SimpleNamespace(sec=int(ts), nanosec=int(round((ts % 1) * 1e9))))
        di.on_image(msg)
        assert di.step(SimpleNamespace(x=0.4, y=0.0, yaw=0.0), False, t=10.2, pose_hist=hist, wz=0.0) is True
    # Obstacle at cam_x(0.10) + 1.0 = 1.10 (not 1.50 from x=0.4).
    ys, xs = np.nonzero(di.layer.occupied())
    assert len(xs) > 0 and max(grid.grid_to_world(int(x), 0)[0] for x in xs) < 1.25

    # Lagged frame captured while turning fast at t=10.4 is still skipped even after wz drops to 0 at t=10.6.
    hist_turn = deque([(10.4, 0.4, 0.0, 0.2, 0.7), (10.6, 0.4, 0.0, 0.35, 0.0)])
    msg_turn = SimpleNamespace(data=arr.tobytes(), height=12, width=16, step=16 * 4, encoding="32FC1",
                               header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=400_000_000)))
    di.on_image(msg_turn)
    assert di.step(SimpleNamespace(x=0.4, y=0.0, yaw=0.35), False, t=10.6, pose_hist=hist_turn, wz=0.0) is False
    assert di.skipped_turning == 1


def test_compiled_astar_and_vectorized_frontier_helpers():
    from agents import FrontierAgent
    from core import planner
    from core.grid import BayesianOccupancyGrid

    grid = BayesianOccupancyGrid(-3.0, 3.0, -3.0, 3.0, 0.05)
    grid.grid_log_odds[:] = grid.l_min
    grid.grid_log_odds[10:20, 60] = grid.l_max
    grid.grid_log_odds[20:100, 90] = 0.0   # unknown ribbon to trigger detect_frontiers split (> 28 cells)
    fronts = grid.detect_frontiers()
    assert len(fronts) >= 2

    saved_g = planner.GRADED_COST
    try:
        planner.GRADED_COST = True
        s = grid.world_to_grid(-1.5, 0.0)
        g = grid.world_to_grid(1.5, 0.0)
        p_numba = planner.a_star_search(grid, s, g)
        if planner._astar_kernel is not None:
            saved_k, planner._astar_kernel = planner._astar_kernel, None
            try:
                p_py = planner.a_star_search(grid, s, g)
            finally:
                planner._astar_kernel = saved_k
            assert len(p_numba) > 0 and len(p_py) > 0
            assert abs(p_numba[-1][0] - p_py[-1][0]) < 1e-6

        fa = FrontierAgent(MessageBus(), grid_ref=grid)
        dmap = np.full((grid.height, grid.width), np.inf, np.float32)
        dmap[15, 25] = 2.5
        dmap[16, 26] = 1.2
        val, cell = fa._query_geodesic_dist(dmap, 25, 25, search_radius=12)
        assert abs(val - 1.2) < 1e-5 and cell == (26, 16)
        val_inf, _ = fa._query_geodesic_dist(dmap, -5, -5, search_radius=2)
        assert not np.isfinite(val_inf)
        assert fa._visible_unknown(20, 20, 90, 50, min_need=3) == 3
    finally:
        planner.GRADED_COST = saved_g


def test_step_escape_aborts_when_pinned_and_recovers_straight():
    from ros2_main import step_escape
    io = FakeIO()
    r = limo.LimoRobot(io)
    pz = SimpleNamespace(x=0.0, y=0.0, yaw=0.0)
    # Blocked in front and on side: cannot turn or go straight -> aborts after 2.5 s instead of 10 s.
    pinned = np.array([[0.20, 0.0], [0.13, 0.15]])
    esc = {"target_yaw": -1.5, "start": (0.0, 0.0), "t0": 10.0, "drive": True,
           "prog": (0.0, 0.0, 0.0, 10.0), "tried_fwd": False}
    done1, _ = step_escape(esc, pz, pinned, 11.0, r)
    assert not done1
    done2, _ = step_escape(esc, pz, pinned, 12.6, r)
    assert done2 and io.sent[-1] == (0.0, 0.0)

    # Side obstacle blocks turn, but straight ahead is clear -> switches to driving straight after 2.0 s.
    side_only = np.array([[0.0, 0.14]])
    esc2 = {"target_yaw": -1.5, "start": (0.0, 0.0), "t0": 10.0, "drive": True,
            "prog": (0.0, 0.0, 0.0, 10.0), "tried_fwd": False}
    done3, _ = step_escape(esc2, pz, side_only, 12.1, r)
    assert not done3 and esc2["tried_fwd"] is True and io.sent[-1][0] > 0.0
