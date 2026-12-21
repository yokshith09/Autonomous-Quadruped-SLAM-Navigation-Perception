"""LIMO: safety check, manoeuvre planner, bump detection, scan-to-map matching, lidar map and coverage. The situations
come from robot runs that failed (named in each test). They replace the tests of the removed rules (turn away, edge
forward, capped reverse, look-and-go): what is tested now is the outcome, not the rule."""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

pytest.importorskip("numba")
from core import local_motion as lm

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LEGS_111233 = np.array([[0.20, 0.01], [-0.06, -0.31], [0.20, -0.44], [-0.09, 0.25]])   # run limo_20261221_111233, t = 145 s


def line(x0, y0, x1, y1, n=60):
    return np.column_stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)])


POCKET = np.vstack([line(-0.3, 0.165, 0.45, 0.165), line(-0.3, -0.205, 0.45, -0.205), line(0.245, -0.2, 0.245, 0.17)])


def body_clearance(pts, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return float(np.min(np.maximum(np.abs(c * dx + s * dy) - lm.HL, np.abs(-s * dx + c * dy) - lm.HW)))


def drive(pts, target, back_out=False, plans=6):
    """Plan and execute with ideal motion and the safety check. -> pose, least clearance, commands"""
    x = y = yaw = 0.0
    least, cmds = 9.0, []
    for _ in range(plans):
        c, s = math.cos(yaw), math.sin(yaw)
        local = np.column_stack([c * (pts[:, 0] - x) + s * (pts[:, 1] - y), -s * (pts[:, 0] - x) + c * (pts[:, 1] - y)])
        tx, ty = target[0] - x, target[1] - y
        moves = lm.plan_manoeuvre(local, (c * tx + s * ty, -s * tx + c * ty), back_out=back_out)
        if not moves:
            break
        m, refused = lm.Manoeuvre(moves, x, y, yaw), False
        while True:
            cmd = m.step(x, y, yaw, refused)
            if cmd is None or m.refused_s > 0.5:
                break
            c, s = math.cos(yaw), math.sin(yaw)
            local = np.column_stack([c * (pts[:, 0] - x) + s * (pts[:, 1] - y),
                                     -s * (pts[:, 0] - x) + c * (pts[:, 1] - y)])
            v, w = lm.safe_cmd(local, *cmd, margin=0.006)
            refused = v == 0.0 and w == 0.0
            yaw += w * 0.05
            x, y = x + v * 0.05 * math.cos(yaw), y + v * 0.05 * math.sin(yaw)
            cmds.append((v, w))
            least = min(least, body_clearance(pts, x, y, yaw))
        if math.hypot(x, y) > 0.5:
            break
    return (x, y, yaw), least, cmds


def test_safe_cmd_stops_slows_and_lets_the_robot_leave():
    wall = lambda d: line(lm.HL + d, -0.3, lm.HL + d, 0.3)
    assert lm.safe_cmd(wall(0.03), 0.15, 0.0) == (0.0, 0.0)
    assert 0.0 < lm.safe_cmd(wall(0.09), 0.15, 0.0)[0] < 0.15
    assert lm.safe_cmd(wall(0.30), 0.15, 0.0) == (0.15, 0.0)
    assert lm.safe_cmd(wall(0.005), -0.08, 0.0) == (-0.08, 0.0)            # touching: backwards is allowed


def test_safe_cmd_turn_is_directional_and_a_table_beside_does_not_stop_straight_driving():
    front_left = np.array([[0.15, 0.125]])
    assert lm.safe_cmd(front_left, 0.0, 0.6) == (0.0, 0.0)
    assert lm.safe_cmd(front_left, 0.0, -0.6) == (0.0, -0.6)
    table = line(-0.3, lm.HW + 0.015, 0.8, lm.HW + 0.015)                  # run limo_20261217_145055: 80 s frozen here
    assert lm.safe_cmd(table, 0.10, 0.0) == (0.10, 0.0)


def test_leaves_the_chair_legs_of_run_111233_without_touching_or_rocking():
    (x, y, _), least, cmds = drive(LEGS_111233, (1.5, 0.0))
    assert math.hypot(x, y) > 0.5 and least > 0.0
    w = np.array([c[1] for c in cmds if abs(c[1]) > 0.3])
    assert np.count_nonzero(np.diff(np.sign(w))) <= 6                      # the robot had swapped direction 90 times


def test_backs_out_of_a_pocket_too_narrow_to_turn_in():                    # like run limo_20261217_131439
    (x, y, _), least, cmds = drive(POCKET, (-0.9, 0.0), back_out=True)
    assert x < -0.3 and least > 0.0 and min(c[0] for c in cmds) < 0.0


def test_plans_a_way_out_while_touching_something():
    frame = np.vstack([line(-0.05, -0.105, 0.12, -0.105), line(-0.05, -0.12, 0.12, -0.12)])   # door frame, 5 mm inside
    moves = lm.plan_manoeuvre(frame, (0.8, 0.3))
    assert moves and sum(abs(a) for k, a in moves if k == "drive") > 0.1


def test_first_move_of_a_plan_always_passes_the_safety_check():
    rng = np.random.default_rng(3)
    planned = 0
    for _ in range(60):                                                    # points all round, many touching the body
        a, d = rng.uniform(-math.pi, math.pi, 5), rng.uniform(0.0, 0.10, 5)
        x, y = np.cos(a), np.sin(a)
        k = np.minimum(lm.HL / np.maximum(np.abs(x), 1e-9), lm.HW / np.maximum(np.abs(y), 1e-9)) + d
        pts = np.column_stack([k * x, k * y])
        moves = lm.plan_manoeuvre(pts, (0.8, 0.0))
        if moves:
            planned += 1
            kind, amount = moves[0]
            cmd = (0.0, math.copysign(0.6, amount)) if kind == "turn" else (math.copysign(0.08, amount), 0.0)
            assert lm.safe_cmd(pts, *cmd, margin=lm.EXEC_MARGIN) == cmd
    assert planned > 30


def test_bump_is_noticed_and_the_same_push_refused():
    b = lm.BumpSensor()
    hits = [b.step(0.05 * i, 0.0, 0.8, 0.0, 0.0, 0.05, (0.0, 0.0, 0.0)) for i in range(30)]   # turning, gyro says no
    assert any(hits)
    pts = np.array(b.points)[:, :2]
    assert lm.safe_cmd(pts, 0.0, 0.8, 0.006) == (0.0, 0.0) and lm.safe_cmd(pts, 0.08, 0.0, 0.006)[0] > 0.0
    free = lm.BumpSensor()
    assert not any(free.step(0.05 * i, 0.15, 0.0, 0.0070, 0.0, 0.05, (0.0, 0.0, 0.0)) for i in range(100))


def room_scan(x, y, yaw, rng):
    a = np.radians(np.linspace(-110, 110, 247))
    c, s = np.cos(a + yaw), np.sin(a + yaw)
    with np.errstate(divide="ignore"):
        r = np.minimum(np.where(c > 0, (3.0 - x) / c, (-2.0 - x) / c), np.where(s > 0, (2.0 - y) / s, (-1.5 - y) / s))
    r = r + rng.normal(0, 0.008, len(r))
    return np.column_stack([r * np.cos(a), r * np.sin(a)])


def test_scan_map_corrects_wheel_slip():
    from core.scan_map import ScanMapEstimator
    rng = np.random.default_rng(1)
    e = ScanMapEstimator(0.0, 0.0, 0.0)
    x, y, yaw = 0.0, -0.8, 0.0
    e.pose.y = -0.8
    for i in range(600):
        v, w = 0.012, 0.015                                                # circles of 0.8 m radius inside the room
        yaw += w
        x, y = x + v * math.cos(yaw), y + v * math.sin(yaw)
        h = e.pose.yaw + w
        e.update(room_scan(x, y, yaw, rng), 1.08 * v * math.cos(h), 1.08 * v * math.sin(h), w + 0.0004)   # 8 % slip, gyro drift
    assert math.hypot(e.pose.x - x, e.pose.y - y) < 0.04 and abs(e.pose.yaw - math.atan2(math.sin(yaw), math.cos(yaw))) < 0.03
    assert e.accepted_n > 0.95 * e.updates_n                               # the ICP had accepted 12-48 % on the robot


def test_lidar_map_forgets_a_person_and_keeps_the_wall():
    from core.grid import BayesianOccupancyGrid
    g = BayesianOccupancyGrid(-3, 3, -3, 3, 0.05)
    g.lidar = True
    wall = line(2.02, -1.0, 2.02, 1.0, 120)
    z = lambda p: np.column_stack([p, np.full(len(p), 0.1)])
    person = np.array([[1.02, 0.02]] * 3)
    for _ in range(5):
        g.update_from_depth_points(z(np.vstack([wall[(wall[:, 1] < -0.1) | (wall[:, 1] > 0.12)], person])), (0, 0), 1)
    assert g.is_occupied(*g.world_to_grid(1.02, 0.02))
    for _ in range(20):
        g.update_from_depth_points(z(wall), (0, 0), 1)
    assert g.is_free(*g.world_to_grid(1.02, 0.02)) and g.is_occupied(*g.world_to_grid(2.02, 0.5))


def two_rooms(door=0.70):
    from core.grid import BayesianOccupancyGrid
    g = BayesianOccupancyGrid(-4, 4, -4, 4, 0.05)
    g.grid_log_odds[:] = g.l_max
    free = lambda x0, y0, x1, y1: g.grid_log_odds.__setitem__(
        (slice(g.world_to_grid(0, y0)[1], g.world_to_grid(0, y1)[1]),
         slice(g.world_to_grid(x0, 0)[0], g.world_to_grid(x1, 0)[0])), g.l_min)
    free(-1.5, -1.5, 1.0, 1.5)
    free(1.1, -1.5, 3.5, 1.5)
    free(1.0, -door / 2, 1.1, door / 2)
    return g


def test_coverage_goes_through_the_door_although_the_other_room_is_already_seen():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent
    from core import planner
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.no_corner_cut, a.return_point, old = True, (0.0, 0.0), (planner.GRADED_COST, planner.SOFT_CLEARANCE_M)
    planner.GRADED_COST = True
    try:
        for i, (x, y) in enumerate([(0.0, -0.8), (0.0, 0.0), (0.0, 0.8), (-0.8, 0.5), (0.0, 0.0)]):
            a.on_pose(PoseMsg(timestamp=float(i), x=x, y=y, yaw=0.0))
        assert not a.passes[0][g.world_to_grid(1.6, 1.0)[::-1]]            # floor behind the wall does not count
        msg = a.select_frontier(10.0)
        assert msg is not None and msg.target_wx > 1.3 and not a.returned
        assert a.level == 0
    finally:
        planner.GRADED_COST = old[0]


def test_coverage_waits_for_the_first_map_and_then_ends_at_the_start():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after = (0.0, 0.0), 5.0
    a.on_pose(PoseMsg(timestamp=0.0, x=0.05, y=0.0, yaw=0.0))
    for cov in a.passes:
        cov[:] = 1                                                         # nothing to gain
    a.select_frontier(0.0)
    assert a.level == 0 and not a.force_return                             # it had skipped the wide pass at t = 0
    for t in np.arange(6.0, 60.0, 1.0):
        a.select_frontier(float(t))
    assert a.boxed_in and not a.force_return                               # never left the start: not a finished mission
    a.on_pose(PoseMsg(timestamp=60.0, x=1.2, y=0.0, yaw=0.0))
    for t in np.arange(60.0, 90.0, 1.0):
        a.select_frontier(float(t))
    assert a.force_return and not a.returned
    a.on_pose(PoseMsg(timestamp=91.0, x=0.1, y=0.0, yaw=0.0))
    a.select_frontier(91.0)
    assert a.returned


def test_wrong_floor_plane_of_run_111233_is_rejected():
    from core.depth import DepthObstacles
    cam = DepthObstacles(height_m=0.179, pitch_deg=-1.8, stride=2)
    cam.set_intrinsics([240.0, 0, 160.0, 0, 240.0, 100.0, 0, 0, 1])
    v = np.mgrid[0:200, 0:320][0]

    def floor(h, pitch):
        th = math.radians(pitch)
        d = math.sin(th) + (v - 100.0) / 240.0 * math.cos(th)
        return np.where(d > 1e-3, h / np.where(d > 1e-3, d, 1.0), 0.0).astype(np.float32)
    assert cam.fit_floor(floor(0.246, 4.7)) is None and abs(cam.height_m - 0.179) < 1e-9
    fit = cam.fit_floor(floor(0.181, -1.5))
    assert fit is not None and abs(fit["height_m"] - 0.181) < 0.003


def test_whole_program_leaves_the_chair_legs_in_simulation(tmp_path):
    r = subprocess.run([sys.executable, "-m", "evaluation.limo_sim", "legs", "--one", "0", "--max-time", "75", "--out",
                        str(tmp_path)], cwd=ROOT, capture_output=True, text=True, timeout=300,
                       env=dict(os.environ, PYTHONIOENCODING="utf-8"))
    assert r.returncode == 0, r.stderr[-2000:]
    with open(tmp_path / "runs" / "limo_legs_0" / "score.json") as f:
        s = json.load(f)
    assert s["touches"] == 0 and s["driven_m"] > 3.0 and s["home_m"] < 0.3 and not s["errors"]
