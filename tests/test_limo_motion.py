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
LEGS_111233 = np.array([[0.20, 0.01], [-0.06, -0.31], [0.20, -0.44], [-0.09, 0.25]])   # run limo_20261221_111233, t = 145 s,
#   as the program saw it (lidar taken at the robot centre); really the front leg was at (0.32, -0.03). Kept: it is harder.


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


def test_a_place_touched_again_after_its_marks_were_dropped_keeps_them():
    # Simulation world pocket, run 0: the marks of an unseen chair wheel were dropped each time there was no way out,
    # and the robot pushed against the same wheel about 20 times.
    from core.local_motion import BumpSensor
    b = BumpSensor()

    def push(t0, pose):
        t = t0
        while not b.step(t, 0.12, 0.0, 0.0, 0.0, 0.05, pose):
            t += 0.05
        return t

    t = push(0.0, (1.0, 2.0, 0.0))
    assert b.points and b.drop_guesses(t) == 0 and not b.points          # one touch: a guess, dropped
    t = push(t + 3.0, (1.0, 2.0, 0.0))                                    # the same place again
    assert b.drop_guesses(t) == 3 and len(b.points) == 3                  # now kept
    t = push(t + 3.0, (4.0, 2.0, 0.0))                                    # somewhere else: a guess again
    b.points = [p for p in b.points if p[0] > 3.0]
    assert b.drop_guesses(t) == 0


def test_a_curve_that_does_not_turn_is_a_bump():
    # Run 134742: driving on at 0.15 m/s, told to turn right at 0.45 rad/s, the body did not turn (a chair base below
    # the lidar held a wheel). A curve that turns at 80 % of the command (motor lag, slip) is no bump.
    held = lm.BumpSensor()
    hits = [held.step(0.05 * i, 0.15, -0.45, 0.0075, 0.0, 0.05, (0.0, 0.0, 0.0)) for i in range(30)]
    assert any(hits) and 0.9 <= 0.05 * hits.index(True) <= 1.2
    assert lm.safe_cmd(np.array(held.points)[:, :2], 0.15, -0.45, 0.006) != (0.15, -0.45)
    free = lm.BumpSensor()
    assert not any(free.step(0.05 * i, 0.15, -0.45, 0.0075, -0.8 * 0.45 * 0.05, 0.05, (0.0, 0.0, 0.0)) for i in range(200))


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
    a.on_pose(PoseMsg(timestamp=91.0, x=0.13, y=0.0, yaw=0.0))
    a.select_frontier(91.0)
    assert not a.returned                                                  # 13 cm short is not the start mark
    a.on_pose(PoseMsg(timestamp=92.0, x=0.03, y=0.0, yaw=0.0))
    a.select_frontier(92.0)
    assert a.returned


def test_rooms_are_found_and_entered_to_the_middle():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent, split_rooms
    g = two_rooms()
    room, _ = split_rooms(g.grid_log_odds, g.thresh_free, g.thresh_occ, g.res)
    ids = [i for i in np.unique(room) if i]
    assert len(ids) == 2
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after = (0.0, 0.0), 0.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    m = a.select_frontier(1.0)
    here, there = room[g.world_to_grid(0.0, 0.0)[::-1]], room[g.world_to_grid(m.target_wx, m.target_wy)[::-1]]
    assert here > 0 and there > 0 and there != here                        # the other room, not more of this one
    goal = a.room_goal
    a.on_pose(PoseMsg(timestamp=2.0, x=goal[0] * 0.6, y=goal[1] * 0.6, yaw=0.0))
    a.select_frontier(2.0)
    assert a.room_goal == goal                                             # not dropped at the door
    a.on_pose(PoseMsg(timestamp=3.0, x=goal[0], y=goal[1], yaw=0.0))
    a.select_frontier(3.0)
    assert len(a.entered) == 1 and a.sweep is not None                    # inside: now it explores the room
    m = a.select_frontier(4.0)
    assert m is not None and room[m.target_gy, m.target_gx] == there       # a target in the same room
    for cov in a.passes:
        cov[:] = 1                                                         # the whole room is covered
    a.select_frontier(5.0)
    assert a.sweep is None and len(a.swept) == 1
    a.select_frontier(6.0)
    assert a.new_rooms == 0


def test_a_longer_way_round_to_a_room_is_followed_but_not_for_ever():
    # Run 154200, 39-56 s: 3 m from the far room the map closed the short way; the planner found a longer way round,
    # which first leads away. "No progress in 20 s" gave the room up while the robot was following that way.
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent, ROOM_GOAL_MAX_S
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after = (0.0, 0.0), 0.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    a.select_frontier(1.0)
    goal = a.room_goal
    assert goal is not None
    a.on_pose(PoseMsg(timestamp=12.0, x=-1.2, y=0.0, yaw=0.0))            # the way is now 1.2 m longer
    a.select_frontier(12.0)
    a.select_frontier(30.0)
    assert a.room_goal == goal                                             # 29 s after the start, 18 s on the new way
    t, k = 30.0, 0
    while a.room_goal == goal and t < 2 * ROOM_GOAL_MAX_S:                 # the way keeps changing: closer, further...
        t, k = t + 10.0, k + 1
        a.on_pose(PoseMsg(timestamp=t, x=0.0 if k % 2 else -1.2, y=0.0, yaw=0.0))
        a.select_frontier(t)
    assert a.room_goal != goal and t <= ROOM_GOAL_MAX_S + 11.0             # ...but the room is given up in time


def test_no_room_or_target_where_it_was_boxed_in():
    # Run 161134: stuck 100 s in a corner; a 1.6 m2 "room" 0.75 m from there was chosen twice more (134 s, 312 s).
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent, STUCK_R
    a = CoverageAgent(MessageBus(), grid_ref=two_rooms())
    a.return_point, a.route_after = (0.0, 0.0), 0.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    a.select_frontier(1.0)
    goal = a.room_goal
    assert goal is not None
    b = CoverageAgent(MessageBus(), grid_ref=two_rooms())
    b.return_point, b.route_after, b.stuck_at = (0.0, 0.0), 0.0, [(goal[0] + 0.5, goal[1])]
    b.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    for t in (1.0, 70.0):                                                  # also after the 60 s of a failed target
        m = b.select_frontier(t)
        assert b.room_goal is None
        assert m is None or math.hypot(m.target_wx - goal[0] - 0.5, m.target_wy - goal[1]) >= STUCK_R


def test_each_room_gets_a_share_of_the_time_left():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after, a.time_left = (0.0, 0.0), 0.0, 100.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    a.select_frontier(1.0)
    gx, gy = a.room_goal
    a.on_pose(PoseMsg(timestamp=2.0, x=gx, y=gy, yaw=0.0))
    a.select_frontier(2.0)
    a.select_frontier(2.5)
    share = a.sweep[3]
    assert 25.0 <= share <= 100.0
    a.select_frontier(2.0 + share + 1.0)                                   # time share used: on to the next room
    assert a.sweep is None and a.swept[-1][3] > share and a.swept[-1][2] < 0.85


def test_no_target_further_than_the_time_left_allows():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after, a.time_left = (0.0, 0.0), 0.0, 1.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    a.select_frontier(1.0)
    for _ in range(3):
        a.select_frontier(1.5)
    if a.target is not None:                                               # only what is reached in 15 s
        tx, ty = g.grid_to_world(*a.target)
        assert math.hypot(tx, ty) <= 15.0 * a.speed + 0.5
    assert a.room_goal is None or math.hypot(*a.room_goal) <= 15.0 * a.speed + 0.5


def test_flying_pixels_at_an_edge_are_dropped():
    from core.depth import DepthObstacles
    cam = DepthObstacles(height_m=0.18, stride=1, max_range=2.0)
    cam.set_intrinsics([100.0, 0, 50.0, 0, 100.0, 30.0, 0, 0, 1])
    d = np.full((60, 100), 1.8, np.float32)
    d[:, :40] = 0.8                                                        # a door post in front of a wall
    d[:, 40:42] = (1.1, 1.4)                                               # measured between the two: nothing is there
    z = cam.cloud(d)[:, 2]
    assert np.count_nonzero((z > 0.85) & (z < 1.75)) == 0 and np.count_nonzero(z < 0.85) == 60 * 40


def test_the_target_is_kept_while_the_time_left_shrinks():
    # Run 154200, 501-513 s: each target dropped out of the time rule a few seconds after it was chosen (5 in 11 s).
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent
    g = two_rooms()
    a = CoverageAgent(MessageBus(), grid_ref=g)
    a.return_point, a.route_after, a.time_left = (0.0, 0.0), 0.0, 60.0
    a.on_pose(PoseMsg(timestamp=1.0, x=0.0, y=0.0, yaw=0.0))
    a.room_goal, a.entered = None, [(9.0, 9.0)]
    a.select_frontier(1.0)
    a.select_frontier(1.2)
    first = a.target
    assert first is not None
    for k, left in enumerate((20.0, 16.0, 15.5)):
        a.time_left = left
        a.select_frontier(1.5 + 0.2 * k)
        assert a.target == first


def test_floor_beside_a_thin_arm_does_not_erase_it():
    # Run 134742: a 3 cm chair arm gives 1-2 depth points in its 5 cm cell, the floor beside it many.
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid
    g = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    c = CameraLayer(g.grid_log_odds.shape)
    arm = np.array([[1.012, 0.012], [1.013, 0.03]])
    floor = np.column_stack([np.linspace(1.001, 1.049, 10), np.full(10, 0.04)])
    for t in range(6):
        c.update(g, arm, np.vstack([floor, [[0.52, 0.52]]]), t=float(t), min_points=3)
    gx, gy = g.world_to_grid(1.01, 0.01)
    fx, fy = g.world_to_grid(0.52, 0.52)
    assert c.L[gy, gx] == 0.0 and c.L[fy, fx] < 0.0             # not cleared, not marked; open floor still cleared
    c.update(g, np.vstack([arm, arm]), floor, t=7.0, min_points=3)
    assert c.L[gy, gx] > 0.0


def test_stray_depth_points_draw_no_obstacle():
    from core.depth import CameraLayer
    from core.grid import BayesianOccupancyGrid
    g = BayesianOccupancyGrid(-2.0, 2.0, -2.0, 2.0, 0.05)
    c = CameraLayer(g.grid_log_odds.shape)
    leg = np.column_stack([np.full(8, 1.01), np.linspace(0.005, 0.02, 8)])
    for t in range(4):
        c.update(g, np.vstack([leg, [[0.5, 0.5]]]), np.zeros((0, 2)), t=float(t), min_points=3)
    gx, gy = g.world_to_grid(1.01, 0.01)
    assert c.occupied()[gy, gx] and np.count_nonzero(c.occupied()) == 1


def test_no_long_trip_over_explored_floor_for_a_small_patch():
    from agents.bus import MessageBus, PoseMsg
    from agents.coverage_agent import CoverageAgent

    def goes(x, y):
        """Does it set out from (x, y) for the 0.5 m2 that is left in the far corner of the other room?"""
        g = two_rooms()
        a = CoverageAgent(MessageBus(), grid_ref=g)
        a.return_point, a.route_after = (0.0, 0.0), 0.0
        a.entered = [(2.3, 0.0)]                                           # both rooms have been visited
        a.on_pose(PoseMsg(timestamp=0.0, x=x, y=y, yaw=0.0))
        cx, cy = g.world_to_grid(3.0, 1.0)
        for cov in a.passes:
            cov[:] = 1
            cov[cy - 5:cy + 9, cx - 6:cx + 9] = 0
        for t in range(1, 6):
            if a.select_frontier(float(t)) is not None:
                return True
        return False

    assert not goes(-1.0, 0.0) and goes(2.0, 0.6)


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


def test_first_drive_is_straight_when_there_is_room():
    assert lm.straight_start(None) == 0.30
    assert abs(lm.straight_start(np.array([[lm.HL + 0.20, 0.0], [0.0, 0.13]])) - 0.15) < 1e-9
    assert lm.straight_start(np.array([[lm.HL + 0.06, 0.05]])) == 0.0


def test_waits_for_a_person_but_not_for_furniture():
    mv = lm.MovingObstacles()
    L = np.full((80, 80), -2.0)                       # floor known to be free, robot at the centre cell (40, 40)
    L[40, 50] = 3.0                                   # a table leg 0.5 m ahead that has been there all the time
    for t in (0.0, 1.0, 2.0):
        mv.update_map(t, L, 1.0)
    cells = lambda p: (np.floor(p[:, 0] / 0.05).astype(int) + 40, np.floor(p[:, 1] / 0.05).astype(int) + 40)
    leg = np.array([[0.51, 0.01], [0.51, 0.03]])
    person = np.array([[0.42, -0.30], [0.42, -0.26]])
    assert len(mv.points(leg, *cells(leg))) == 0
    seen = mv.points(person, *cells(person))
    assert len(seen) == 2 and len(mv.points(person[:1], *cells(person[:1]))) == 0       # one beam alone is noise
    assert not mv.clear(seen, 0.15, 0.0) and mv.clear(seen, -0.15, 0.0) and mv.clear(seen[:0], 0.15, 0.0)


def test_every_simulated_world_lies_inside_its_grid():
    """A wall outside the simulator's grid was cut off without a word: `pocket` reaches x = 10 m on a +-8 m grid, so
    room 2 had no east wall, lidar rays there returned nothing and the room was never mapped or entered."""
    from evaluation.limo_sim import world
    for name in ("lab", "labrover", "laboffice", "labchairs", "doors", "halfdoor", "people", "side_doors", "rooms6",
                 "trap", "legs", "pocket", "aisle", "aisle_in", "tables"):
        world(name, np.random.default_rng(0))
