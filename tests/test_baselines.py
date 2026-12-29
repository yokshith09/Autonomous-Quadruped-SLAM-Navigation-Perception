import math
import numpy as np

from evaluation.baselines import run_odom


def _rec(steps, fwd, dyaw, yaw0=0.0, gyro_bias=0.0, calib_steps=0):
    t = np.arange(steps) * 0.05
    act = np.zeros((steps, 5))
    act[:, 4] = 1
    act[calib_steps:, 0] = fwd
    act[calib_steps:, 2] = dyaw
    act[:, 2] += gyro_bias * 0.05
    return {"t": t, "act": act, "initial_pose": np.array([1.0, 2.0, yaw0])}


def test_odometry_baseline_dead_reckons_from_the_start_pose():
    est = run_odom(_rec(101, 0.01, 0.0, yaw0=math.pi / 2), 0.0)
    assert np.allclose(est[0], [1.0, 2.0, math.pi / 2])
    assert np.allclose(est[-1][:2], [1.0, 3.0], atol=1e-9)   # 100 steps x 1 cm along +y


def test_odometry_baseline_removes_gyro_bias_seen_while_standing():
    est = run_odom(_rec(400, 0.01, 0.0, gyro_bias=0.01, calib_steps=200), calibrate_s=200 * 0.05)
    assert abs(est[-1][2]) < 0.002          # bias estimated during the stand-still is removed
    assert abs(est[-1][1] - 2.0) < 0.01     # so the straight walk stays straight


def _corridor_rec(steps=80):
    """Walking 1 cm per step along a corridor 2 m wide; each scan sees both walls 0.3-1.5 m ahead."""
    rec = _rec(steps, 0.01, 0.0)
    xs = np.linspace(0.3, 1.5, 25)
    one = np.vstack([np.column_stack([xs, np.full_like(xs, 1.0)]), np.column_stack([xs, np.full_like(xs, -1.0)])])
    rec["scan_points"] = np.vstack([one] * steps)
    rec["scan_offsets"] = np.arange(steps + 1) * len(one)
    return rec


def test_breezyslam_baseline_does_not_depend_on_the_clock(monkeypatch):
    # BreezySLAM seeds its random search from time.time() when no seed is given: the published baseline numbers were
    # single random samples (run 34: 1791.9 cm documented, 1107.4 cm on a re-run, 29 Dec 2026).
    import itertools
    import breezyslam.algorithms
    from evaluation.baselines import run_breezy
    clock = itertools.count(1000, 7919)
    monkeypatch.setattr(breezyslam.algorithms.time, "time", lambda: float(next(clock)))
    rec = _corridor_rec()
    assert np.array_equal(run_breezy(rec, 0.0, seed=3), run_breezy(rec, 0.0, seed=3))
