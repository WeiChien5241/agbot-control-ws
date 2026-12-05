"""Unit tests for scorecard/metrics.py on synthetic drives (numpy only)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scorecard"))
import metrics as M  # noqa: E402


def drive(heading, v_seq, dt=0.02, park=20.0):
    """Straight drive: parked `park` s, then each (v, seconds) in v_seq.
    Returns wheel (t,v,w) at 50 Hz and gps (t,status,e,n) at 1 Hz."""
    t, x, y, wheel, pos = 0.0, 0.0, 0.0, [], []
    segs = [(0.0, park)] + list(v_seq)
    for v, dur in segs:
        for _ in range(int(round(dur / dt))):
            wheel.append((t, v, 0.0))
            pos.append((t, x, y))
            x += v * math.cos(heading) * dt
            y += v * math.sin(heading) * dt
            t += dt
    wheel, pos = np.array(wheel), np.array(pos)
    gt = np.arange(0.0, t, 1.0)
    gps = np.column_stack([gt, np.full_like(gt, 2), np.interp(gt, pos[:, 0], pos[:, 1]),
                           np.interp(gt, pos[:, 0], pos[:, 2])])
    return wheel, gps


def test_motion_start():
    wheel, _ = drive(0.3, [(0.5, 5.0)], park=12.0)
    assert abs(M.motion_start(wheel) - 12.0) < 0.05


def test_course_over_ground_forward_and_reverse_give_body_heading():
    h = math.radians(-80)
    wheel, gps = drive(h, [(0.5, 10.0), (0.0, 3.0), (-0.5, 10.0)])
    cog = M.course_over_ground(gps, wheel)
    assert len(cog) > 8
    assert np.all(np.abs(np.degrees(M.wrap(cog[:, 1] - h))) < 1e-6)


def test_convergence_reads_a_wrong_then_right_ekf():
    h = math.radians(40)
    wheel, gps = drive(h, [(0.5, 20.0)], park=10.0)
    t = wheel[:, 0]
    # EKF yaw: 90 deg wrong until 4 s of driving, then right
    yaw = np.where(t < 14.0, h + math.pi / 2, h)
    ekf = np.column_stack([t, t * 0, t * 0, yaw])
    c = M.convergence(gps, wheel, ekf)
    assert abs(abs(c["first_err"]) - 90) < 1e-6
    assert 3.0 < c["conv_time"] < 6.0  # first course fix inside 10 deg
    assert abs(c["conv_dist"] - 0.5 * c["conv_time"]) < 0.05
    assert c["later_median"] < 1e-6 and c["later_out"] == 0.0


def test_gyro_wheel_turn_ratio_removes_bias():
    t = np.arange(0, 60, 0.02)
    w = np.where(t > 20, 0.5, 0.0)
    wheel = np.column_stack([t, 0 * t, w])
    gyro = np.column_stack([t, 0.7 * w + 0.002])   # body turns 70 %, gyro biased
    assert abs(M.gyro_wheel_turn_ratio(gyro, wheel) - 0.7) < 1e-3


def test_parked_drift_deg_per_min():
    t = np.arange(0, 100, 0.1)
    wheel = np.column_stack([t, np.where(t > 80, 0.5, 0.0), 0 * t])
    yaw = math.radians(6.0) / 60.0 * t
    ekf = np.column_stack([t, 0 * t, 0 * t, yaw])
    assert abs(M.parked_drift(ekf, wheel) - 6.0) < 1e-6


def test_align_tracks_undoes_a_rotation_and_offset():
    t = np.arange(0, 50, 0.5)
    ref = np.column_stack([t, 0.3 * t, np.sin(t / 5.0)])
    th = math.radians(70)
    oe = 5 + math.cos(th) * ref[:, 1] - math.sin(th) * ref[:, 2]
    on = -2 + math.sin(th) * ref[:, 1] + math.cos(th) * ref[:, 2]
    other = np.column_stack([t + 100.0, oe, on])
    p = M.align_tracks(ref, other, 0.0, 100.0, 40.0)
    assert np.max(p["err"]) < 1e-9
    assert abs(p["rot_deg"] + 70) < 1e-6


def test_straight_chord_ratio_sees_slip_and_ignores_gps_noise():
    h = 0.4
    wheel, gps = drive(h, [(0.5, 20.0), (0.0, 3.0), (-0.5, 20.0)])
    # ground moved 97 % of what the wheels claim, measured with 1 cm GPS noise
    rng = np.random.default_rng(0)
    t0 = M.motion_start(wheel)
    gps[:, 2:] = gps[:, 2:] * 0.97 + rng.normal(0, 0.01, (len(gps), 2))
    assert abs(M.straight_chord_ratio(gps, wheel) - 0.97) < 0.01
    assert t0 > 0
