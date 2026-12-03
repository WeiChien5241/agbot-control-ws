"""Unit tests for ros_bridge/sensor_models.py (no ROS needed).

    cd ~/agbot_control_ws/src/agbot_rumoca && python3 -m pytest test/ -v
"""
import math
import os
import statistics
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ros_bridge"))
from sensor_models import (  # noqa: E402
    STATUS_FIXED, STATUS_FLOAT, GpsReceiver, Gyro, WheelOdometry,
    antenna_position, sim_to_world)


def run_gps(rx, seconds, moving=lambda t: False, dt=0.008):
    out, t = [], 0.0
    while t < seconds:
        s = rx.sample(t, 0.0, 0.0, moving(t))
        if s:
            out.append((t,) + s)
        t += dt
    return out


def test_gps_rate_is_1hz_like_the_reach():
    fixes = run_gps(GpsReceiver("fixed", seed=1), 100.0)
    assert len(fixes) == pytest.approx(100, abs=1)


def test_fixed_noise_matches_rtk_static_bag():
    fixes = run_gps(GpsReceiver("fixed", seed=2), 600.0)
    # one-step differences: the bag gave 2.4 mm E / 2.3 mm N
    de = [b[2] - a[2] for a, b in zip(fixes, fixes[1:])]
    assert 0.002 < statistics.stdev(de) < 0.01
    assert all(f[1] == STATUS_FIXED for f in fixes)
    assert max(abs(f[2]) for f in fixes) < 0.15


def test_float_is_offset_but_smooth():
    fixes = run_gps(GpsReceiver("float", seed=3), 600.0)
    e = [f[2] for f in fixes]
    steps = [abs(b - a) for a, b in zip(e, e[1:])]
    assert statistics.mean(abs(x) for x in e) > 0.05     # decimetre-level offset
    assert max(steps) < 0.15                             # but no metre jumps
    assert all(f[1] == STATUS_FLOAT for f in fixes)
    assert all(f[4] < 0.02 for f in fixes)               # driver under-reports


def test_field_mode_floats_on_motion_and_refixes():
    rx = GpsReceiver("field", seed=4, refix_time=120.0)
    fixes = run_gps(rx, 300.0, moving=lambda t: t > 75.0)
    status = {round(f[0]): f[1] for f in fixes}
    assert status[50] == STATUS_FIXED
    assert status[100] == STATUS_FLOAT
    assert status[200] == STATUS_FIXED          # 75 + 120 s later, still moving
    assert status[299] == STATUS_FIXED          # and stays fixed while moving


def test_field_mode_drops_again_on_next_start():
    rx = GpsReceiver("field", seed=6, refix_time=30.0)
    fixes = run_gps(rx, 200.0, moving=lambda t: 10 < t < 60 or t > 100)
    status = {round(f[0]): f[1] for f in fixes}
    assert status[20] == STATUS_FLOAT and status[80] == STATUS_FIXED
    assert status[110] == STATUS_FLOAT


def test_unknown_mode_rejected():
    with pytest.raises(ValueError):
        GpsReceiver("rtk")


def test_gyro_bias_drifts_yaw_like_the_robot():
    g = Gyro(seed=5)
    for _ in range(int(239 / 0.01)):
        g.measure(0.0, 0.01)
    # rtk_static_1513: 24 deg in 239 s at rest
    assert math.degrees(g.yaw) == pytest.approx(24.0, abs=2.0)


def test_wheel_odometry_matches_diff_drive_math():
    odo = WheelOdometry()
    v, w = odo.twist(5.0, 5.0)
    assert v == pytest.approx(0.49) and w == 0.0
    v, w = odo.twist(-1.0, 1.0)
    assert v == 0.0 and w == pytest.approx(0.098 * 2 / (0.37559 * 1.5))


def test_wheel_odometry_integrates_a_straight_line():
    odo = WheelOdometry()
    for _ in range(1000):
        odo.update(5.0, 5.0, 0.01)
    assert odo.x == pytest.approx(4.9) and abs(odo.y) < 1e-9


def test_spawn_rotates_the_world_only():
    e, n, yaw = sim_to_world(1.0, 0.0, 0.0, spawn=(10.0, 20.0, math.pi / 2))
    assert (e, n, yaw) == pytest.approx((10.0, 21.0, math.pi / 2))


def test_antenna_is_behind_and_left_of_base_link():
    e, n = antenna_position(0.0, 0.0, 0.0)
    assert (e, n) == pytest.approx((-0.18, 0.126))
    e, n = antenna_position(0.0, 0.0, math.pi / 2)     # facing north
    assert (e, n) == pytest.approx((-0.126, -0.18))
