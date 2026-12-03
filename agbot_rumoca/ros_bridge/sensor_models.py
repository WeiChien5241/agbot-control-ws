#!/usr/bin/env python3
"""Sensor models for the Rumoca Jackal: what the real robot's GPS, IMU and
wheel encoders would report, given the simulated true motion.

No ROS and no numpy (stdlib `random` only), so it is unit-tested with plain
pytest (agbot_rumoca/test/) and the bridge imports it.

Every default below is MEASURED from field bags, not guessed:

  GPS (Reach M2 via reach_ros_node, /gps/fix)
    rtk_static_1513.bag  238 s parked, RTK fixed the whole time:
                         1.00 Hz, std 4.4 mm E / 3.1 mm N, wander of a few cm
                         over a minute, reported sigma 1.0 cm.
    stage5_rtk_1553.bag  a 12.7 m drive south and back: fixed while parked,
                         FLOAT the moment it moved (t=75 s) and for ~2 min,
                         fixed again at t=198 s. In float the track is SMOOTH
                         (no metre-scale jumps) but offset ~0.2 m: back at the
                         start it read (0.23, 0.08) m vs (0.02, 0.03). The
                         driver still reported sigma ~1.1 cm in float, so an
                         EKF trusting the covariance over-trusts a float fix.
                         `report_sigma` reproduces that on purpose.
    Status codes are reach_ros_node's: RTK fixed 2, float/DGPS 1, single 0.

  IMU (/imu/data, frame imu_link)
    rtk_static_1513.bag  robot still: gyro z bias +0.0017 rad/s (= 6 deg/min,
                         24 deg of yaw drift in 239 s), noise std 0.0009 rad/s,
                         ~74 Hz. stage5 gave +0.0020. The stock EKF passes the
                         bias straight through (/odometry/filtered yaw rate at
                         rest = 0.00175). Gazebo's jackal.gazebo uses 0.005.

  Wheel odometry (/jackal_velocity_controller/odom)
    diff_drive_controller math with control.yaml's wheel_separation_multiplier
    1.5: it integrates WHEEL speeds, so it cannot see side slip or a wheel
    spinning in soil, exactly like the real controller.
"""
import math
import random

# reach_ros_node/driver.py status mapping
STATUS_SINGLE = 0
STATUS_FLOAT = 1
STATUS_FIXED = 2

# One entry per receiver solution type. bias = first-order Gauss-Markov
# (slow wander: std `bias_sigma`, correlation time `bias_tau`), white = per-fix
# noise. report_sigma = what the driver PUTS IN the covariance, which in float
# is not what the error actually is (see module docstring).
GPS_SOLUTIONS = {
    "fixed":  dict(status=STATUS_FIXED,  bias_sigma=0.02, bias_tau=60.0,  white=0.004, report_sigma=0.010),
    "float":  dict(status=STATUS_FLOAT,  bias_sigma=0.25, bias_tau=120.0, white=0.010, report_sigma=0.011),
    "single": dict(status=STATUS_SINGLE, bias_sigma=1.50, bias_tau=60.0,  white=0.30,  report_sigma=1.5),
}

# Jackal geometry (JackalSkidSteer.mo / jackal.urdf.xacro / control.yaml)
WHEEL_RADIUS = 0.098
WHEEL_SEPARATION = 0.37559
SEPARATION_MULTIPLIER = 1.5

# chassis_link -> navsat_link on the real robot (stage5 bag /tf_static)
ANTENNA_OFFSET = (-0.18, 0.126, 0.1815)


class GaussMarkov:
    """Zero-mean first-order Gauss-Markov process with stationary std `sigma`
    and correlation time `tau`, stepped exactly for any dt."""

    def __init__(self, sigma, tau, rng):
        self.sigma, self.tau, self.rng = sigma, tau, rng
        self.value = rng.gauss(0.0, sigma)

    def step(self, dt):
        a = math.exp(-dt / self.tau)
        self.value = a * self.value + math.sqrt(1.0 - a * a) * self.rng.gauss(0.0, self.sigma)
        return self.value


class GpsReceiver:
    """Simulated RTK receiver.

    mode:
      "fixed"  RTK fixed all the time (rtk_static_1513).
      "float"  float all the time.
      "single" no corrections (standalone GNSS, metre-level).
      "field"  what stage5_rtk_1553 did: fixed while parked, drops to float
               when the robot STARTS moving, re-fixes after `refix_time` s
               (in the bag it re-fixed mid-drive and then stayed fixed), and
               drops again only on the next parked -> moving transition.
      "flaky"  random fixed/float switching, exponential dwell times.

    sample(t, east, north, moving) -> None if no fix is due, else
    (status, east_meas, north_meas, reported_sigma).
    """

    def __init__(self, mode="fixed", rate=1.0, seed=None,
                 refix_time=120.0, flaky_fixed_mean=60.0, flaky_float_mean=60.0):
        if mode not in ("fixed", "float", "single", "field", "flaky"):
            raise ValueError("unknown GPS mode %r" % mode)
        self.mode, self.period = mode, 1.0 / rate
        self.rng = random.Random(seed)
        self.refix_time = refix_time
        self.flaky_means = {"fixed": flaky_fixed_mean, "float": flaky_float_mean}
        self.solution = "float" if mode == "float" else "single" if mode == "single" else "fixed"
        self.bias = {}
        self._new_bias(self.solution)
        self.next_t = None
        self.last_t = None
        self.switch_t = None      # when the current solution started
        self.dwell = None         # flaky: how long the current one lasts
        self.was_moving = False

    def _new_bias(self, name):
        # A new solution is a new ambiguity resolution: its offset starts fresh.
        p = GPS_SOLUTIONS[name]
        self.bias[name] = (GaussMarkov(p["bias_sigma"], p["bias_tau"], self.rng),
                           GaussMarkov(p["bias_sigma"], p["bias_tau"], self.rng))

    def _switch(self, name, t):
        if name != self.solution:
            self.solution = name
            self._new_bias(name)
        self.switch_t = t
        self.dwell = self.rng.expovariate(1.0 / self.flaky_means[name]) if self.mode == "flaky" else None

    def _update_solution(self, t, moving):
        if self.switch_t is None:
            self.switch_t = t
            if self.mode == "flaky":
                self._switch(self.solution, t)
        if self.mode == "field":
            if self.solution == "fixed" and moving and not self.was_moving:
                self._switch("float", t)
            elif self.solution == "float" and t - self.switch_t >= self.refix_time:
                self._switch("fixed", t)
        elif self.mode == "flaky" and t - self.switch_t >= self.dwell:
            self._switch("float" if self.solution == "fixed" else "fixed", t)
        self.was_moving = moving

    def sample(self, t, east, north, moving=False):
        if self.next_t is None:
            self.next_t = t
        if t < self.next_t:
            return None
        self.next_t += self.period
        if t > self.next_t:           # fell behind (sim paused): don't burst
            self.next_t = t + self.period
        self._update_solution(t, moving)
        dt = self.period if self.last_t is None else max(t - self.last_t, 1e-6)
        self.last_t = t
        p = GPS_SOLUTIONS[self.solution]
        be, bn = self.bias[self.solution]
        e = east + be.step(dt) + self.rng.gauss(0.0, p["white"])
        n = north + bn.step(dt) + self.rng.gauss(0.0, p["white"])
        return p["status"], e, n, p["report_sigma"]


class Gyro:
    """z-axis rate gyro with constant bias + white noise, and the yaw a
    magnetometer-free orientation filter would integrate from it (the real
    /imu/data orientation is gyro-integrated, so it drifts with the bias)."""

    def __init__(self, bias=0.0017, noise=0.0009, seed=None):
        self.bias, self.noise = bias, noise
        self.rng = random.Random(seed)
        self.yaw = 0.0

    def measure(self, true_rate, dt):
        wz = true_rate + self.bias + self.rng.gauss(0.0, self.noise)
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        return wz


class WheelOdometry:
    """diff_drive_controller odometry from the two wheel spin rates [rad/s]."""

    def __init__(self, radius=WHEEL_RADIUS, separation=WHEEL_SEPARATION * SEPARATION_MULTIPLIER):
        self.radius, self.separation = radius, separation
        self.x = self.y = self.yaw = 0.0

    def twist(self, w_left, w_right):
        v = self.radius * (w_left + w_right) / 2.0
        w = self.radius * (w_right - w_left) / self.separation
        return v, w

    def update(self, w_left, w_right, dt):
        v, w = self.twist(w_left, w_right)
        mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        return v, w


def sim_to_world(x, y, psi, spawn=(0.0, 0.0, 0.0)):
    """Sim frame (starts at 0,0 facing +x) -> world ENU about the datum, for a
    robot 'spawned' at (east, north, yaw). Only the GPS sees this frame; the
    IMU and encoders are body-frame and cannot tell, which is what makes a
    nonzero spawn yaw reproduce the real heading-at-boot problem."""
    e0, n0, yaw0 = spawn
    c, s = math.cos(yaw0), math.sin(yaw0)
    return e0 + c * x - s * y, n0 + s * x + c * y, psi + yaw0


def antenna_position(east, north, yaw, offset=ANTENNA_OFFSET):
    """World position of the GPS antenna on a robot at (east, north, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return east + c * offset[0] - s * offset[1], north + s * offset[0] + c * offset[1]
