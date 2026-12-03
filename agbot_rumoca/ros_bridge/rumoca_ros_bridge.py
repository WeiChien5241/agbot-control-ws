#!/usr/bin/env python3
"""ROS1 <-> Rumoca bridge for the browser Jackal (agbot_rumoca).

    /cmd_vel (geometry_msgs/Twist)  --UDP-->  Rumoca model inputs
    Rumoca model state              --UDP-->  ~odom (nav_msgs/Odometry) + TF odom->base_link
                                              ~ground_truth (true pose, ENU about the datum)
    and, with ~sensors true, what the REAL robot's drivers publish:
        /gps/fix                          sensor_msgs/NavSatFix   (Reach M2 model, 1 Hz)
        /imu/data                         sensor_msgs/Imu         (biased gyro, ~62 Hz)
        /jackal_velocity_controller/odom  nav_msgs/Odometry       (wheel encoders, 50 Hz)
    so the Jackal's stock EKF and agbot_gps_nav run on top unchanged
    (ros_bridge/rumoca_jackal.launch). The noise models and the field bags
    they were measured from are in sensor_models.py.

Rumoca has no ROS support of its own; its external interface is UDP carrying
FlatBuffer tables (see make_bfbs.py for the schema). This node speaks that
format with the standard library only (struct), so it runs on the Noetic box
with nothing extra installed.

Run (ROS sourced, roscore up, sim started with ./run_sim.sh --ros):
    python3 ros_bridge/rumoca_ros_bridge.py
    rosrun teleop_twist_keyboard teleop_twist_keyboard.py _repeat_rate:=10
        # keys i = forward, , = back, j/l = turn, k = stop. _repeat_rate keeps
        # re-sending the last command; without it teleop only publishes on a
        # key press and this bridge's 0.5 s cmd_timeout stops the robot.
    rostopic echo /rumoca/odom

Params (all private, ~name): sim_host (127.0.0.1), cmd_port (4244, where
rumoca listens), state_port (4245, where this node listens), odom_frame
(odom), base_frame (base_link), cmd_timeout (0.5 s: no /cmd_vel for that
long -> send zero, like the Jackal's own watchdog), rate (50 Hz).
  publish_tf (true)   TRUE pose as odom->base_link. rumoca_jackal.launch sets
                      false: there the stock EKF owns that transform, as on
                      the robot.
  sensors (false)     publish /gps/fix, /imu/data, wheel odom.
  gps_mode (fixed)    fixed | float | single | field | flaky (sensor_models.py)
  gps_rate (1.0 Hz), gyro_bias (0.0017 rad/s), gyro_noise (0.0009 rad/s),
  imu_rate (62 Hz), wheel_odom_rate (50 Hz), seed (-1 = random)
  spawn_east, spawn_north (0 m), spawn_yaw (0 rad, ENU: 0 = facing east):
                      where the sim's origin sits in the world. Only the GPS
                      can see it; a nonzero spawn_yaw reproduces the real
                      heading-at-boot problem (CLAUDE.md "Heading").
  datum               [lat, lon, ...]; load agbot_gps_nav/config/gps_datum.yaml.
  publish_clock (false) publish /clock = sim time + 1 s and stamp everything
                      with it. rumoca_jackal.launch sets it, with
                      /use_sim_time true. ⚠ Needed on this WSL laptop: its wall
                      clock is stepped BACK ~2.5 s every ~30 s (measured
                      2026-12-03), and every wall-clock ROS node then logs
                      "Detected jump back in time" and clears its TF buffer.
"""
import math
import os
import socket
import struct
import sys
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from make_bfbs import MESSAGES  # noqa: E402  (the field order both sides share)
import sensor_models as sm  # noqa: E402

try:
    from agbot_gps_nav.geo import enu_to_latlon
except ImportError:  # workspace not sourced: use the source tree directly
    sys.path.insert(0, os.path.join(HERE, "..", "..", "agbot_gps_nav", "src"))
    from agbot_gps_nav.geo import enu_to_latlon  # noqa: E402

# Covariances copied from the real robot's messages (stage5_rtk_1553.bag).
IMU_GYRO_COV = 1.218467815533586e-07
IMU_ACCEL_COV = 8.661248102725949e-06
WHEEL_POSE_COV = [0.001, 0.001, 1000000.0, 1000000.0, 1000000.0, 0.03]   # control.yaml
WHEEL_TWIST_COV = [0.001, 0.001, 0.001, 1000000.0, 1000000.0, 0.03]


def diag6(d):
    c = [0.0] * 36
    for i, v in enumerate(d):
        c[7 * i] = v
    return c


def yaw_quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class Sensors:
    """Turns true sim state into the robot's driver messages, on the sim clock."""

    def __init__(self):
        seed = int(rospy.get_param("~seed", -1))
        seed = None if seed < 0 else seed
        self.gps = sm.GpsReceiver(rospy.get_param("~gps_mode", "fixed"),
                                  rate=float(rospy.get_param("~gps_rate", 1.0)), seed=seed)
        self.gyro = sm.Gyro(float(rospy.get_param("~gyro_bias", 0.0017)),
                            float(rospy.get_param("~gyro_noise", 0.0009)), seed=seed)
        self.wheels = sm.WheelOdometry()
        self.spawn = (float(rospy.get_param("~spawn_east", 0.0)),
                      float(rospy.get_param("~spawn_north", 0.0)),
                      float(rospy.get_param("~spawn_yaw", 0.0)))
        datum = rospy.get_param("~datum", rospy.get_param("datum", None))
        if not datum:
            raise rospy.ROSInitException("rumoca bridge: ~sensors needs a datum; load gps_datum.yaml")
        self.datum = datum
        self.imu_period = 1.0 / float(rospy.get_param("~imu_rate", 62.0))
        self.odom_period = 1.0 / float(rospy.get_param("~wheel_odom_rate", 50.0))
        self.fix_pub = rospy.Publisher("/gps/fix", NavSatFix, queue_size=10)
        self.imu_pub = rospy.Publisher("/imu/data", Imu, queue_size=50)
        self.wheel_pub = rospy.Publisher("/jackal_velocity_controller/odom", Odometry, queue_size=50)
        self.reset()
        rospy.loginfo("rumoca bridge: sensors on (GPS %s at %.1f Hz, gyro bias %.4f rad/s, spawn %s)",
                      self.gps.mode, 1.0 / self.gps.period, self.gyro.bias, self.spawn)

    def reset(self):
        self.last_t = None
        self.next_imu = self.next_odom = 0.0
        self.wheels.x = self.wheels.y = self.wheels.yaw = 0.0
        self.gyro.yaw = 0.0

    def step(self, s, now, truth_world):
        t = s["t"]
        if self.last_t is not None and t < self.last_t:   # R pressed: sim restarted
            self.reset()
            self.gps.next_t = None
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        # Integrate every packet; publish at the drivers' own rates.
        v, w = self.wheels.update(s["wl"], s["wr"], dt)
        wz = self.gyro.measure(s["r"], dt)
        if t >= self.next_odom:
            self.next_odom = max(self.next_odom + self.odom_period, t)
            self.publish_wheels(now, v, w)
        if t >= self.next_imu:
            self.next_imu = max(self.next_imu + self.imu_period, t)
            self.publish_imu(now, wz)
        e, n, yaw = truth_world
        ae, an = sm.antenna_position(e, n, yaw)
        moving = abs(s["vx"]) > 0.02 or abs(s["r"]) > 0.02
        fix = self.gps.sample(t, ae, an, moving)
        if fix:
            self.publish_fix(now, *fix)

    def publish_wheels(self, now, v, w):
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = now, "odom", "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = self.wheels.x, self.wheels.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_quat(self.wheels.yaw)
        m.pose.covariance = diag6(WHEEL_POSE_COV)
        m.twist.twist.linear.x, m.twist.twist.angular.z = v, w   # no vy: encoders can't see slip
        m.twist.covariance = diag6(WHEEL_TWIST_COV)
        self.wheel_pub.publish(m)

    def publish_imu(self, now, wz):
        m = Imu()
        m.header.stamp, m.header.frame_id = now, "imu_link"
        m.orientation.z, m.orientation.w = yaw_quat(self.gyro.yaw)
        m.angular_velocity.z = wz
        m.angular_velocity_covariance = [IMU_GYRO_COV, 0, 0, 0, IMU_GYRO_COV, 0, 0, 0, IMU_GYRO_COV]
        m.linear_acceleration.z = 9.81      # flat ground; the EKFs don't fuse accel
        m.linear_acceleration_covariance = [IMU_ACCEL_COV, 0, 0, 0, IMU_ACCEL_COV, 0, 0, 0, IMU_ACCEL_COV]
        self.imu_pub.publish(m)

    def publish_fix(self, now, status, e, n, sigma):
        lat, lon = enu_to_latlon(e, n, self.datum)
        m = NavSatFix()
        m.header.stamp, m.header.frame_id = now, "navsat_link"
        m.status.status, m.status.service = status, NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude, m.altitude = lat, lon, 155.184 + sm.ANTENNA_OFFSET[2]
        m.position_covariance = [sigma ** 2, 0, 0, 0, sigma ** 2, 0, 0, 0, (2.7 * sigma) ** 2]
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(m)

CMD_FIELDS = MESSAGES["agbot.rumoca.CmdVel"]
STATE_FIELDS = MESSAGES["agbot.rumoca.State"]


def pack_table(values):
    """A FlatBuffer table of doubles, byte-for-byte the layout Rumoca's codec
    builds (codec.rs PackCodec::compile), because Rumoca drops packets whose
    size differs from what it expects ("Expecting 36-byte receive packets"):
    [root uoffset=4B][vtable][pad to 4][table: soffset, pad, doubles], with the
    doubles aligned to 8 RELATIVE TO THE TABLE START."""
    n = len(values)
    vt_off = 4
    vt_size = 4 + 2 * n
    tbl = (vt_off + vt_size + 3) & ~3
    first = 8                            # align_up(4 (soffset), 8)
    obj_size = (first + 8 * n + 7) & ~7
    buf = bytearray(tbl + obj_size)
    struct.pack_into("<I", buf, 0, tbl)
    struct.pack_into("<HH", buf, vt_off, vt_size, obj_size)
    for i in range(n):
        struct.pack_into("<H", buf, vt_off + 4 + 2 * i, first + 8 * i)
        struct.pack_into("<d", buf, tbl + first + 8 * i, values[i])
    struct.pack_into("<i", buf, tbl, tbl - vt_off)
    return bytes(buf)


def unpack_table(buf, names):
    """Read any FlatBuffer table of doubles (standard vtable lookup)."""
    tbl = struct.unpack_from("<I", buf, 0)[0]
    vt = tbl - struct.unpack_from("<i", buf, tbl)[0]
    vt_size = struct.unpack_from("<H", buf, vt)[0]
    out = {}
    for i, name in enumerate(names):
        slot = 4 + 2 * i
        if slot >= vt_size:
            continue
        off = struct.unpack_from("<H", buf, vt + slot)[0]
        if off:
            out[name] = struct.unpack_from("<d", buf, tbl + off)[0]
    return out


class Bridge:
    def __init__(self):
        self.sim = (rospy.get_param("~sim_host", "127.0.0.1"), int(rospy.get_param("~cmd_port", 4244)))
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.5))
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", int(rospy.get_param("~state_port", 4245))))
        self.rx.settimeout(0.5)
        self.cmd = (0.0, 0.0)
        self.cmd_stamp = rospy.Time(0)
        self.lock = threading.Lock()
        self.odom_pub = rospy.Publisher("~odom", Odometry, queue_size=10)
        self.truth_pub = rospy.Publisher("~ground_truth", Odometry, queue_size=10)
        self.publish_tf = bool(rospy.get_param("~publish_tf", True))
        self.tf = tf2_ros.TransformBroadcaster()
        self.sensors = Sensors() if rospy.get_param("~sensors", False) else None
        self.clock_pub = rospy.Publisher("/clock", Clock, queue_size=10) \
            if rospy.get_param("~publish_clock", False) else None
        self.last_clock = None
        rospy.Subscriber("cmd_vel", Twist, self.on_cmd, queue_size=1)
        self.packets = 0
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param("~rate", 50.0))), self.send_cmd)
        threading.Thread(target=self.recv_loop, daemon=True).start()
        rospy.loginfo("rumoca bridge: /cmd_vel -> udp %s:%d, state <- udp :%d, odom on %s",
                      self.sim[0], self.sim[1], self.rx.getsockname()[1], self.odom_pub.resolved_name)

    def on_cmd(self, msg):
        with self.lock:
            self.cmd = (msg.linear.x, msg.angular.z)
            self.cmd_stamp = rospy.Time.now()
        # Say what arrives: teleop_twist_keyboard's w/x/q/z keys change its
        # speed SETTING and publish an all-zero Twist, which looks like "the
        # bridge is broken" when it is working.
        rospy.loginfo_throttle(1.0, "rumoca bridge: /cmd_vel v=%.2f m/s w=%.2f rad/s%s" % (
            msg.linear.x, msg.angular.z,
            "  (zero: in teleop_twist_keyboard drive with i/j/l/,/k, not w/a/s/d)"
            if msg.linear.x == 0.0 and msg.angular.z == 0.0 else ""))

    def send_cmd(self, _event):
        with self.lock:
            v, w = self.cmd
            if (rospy.Time.now() - self.cmd_stamp).to_sec() > self.cmd_timeout:
                v, w = 0.0, 0.0
        self.tx.sendto(pack_table([v, w]), self.sim)

    def recv_loop(self):
        warned = False
        while not rospy.is_shutdown():
            try:
                data, _ = self.rx.recvfrom(2048)
            except socket.timeout:
                if self.packets == 0 and not warned:
                    rospy.logwarn("rumoca bridge: no state packets yet; is ./run_sim.sh --ros running?")
                    warned = True
                continue
            try:
                s = unpack_table(data, STATE_FIELDS)
            except struct.error:
                continue
            if len(s) < len(STATE_FIELDS):
                continue
            self.packets += 1
            if self.packets == 1:
                rospy.loginfo("rumoca bridge: receiving sim state (t=%.2f s)", s["t"])
            self.publish(s)

    def stamp(self, t):
        """ROS time for this packet: the sim's own clock (+1 s, since ROS
        treats time 0 as 'not started'), or wall time without publish_clock.
        Returns None for a stale out-of-order packet."""
        if self.clock_pub is None:
            return rospy.Time.now()
        if self.last_clock is not None and self.last_clock - 1.0 < t <= self.last_clock:
            return None     # duplicate/reordered (a bigger step back = sim reset: let it through)
        self.last_clock = t
        now = rospy.Time.from_sec(t + 1.0)
        self.clock_pub.publish(Clock(clock=now))
        return now

    def publish(self, s):
        now = self.stamp(s["t"])
        if now is None:
            return
        qz, qw = math.sin(s["psi"] / 2), math.cos(s["psi"] / 2)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = s["x"]
        odom.pose.pose.position.y = s["y"]
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = s["vx"]
        odom.twist.twist.linear.y = s["vy"]   # side-slip: real skid-steer physics, not zero
        odom.twist.twist.angular.z = s["r"]
        self.odom_pub.publish(odom)
        e, n, yaw = sm.sim_to_world(s["x"], s["y"], s["psi"],
                                    self.sensors.spawn if self.sensors else (0.0, 0.0, 0.0))
        truth = Odometry()
        truth.header.stamp = now
        truth.header.frame_id = "rumoca_world"      # ENU about the datum; NOT a TF frame
        truth.child_frame_id = self.base_frame
        truth.pose.pose.position.x, truth.pose.pose.position.y = e, n
        truth.pose.pose.orientation.z, truth.pose.pose.orientation.w = yaw_quat(yaw)
        truth.twist = odom.twist
        self.truth_pub.publish(truth)
        if self.sensors:
            self.sensors.step(s, now, (e, n, yaw))
        if not self.publish_tf:
            return
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = s["x"]
        t.transform.translation.y = s["y"]
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)


if __name__ == "__main__":
    rospy.init_node("rumoca", anonymous=False)  # topics: /rumoca/odom
    Bridge()
    rospy.spin()
