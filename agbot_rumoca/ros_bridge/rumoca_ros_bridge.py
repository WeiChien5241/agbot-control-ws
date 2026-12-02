#!/usr/bin/env python3
"""ROS1 <-> Rumoca bridge for the browser Jackal (agbot_rumoca).

    /cmd_vel (geometry_msgs/Twist)  --UDP-->  Rumoca model inputs
    Rumoca model state              --UDP-->  ~odom (nav_msgs/Odometry) + TF odom->base_link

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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_bfbs import MESSAGES  # noqa: E402  (the field order both sides share)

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
        self.tf = tf2_ros.TransformBroadcaster()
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

    def publish(self, s):
        now = rospy.Time.now()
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
