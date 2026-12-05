#!/usr/bin/env python3
"""Drive the Rumoca Jackal so its WHEELS do what a field robot's wheels did.

A joystick-driven field bag has no /cmd_vel (the joystick goes straight to the
Jackal's twist_mux and is not recorded), so its commands cannot be replayed.
What it does have is the wheel encoders' twist on
/jackal_velocity_controller/odom. This node replays THAT: it publishes /cmd_vel
so that the sim's own wheel odometry tracks the field's, using

    cmd = ref(t + lead) / gain  +  Ki * integral(ref - measured)

(feedforward through the fitted drivetrain's steady-state gain, plus integral
action on the wheel-speed error). With the wheels matched, whatever differs
between the field run and the sim run is down to the things being scored:
wheel/soil slip, the sensor models and the EKFs, not the operator.

Time zero is the first /clock after start-up (the sim runs on sim time); the
reference is the bag's wheel twist from the bag's first message on. The node
writes its own tracking error to ~log_csv and shuts down when the reference
ends.

Params: ~bag (field bag path), ~topic (/jackal_velocity_controller/odom),
~lead (0.12 s), ~gain_v (0.95), ~gain_w (0.69), ~ki_v (1.5), ~ki_w (1.5),
~rate (50 Hz), ~log_csv ("" = none), ~t_end (0 = whole bag).
"""
import bisect
import csv

import rosbag
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def load_reference(path, topic):
    t, v, w = [], [], []
    with rosbag.Bag(path) as bag:
        for _, m, _ in bag.read_messages(topics=[topic]):
            t.append(m.header.stamp.to_sec())
            v.append(m.twist.twist.linear.x)
            w.append(m.twist.twist.angular.z)
    t0 = t[0]
    return [x - t0 for x in t], v, w


class Reference:
    def __init__(self, t, v, w):
        self.t, self.v, self.w = t, v, w

    def at(self, tq):
        """Linear interpolation; zero outside the recording."""
        if tq <= self.t[0] or tq >= self.t[-1]:
            return 0.0, 0.0
        i = bisect.bisect_right(self.t, tq)
        a = (tq - self.t[i - 1]) / (self.t[i] - self.t[i - 1])
        return (self.v[i - 1] + a * (self.v[i] - self.v[i - 1]),
                self.w[i - 1] + a * (self.w[i] - self.w[i - 1]))


class Replay:
    def __init__(self):
        bag = rospy.get_param("~bag")
        topic = rospy.get_param("~topic", "/jackal_velocity_controller/odom")
        self.ref = Reference(*load_reference(bag, topic))
        self.lead = float(rospy.get_param("~lead", 0.12))
        self.gain = (float(rospy.get_param("~gain_v", 0.95)), float(rospy.get_param("~gain_w", 0.69)))
        self.ki = (float(rospy.get_param("~ki_v", 1.5)), float(rospy.get_param("~ki_w", 1.5)))
        t_end = float(rospy.get_param("~t_end", 0.0))
        self.t_end = t_end if t_end > 0 else self.ref.t[-1]
        self.meas = (0.0, 0.0)
        self.integ = [0.0, 0.0]
        self.t0 = None
        self.last = None
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/jackal_velocity_controller/odom", Odometry, self.on_odom, queue_size=1)
        path = rospy.get_param("~log_csv", "")
        self.log = None
        if path:
            self.log_file = open(path, "w", newline="")
            self.log = csv.writer(self.log_file)
            self.log.writerow(["t", "v_ref", "w_ref", "v_meas", "w_meas", "v_cmd", "w_cmd"])
        rospy.loginfo("replay_wheels: %.1f s of wheel twist from %s", self.ref.t[-1], bag)
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param("~rate", 50.0))), self.tick)

    def on_odom(self, m):
        self.meas = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def tick(self, _event):
        now = rospy.Time.now().to_sec()
        if now == 0.0:
            return
        if self.t0 is None:
            self.t0 = now
            rospy.loginfo("replay_wheels: started at sim time %.2f", now)
        t = now - self.t0
        if t > self.t_end:
            self.pub.publish(Twist())
            rospy.loginfo("replay_wheels: reference finished at t=%.1f s", t)
            if self.log:
                self.log_file.close()
            rospy.signal_shutdown("replay done")
            return
        dt = 0.0 if self.last is None else max(0.0, min(now - self.last, 0.1))
        self.last = now
        ref_now = self.ref.at(t)
        ref_ff = self.ref.at(t + self.lead)
        cmd = []
        for k in range(2):
            moving = abs(ref_now[k]) > 1e-3 or abs(ref_ff[k]) > 1e-3
            if moving:
                self.integ[k] += (ref_now[k] - self.meas[k]) * dt
            else:
                self.integ[k] = 0.0        # parked: hold zero, don't wind up on noise
            cmd.append(ref_ff[k] / self.gain[k] + self.ki[k] * self.integ[k] if moving else 0.0)
        msg = Twist()
        msg.linear.x, msg.angular.z = cmd
        self.pub.publish(msg)
        if self.log:
            self.log.writerow(["%.3f" % t, "%.4f" % ref_now[0], "%.4f" % ref_now[1],
                               "%.4f" % self.meas[0], "%.4f" % self.meas[1],
                               "%.4f" % cmd[0], "%.4f" % cmd[1]])


if __name__ == "__main__":
    rospy.init_node("replay_wheels")
    Replay()
    rospy.spin()
