#!/usr/bin/env python3
"""Step 1 of fitting JackalSkidSteer.mo to the real robot: bag -> CSV.

For every /odometry/filtered message (50 Hz) write one row with what the robot
was TOLD to do (the latest /cmd_vel, who sent it, how old it is) next to what
it DID (EKF forward speed and yaw rate, pose).

    source /opt/ros/noetic/setup.bash
    python3 extract_bags.py ~/bags/corn_1117_deploy_*.bag      # -> data/<bag>.csv

Columns
  t           s since bag start (bag record time, the same clock for all topics)
  cmd_v/cmd_w latest /cmd_vel linear.x [m/s] / angular.z [rad/s] (zero-order hold)
  cmd_src     node that published it (move_base, vision_nav_node, ...)
  cmd_age     s since that message; stale commands are NOT what the wheels got
              (the Jackal's twist_mux times /cmd_vel out after 0.5 s)
  teleop      1 while the joystick deadman (buttons 4/5) is held: twist_mux then
              drives from the joystick, whose command is not in these bags, so
              those rows must be excluded from fitting
  v, vy, w    /odometry/filtered twist: v and vy from the wheel encoders; w is the
              EKF fusion of wheel-odometry yaw rate and the IMU gyro
              (jackal_control/config/robot_localization.yaml)
  x, y, yaw   /odometry/filtered pose (odom frame)
"""
import csv
import math
import os
import sys

import rosbag

DEADMAN = (4, 5)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def extract(path):
    bag = rosbag.Bag(path)
    t0 = bag.get_start_time()
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, os.path.splitext(os.path.basename(path))[0] + ".csv")
    cmd = (0.0, 0.0, "", -1e9)
    teleop = 0
    rows = 0
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "cmd_v", "cmd_w", "cmd_src", "cmd_age", "teleop", "v", "vy", "w", "x", "y", "yaw"])
        for topic, msg, t, conn in bag.read_messages(
                topics=["/cmd_vel", "/odometry/filtered", "/bluetooth_teleop/joy"],
                return_connection_header=True):
            ts = t.to_sec() - t0
            if topic == "/cmd_vel":
                src = conn.get("callerid", b"")
                src = src.decode() if isinstance(src, bytes) else src
                cmd = (msg.linear.x, msg.angular.z, src.lstrip("/"), ts)
            elif topic == "/bluetooth_teleop/joy":
                teleop = int(any(i < len(msg.buttons) and msg.buttons[i] for i in DEADMAN))
            else:
                tw, p = msg.twist.twist, msg.pose.pose
                w.writerow([f"{ts:.3f}", f"{cmd[0]:.4f}", f"{cmd[1]:.4f}", cmd[2], f"{ts - cmd[3]:.3f}",
                            teleop, f"{tw.linear.x:.4f}", f"{tw.linear.y:.4f}", f"{tw.angular.z:.4f}",
                            f"{p.position.x:.4f}", f"{p.position.y:.4f}", f"{yaw_of(p.orientation):.5f}"])
                rows += 1
    bag.close()
    print(f"{os.path.basename(path)} -> {out} ({rows} rows)")
    return out


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for p in sys.argv[1:]:
        extract(p)
