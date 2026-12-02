#!/usr/bin/env python3
"""How trustworthy is /odometry/filtered's yaw rate? Compare it with the two
gyros and with pure wheel odometry on a bag that recorded all of them.

    python3 check_yaw_sources.py ~/bags/mapping_2026-11-17-11-30-20.bag

Wheel odometry computes yaw rate from left/right wheel speeds; on a skid-steer
robot that over-reads whenever the wheels scrub. A gyro measures the body's
real rotation. /odometry/filtered fuses both (robot_localization.yaml), so its
yaw rate sits somewhere between: this prints where.
"""
import sys
import numpy as np
import rosbag

bag = rosbag.Bag(sys.argv[1])
series = {k: ([], []) for k in ["/imu/data", "/gx5/imu/data", "/jackal_velocity_controller/odom", "/odometry/filtered"]}
for topic, msg, t in bag.read_messages(topics=list(series)):
    wz = msg.angular_velocity.z if "imu" in topic else msg.twist.twist.angular.z
    series[topic][0].append(t.to_sec()); series[topic][1].append(wz)
grid = np.arange(max(s[0][0] for s in series.values()), min(s[0][-1] for s in series.values()), 0.02)
w = {k: np.interp(grid, *map(np.array, v)) for k, v in series.items()}
gyro = w["/imu/data"]
turning = np.abs(gyro) > 0.15
print(f"{len(grid) * 0.02:.0f} s on a common clock, {turning.sum() * 0.02:.0f} s turning (|gyro| > 0.15 rad/s)")
for k in series:
    x = w[k][turning]
    slope = float(np.dot(x, gyro[turning]) / np.dot(gyro[turning], gyro[turning]))
    corr = float(np.corrcoef(x, gyro[turning])[0, 1])
    print(f"  {k:34s} = {slope:5.2f} x  /imu/data gyro   (correlation {corr:.3f})")
