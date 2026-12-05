#!/usr/bin/env bash
# Re-drive a joystick field run in the Rumoca sim and record a bag to score.
#
#   ./scorecard/run_replay.sh                         # stage5_rtk_1553.bag, seed 1
#   BAG=... SEED=2 SPAWN_YAW=-1.53 GPS_MODE=field OUT=... ./scorecard/run_replay.sh
#
# Starts, in order: the sim (run_sim.sh --ros), the bridge + stock EKF
# (rumoca_jackal.launch, which starts roscore), the field's GPS localization
# (agbot_gps_nav gps_localization.launch: navsat_transform + ekf_map), a
# rosbag recorder, then replay_wheels.py in the foreground. When the replay
# ends everything this script started is stopped BY PID (never pkill -f: see
# CLAUDE.md). Refuses to start if a roscore or sim is already up.
#
# Then score it:  ~/agbot_venv/bin/python3 scorecard/scorecard.py
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
WS="$(cd "$ROOT/../.." && pwd)"
BAG="${BAG:-$WS/src/stage5_rtk_1553.bag}"
SEED="${SEED:-1}"
GPS_MODE="${GPS_MODE:-field}"
# Field stage5: true heading of the line -80.6 deg, but the EKF had drifted to
# +16 deg by the first motion (it boots at an arbitrary yaw). The sim EKF boots
# at 0 and drifts ~+8 deg over the same 84 s park, so -1.53 rad gives the same
# ~97 deg heading error at the first motion as the field had.
SPAWN_YAW="${SPAWN_YAW:--1.53}"
OUT="${OUT:-$ROOT/scorecard/data/sim_stage5_seed$SEED}"
mkdir -p "$(dirname "$OUT")"

if pgrep -x rosmaster >/dev/null || pgrep -x rumoca >/dev/null; then
  echo "A roscore or rumoca sim is already running; stop it first (rosrun agbot_bringup sim_teardown.sh)." >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"

PIDS=()
cleanup() {
  echo "== stopping (${PIDS[*]})"
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT "${PIDS[i]}" 2>/dev/null || true; sleep 2; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null || true; done
}
trap cleanup EXIT

"$ROOT/run_sim.sh" --ros >"$OUT.sim.log" 2>&1 &
PIDS+=($!)
sleep 4
roslaunch agbot_rumoca_bridge rumoca_jackal.launch gps_mode:="$GPS_MODE" seed:="$SEED" \
  spawn_yaw:="$SPAWN_YAW" >"$OUT.bridge.log" 2>&1 &
PIDS+=($!)
until rostopic list 2>/dev/null | grep -q /odometry/filtered; do sleep 1; done
roslaunch agbot_gps_nav gps_localization.launch >"$OUT.loc.log" 2>&1 &
PIDS+=($!)
sleep 3
rosbag record -O "$OUT.bag" /gps/fix /imu/data /jackal_velocity_controller/odom \
  /odometry/filtered /odometry/filtered/global /odometry/gps /rumoca/ground_truth \
  /cmd_vel /tf /tf_static >"$OUT.record.log" 2>&1 &
PIDS+=($!)
sleep 2
echo "== replaying $BAG (seed $SEED, GPS $GPS_MODE, spawn_yaw $SPAWN_YAW) -> $OUT.bag"
python3 "$HERE/replay_wheels.py" _bag:="$BAG" _log_csv:="$OUT.track.csv" \
  __name:=replay_wheels
echo "== replay finished"
