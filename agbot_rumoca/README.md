# agbot_rumoca: drive the Jackal in a corn field, in a browser

A keyboard-driven Jackal on dirt between corn rows, simulated with
[Rumoca](https://github.com/CogniPilot/rumoca) (a Modelica compiler) and drawn
with Three.js. **No ROS, no Gazebo.** It is built the same way as CogniPilot's
own `examples/interactive/rover` demo.

This is NOT a catkin package (no `package.xml`); `catkin build` ignores it.

## Run it

```bash
cd ~/agbot_control_ws/src/agbot_rumoca
./run_sim.sh --setup     # ONE time: rumoca CLI, Node.js, viewer web files (no sudo)
./run_sim.sh             # every time; Ctrl-C to stop
```

Then open **http://localhost:8080** in Chrome or Edge (on Windows, WSL forwards
localhost automatically). Click the 3D view once so it gets the keyboard.

`run_sim.sh` refuses to start if port 8080 is taken: a sim left running in
another terminal keeps serving the OLD files, so edits seem to do nothing.
Stop that one, or use `PORT=8090 ./run_sim.sh`.

## Web version (no install, share a link)

`web/` is a static site: the browser downloads the Rumoca compiler
(WebAssembly, 52 MB, once), compiles `JackalSkidSteer.mo` itself and runs it,
the same way CogniPilot's playground and Microduck page do. Phones get on-screen
sticks.

```bash
./web/build_web.sh --serve      # build web/dist/ and test it at http://localhost:8095
```

To publish: GitHub repo → **Settings → Pages → Source: GitHub Actions**. Then the
workflow `.github/workflows/agbot-rumoca-pages.yml` deploys `web/dist/` on every
push touching `agbot_rumoca/` (or Actions → "agbot_rumoca web sim" → Run
workflow). `web/dist/` can also be copied to any static web server.

## ROS mode (drive it from /cmd_vel)

Rumoca has no ROS support, but it can exchange FlatBuffer messages over UDP.
`ros_bridge/rumoca_ros_bridge.py` (rospy, stdlib only) speaks that:
`/cmd_vel` → sim, and sim → `/rumoca/odom` (nav_msgs/Odometry, 124 Hz) + TF
`odom → base_link`. If `/cmd_vel` stops for 0.5 s it sends zero.

```bash
./run_sim.sh --ros                          # terminal 1: sim, driven by UDP
roscore                                     # terminal 2
python3 ros_bridge/rumoca_ros_bridge.py     # terminal 3 (ROS sourced)
rosrun teleop_twist_keyboard teleop_twist_keyboard.py _repeat_rate:=10
rostopic echo /rumoca/odom
```

In teleop_twist_keyboard: **i** forward, **,** back, **j / l** turn, **k** stop.
**w/x/q/z are NOT drive keys**: they change its speed setting and send zero.
`_repeat_rate:=10` makes it keep sending the last command; without it, it only
publishes while a key is pressed, and the bridge stops the robot after 0.5 s of
silence (a safety stop like the real Jackal's).

Tested 2026-12-02: 4 s of `/cmd_vel` v=0.5 m/s, w=0.5 rad/s moved it to
(1.43, 1.15) m at 78° heading, and it stopped when the commands stopped.
The LiDAR and camera are drawn in the browser, so they are NOT on ROS topics.

## GPS mode: run agbot_gps_nav on the Rumoca Jackal (added 2026-12-03)

`ros_bridge/` is a small catkin package, `agbot_rumoca_bridge` (the rest of
`agbot_rumoca/` is not). Its launch file makes the sim look like the real robot
from ROS's point of view: the bridge publishes the drivers' topics and the
Jackal's own stock EKF runs on them, so `agbot_gps_nav` runs **unchanged**.

```bash
cd ~/agbot_control_ws && catkin build agbot_rumoca_bridge && source devel/setup.bash
./src/agbot_rumoca/run_sim.sh --ros                                   # terminal 1
roslaunch agbot_rumoca_bridge rumoca_jackal.launch                    # terminal 2 (starts roscore)
roslaunch agbot_gps_nav gps_nav.launch click_mode:=direct             # terminal 3
rostopic pub -1 /gps_nav_node/goal_wgs84 geometry_msgs/PointStamped \
  '{header: {frame_id: wgs84}, point: {x: -86.99620504, y: 40.49495502}}'   # 10 m E, 3 m N
rostopic echo /rumoca/ground_truth      # TRUE pose, ENU metres about the datum
```

| Topic | Like the real | Model (sensor_models.py), measured from |
|---|---|---|
| `/gps/fix` | Reach M2 / reach_ros_node, 1 Hz, `navsat_link` | `rtk_static_1513.bag`, `stage5_rtk_1553.bag` |
| `/imu/data` | gyro z, +0.0017 rad/s bias (6°/min) | `rtk_static_1513.bag` (robot still) |
| `/jackal_velocity_controller/odom` | diff_drive_controller from wheel speeds (cannot see slip) | control.yaml |
| `/odometry/filtered`, TF `odom→base_link` | the stock Jackal EKF, unmodified | `jackal_control` config |
| `/clock` | sim time (`/use_sim_time` true) | see ⚠ below |

Launch args: `gps_mode:=fixed|float|single|field|flaky`. `field` copies the
Reach's Nov 17 behaviour: RTK fixed while parked, then float as soon as the
robot starts moving, for 120 s. In float the track is smooth but offset about
0.2-0.4 m, and the driver still reports a 1 cm sigma. `spawn_yaw:=1.2` makes
the robot boot facing 69° away from east, which only the GPS can see.
`gyro_bias:=`, `seed:=`, `spawn_east/north:=`.

First results (2026-12-03, seed 1):

| Run | Localization error vs truth | Arrival (truth vs goal) |
|---|---|---|
| RTK fixed, boot facing east, 10.5 m goal | ≤ 5.4 cm, ≤ 1.5° | 0.25 m short (tolerance 0.3) |
| `field` GPS (float all run), boot 69° off, 20 m goal | 67° → < 4° after 3.4 m; max sideways excursion 1.70 m | **0.50 m off**: the float offset, trusted because the reported sigma is 1 cm |

⚠ **ROS must run on sim time on this laptop.** WSL steps its wall clock back
about 2.5 s every ~30 s (measured 2026-12-03). On wall time, every node logs
"Detected jump back in time" and clears its TF buffer, which briefly threw the
map-frame estimate 10 m off. The bridge therefore publishes `/clock`.
⚠ Don't run this alongside Gazebo: both publish the same driver topics.

## Scorecard: the same field run, real vs sim (added 2026-12-04)

How far can data from this sim be trusted? `scorecard/` re-drives a real
joystick run in the sim and scores both with the SAME metrics.

```bash
./scorecard/run_replay.sh                 # ~5 min; stage5_rtk_1553.bag, SEED=1
source /opt/ros/noetic/setup.bash
~/agbot_venv/bin/python3 scorecard/scorecard.py   # -> scorecard/stage5.md + .png
```

A joystick bag has no `/cmd_vel`, so `replay_wheels.py` makes the sim's
**wheel encoders** track the field's (feedforward + integral). With the wheels
matched, every remaining difference is slip physics, sensor models or the EKFs.
The field localization stack runs unchanged (stock EKF + `gps_localization.launch`),
with `gps_mode:=field` and `spawn_yaw:=-1.53` (the field's ~97° boot heading error).

First result (seed 1, `scorecard/stage5.md`, `scorecard/stage5.png`):

| Metric | Field | Sim |
|---|---|---|
| GPS distance / wheel distance on straights | 0.97 | **1.00** |
| gyro / wheel yaw rate while turning | 0.97 | **1.07** |
| far end of the 13 m line, from start (m) | 12.91 | 13.54 |
| back at the start after the square (m) | 0.29 | 0.53 |
| sim true antenna vs field GPS, RMS / max (m) | | 0.51 / 1.34 |
| map-yaw drift parked (deg/min) | 6.9 | 5.8 |
| driving until heading first within 10° (m) | 1.2 | 1.8 |
| heading error afterwards, median / p95 (deg) | 1.0 / 4.3 | 1.9 / 5.7 |

What it says:
- **Localization behaves like the field.** Drift, heading convergence from a
  ~60° error and steady heading error all agree to within a degree or two.
  The sim is a bit noisier in heading (10% of samples outside 5° vs 2%).
- **The out-and-back line matches.** The 0.6 m overshoot at the far end is the
  field's ~3% wheel slip, which the sim does not have (its true path equals its
  wheel-odometry path to the cm), plus a 1.5% replay overshoot (39.0 vs 38.4 m).
- **Turns are the gap.** For the same wheel motion the sim body turns ~10% more
  than the real one, so every corner of the square over-rotates and the path
  drifts up to 1.3 m. That is `mu_lat`/`mu_long` (skid-steer scrub), which the
  Nov 17 fit could not identify. This ratio is a direct target for it.
- Scoring the field bag also found that the Oct notes' "2.5 cm return to the
  tape" was really **0.29 m** (GPS_testing_10-05.md, corrected).

Next: fit the scrub (target turn ratio 0.97) and a longitudinal slip/radius
term (target 0.97), re-run, and pool several seeds.

Unit tests (no ROS): `cd agbot_rumoca && python3 -m pytest test/`, 18 passed.

`ros_bridge/agbot_rumoca.bfbs` (the message schema) is generated by
`ros_bridge/make_bfbs.py`, so Google's `flatc` isn't needed.

| Key | Does |
|---|---|
| W / S (or ↑ / ↓) | drive forward / back |
| A / D (or ← / →) | turn left / right (skid-steer, in place if not driving) |
| C | camera: chase → front camera (what the segmentation model sees) → mast |
| L | LiDAR points on/off |
| P | sensor panel (camera feed + VLP-16 top view) on/off |
| R | reset |
| mouse drag / wheel | orbit / zoom the chase camera |

## Files

| File | What it is |
|---|---|
| `JackalSkidSteer.mo` | **The physics.** Planar skid-steer Jackal on soil: 4 wheel/soil contacts with slip, motor torque limit, mass and payload. Edit parameters here. |
| `rumoca-scenario.toml` | Wires keyboard → model inputs, streams outputs to the browser, cameras, ports. |
| `jackal_field_scene.js` | **The 3D world.** Soil, 6 corn rows 0.75 m apart, the Jackal CAD, LiDAR ray-casting, camera feed, HUD. Drawing only, no physics. |
| `assets/models/*.glb` | Jackal body and wheel, converted from `jackal_description/meshes/*.stl`. |
| `tools/stl_to_glb.py` | That converter (numpy only). Re-run if the CAD changes. |
| `JackalScriptedRun.mo` | Same Jackal with scripted inputs, for batch tests and plots. |
| `run_sim.sh` | Setup + launch helper (`--ros`, `PORT=`). |
| `rumoca-scenario.ros.toml` | Same sim, driven by ROS through the UDP link. |
| `ros_bridge/` | catkin package `agbot_rumoca_bridge`: rospy bridge, schema generator, `sensor_models.py` (GPS/IMU/wheel models), `rumoca_jackal.launch`. |
| `scorecard/` | Sim-vs-field scorecard: `run_replay.sh` (re-drive a field bag by wheel speeds), `scorecard.py` + `metrics.py`, results `stage5.md`/`.png`. |
| `test/` | pytest for `sensor_models.py` and the scorecard metrics. |
| `web/` | Static browser version (`build_web.sh`, `index.html`, `main.js`). |

## Mechanical-team "what if" runs (no browser needed)

Change a parameter in a wrapper model and compare numbers:

```bash
cd ~/rumoca
rumoca sim ~/agbot_control_ws/src/agbot_rumoca/JackalScriptedRun.mo \
  --source-root ~/agbot_control_ws/src/agbot_rumoca \
  --t-end 10 --solver rk-like --dt 0.004 -o /tmp/run.html   # or -o run.csv
```

Open `/tmp/run.html` for interactive plots. To try a heavier payload or mud,
add modifiers inside `JackalScriptedRun.mo`, e.g.
`JackalSkidSteer jackal(m_payload = 15, mu_long = 0.35, mu_lat = 0.3, c_rr = 0.12, throttle = ..., turn = ...)`.

With the drivetrain FITTED to the Nov 17 field data (fit/README.md), 0.5 m/s
cruise then a spin in place (mud = mu 0.35/0.3, c_rr 0.12):

| case | mass | cruise torque | cruise power | spin peak torque |
|---|---|---|---|---|
| dry soil | 20.4 kg | 3 % | 2.4 W | 97 % |
| +15 kg payload | 33.4 kg | 4 % | 3.9 W | 97 % |
| mud | 20.4 kg | 13 % | 11.4 W | 95 % |
| +15 kg in mud | 33.4 kg | 21 % | 18.1 W | 94 % |

Spinning in place runs the motors at their limit in every case, which matches
the field: the real robot only reaches 64 % of a commanded spin rate.
Soil friction was NOT identifiable from the field data and is still assumed.

## What is real and what is not

- **Physics (Modelica):** mass, CoG, yaw inertia and geometry from
  `jackal.urdf.xacro`; skid-steer controller from `control.yaml`
  (`wheel_separation_multiplier` 1.5); soil friction per wheel with slip, so a
  turn really costs side-scrub torque and only gets ~82 % of the commanded
  yaw rate on dry soil. Flat ground only, no pitch/roll, no sinkage.
- **LiDAR (JavaScript):** VLP-16 geometry (16 beams, ±15°) at 1° azimuth,
  ray-cast against the ground and against each plant as a stalk + leafy
  canopy (55 % random return). The same approach as CogniPilot's Microduck,
  whose ToF sensor is ray-cast in Three.js and fed into the Modelica model.
- **Camera:** an 80° HFOV render from the real mount position. A cartoon
  corn field, so it is NOT a test of the DINOv3 segmentation model.
- **Corn contact is visual only:** plants fall over and are counted, but they
  do not push back on the robot.
- **Left/right:** Rumoca's viewer maps FLU to Three.js with a mirror, so the
  scenario feeds it `y_draw = -y`, `psi_draw = -psi` (see the model). The
  physics itself stays in ROS convention, so it can be compared with bags.
- **ROS:** `/cmd_vel` in; true pose, GPS, IMU, wheel odometry and `/clock`
  out, via `ros_bridge/`. Camera and LiDAR are not on ROS yet.
