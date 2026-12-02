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
| `run_sim.sh` | Setup + launch helper. |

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

Measured with the default (assumed) drivetrain numbers, 0.5 m/s cruise then a
spin in place:

| case | mass | cruise torque | cruise power | spin peak torque |
|---|---|---|---|---|
| dry soil | 20.4 kg | 7 % | 5.8 W | 56 % |
| +15 kg payload | 33.4 kg | 12 % | 9.4 W | 70 % |
| mud | 20.4 kg | 15 % | 11.3 W | 49 % |
| +15 kg in mud | 33.4 kg | 24 % | 17.8 W | 65 % |

⚠ `tau_max`, `J_wheel` and `K_speed` are **assumed**: Clearpath doesn't
publish them. The percentages are only as good as those three numbers until they
are fitted to field data (the plan's step 2: `/cmd_vel` vs `/odometry/filtered`
from the Nov 17 corn bags).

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
- **No ROS.** Rumoca has no ROS bridge (see `RUMOCA_research.md`, "Findings").
