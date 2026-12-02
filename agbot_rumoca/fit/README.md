# Fitting JackalSkidSteer.mo to the real robot

Step 1 (done 2026-12-02): bags → CSV, survey what's usable.

```bash
source /opt/ros/noetic/setup.bash
python3 fit/extract_bags.py ~/bags/corn_1117_deploy_*.bag ~/agbot_control_ws/src/transit1_1324.bag
~/agbot_venv/bin/python3 fit/survey.py              # report + fit/survey.png
python3 fit/check_yaw_sources.py ~/bags/mapping_2026-11-17-11-30-20.bag
```

`data/*.csv` is regenerated from the bags and not committed.

## Findings (Nov 17 corn field + Oct 28 transit, autonomous driving only)

- 1123 s recorded, 1106 s usable (joystick deadman not held), **513 s moving**:
  152 s straight, 151 s spinning in place, 210 s arcs. Commanders: vision_nav_node
  and move_base.
- **Forward speed** reaches **95 %** of the command (IQR 94-96 %, 28 segments),
  after a **0.10-0.16 s delay** and a **0.10 s time constant**.
- **Turn rate** reaches only **64 %** of the command when spinning in place (IQR
  55-72 %, 27 segments), and ~46 % in arcs (noisier).
- That turn rate is trustworthy: on the same-day mapping bag,
  `/odometry/filtered` yaw rate = 1.00 × the gyro (r = 0.999), the second
  gyro (gx5) agrees within 2 %, and wheel-odometry yaw rate also matches the
  gyro. So the shortfall is the **wheels not reaching their commanded speed
  in turns** (drivetrain-limited in soil), not extra sliding.
- (Correction: the guessed model gives 59 % at a 0.5 rad/s spin command; the
  82 % quoted earlier was at full stick, 1.4 rad/s, a different command.)

## Step 2: the fit (done 2026-12-02)

```bash
./fit/build_model.sh                                # .mo -> C via `rumoca compile --target c-ode`
~/agbot_venv/bin/python3 fit/fit_model.py           # soil held fixed (default)
~/agbot_venv/bin/python3 fit/fit_model.py --soil free
```

The recorded commands are replayed through the Rumoca-compiled model (C, RK4
2 ms, `replay.c`): 248 s of driving per 0.05 s. scipy `least_squares` fits
on `corn_1117_deploy_..._12-41-20` (250 s), and VALIDATION is the other Nov 17
bag plus the Oct 28 transit (286 s), never seen by the fit.

| | guessed | fitted |
|---|---|---|
| validation speed error (rms) | 0.032 m/s | **0.012 m/s** (-62 %) |
| validation yaw-rate error (rms) | 0.061 rad/s | **0.041 rad/s** (-34 %) |
| `tau_max` peak wheel torque | 4.0 N m | **4.7 N m** |
| `K_speed` speed-loop gain | 2.0 | **2.36** |
| `c_rr` rolling resistance | 0.06 | **0.024** |
| command delay | - | **0.02 s** |
| `J_wheel` | 0.03 | 0.37 (effective: absorbs the ~0.1 s response lag) |

Plot: `fit/fit_result_soil_fixed.png` (validation bag: real black, guessed
red, fitted green). These values are now the defaults in `JackalSkidSteer.mo`.

Limits, stated plainly:
- **Soil friction is not identifiable from these bags.** Fitting it too
  (`--soil free`) gives a similar error (0.012 / 0.038) but runs mu_long to 1.5
  and mu_lat to 0.1, the bounds: at 0.15 m/s with gentle turns, slippery soil
  and a weak speed loop produce the same shortfall. So mu stays at dry-loam
  values (0.6 / 0.5) and the drivetrain is fitted against that assumption.
- The fitted model stops a bit slower than the robot after a 0.5 m/s burst
  (the effective J trades against delay); almost all data is at 0.15-0.25 m/s.
- The 64 % spin is reproduced as 69 %.

To pin down soil vs motor, record a short dedicated drive (speed steps at
0.2/0.5/1.0 m/s, spins at 0.3/0.6/1.0 rad/s) with `/feedback`
(jackal_msgs: per-motor current and measured wheel velocity) in the bag:
motor current is torque, which separates the two directly.
