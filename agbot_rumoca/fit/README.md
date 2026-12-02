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
- The model as written predicts ~82 % in a spin, so it turns too well: step 2
  fits `tau_max`, `K_speed`, `J_wheel` and the soil friction to these data.
