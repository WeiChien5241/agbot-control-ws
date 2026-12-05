Field: `stage5_rtk_1553.bag`

Sim: `sim_stage5_seed1.bag`

| Metric | Field | Sim (1 run) | Note |
|---|---|---|---|
| **Drive reproduction** (same wheel motion) | | | |
| distance driven, wheel odometry (m) | 38.4 | 39.0 | replay check: should match |
| GPS distance from start at stop@28s (m) | 12.91 | 13.54 |  |
| GPS distance from start at stop@79s (m) | 0.22 | 0.32 |  |
| GPS distance from start at stop@139s (m) | 1.16 | 1.22 |  |
| GPS distance from start at stop@153s (m) | 0.29 | 0.53 |  |
| path difference vs field GPS, RMS / max (m) |  | 0.51 / 1.34 | sim TRUE antenna vs field GPS (float ±0.2-0.4 m for most of it) |
| heading difference vs field gyro, median / max (deg) |  | 5.6 / 46.8 | sim TRUE yaw vs field bias-corrected gyro |
| gyro / wheel yaw rate while turning | 0.97 | 1.07 | 1.0 = no turn slip |
| GPS distance / wheel distance on straights | 0.97 | 1.00 | < 1.0 = wheels over-report the ground covered |
| **Localization** (stock EKF + navsat + ekf_map, unchanged) | | | |
| map-yaw drift while parked (deg/min) | 6.9 | 5.8 |  |
| heading error at first course fix (deg) | 58 | 66 | set by spawn_yaw |
| driving until heading first within 10 deg (m) | 1.2 | 1.8 |  |
| ... (s) | 3.1 | 4.1 |  |
| heading error afterwards, median / p95 (deg) | 1.0 / 4.3 | 1.9 / 5.7 | EKF map yaw vs GPS course on straights |
| ... share of samples outside 5 deg | 2% | 10% |  |
| **GPS** | | | |
| time in RTK float / fixed after first motion (s) | 123 / 44 | 144 / 23 | sim gps_mode:=field |
| sim TRUE end position vs true start (m) |  | 0.70 | sim only |
