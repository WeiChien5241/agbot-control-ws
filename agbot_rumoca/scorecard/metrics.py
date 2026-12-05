"""Sim-vs-field scorecard metrics (rospy-free; numpy only).

Every metric is computed the SAME way from a field bag and a sim bag, from the
topics both have: /gps/fix, /imu/data, /jackal_velocity_controller/odom and
/odometry/filtered/global. A sim bag also has /rumoca/ground_truth, used only
for the sim-only rows (the field has no ground truth beyond RTK GPS).

Inputs are plain arrays (see scorecard.py for the bag reader):
  gps    (N,4)  t, status, east, north   - local metres, any origin
  wheel  (N,3)  t, v, w                  - wheel-encoder twist
  gyro   (N,2)  t, wz
  ekf    (N,4)  t, x, y, yaw             - map-frame EKF (/odometry/filtered/global)
"""
import math

import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def motion_start(wheel, v_thresh=0.05):
    """Time of the first wheel motion."""
    i = np.argmax((np.abs(wheel[:, 1]) > v_thresh) | (np.abs(wheel[:, 2]) > v_thresh))
    return wheel[i, 0]


def interp(t, series, col):
    return np.interp(t, series[:, 0], series[:, col])


def segments(wheel, cond, min_len=1.0):
    """[(t_start, t_end)] where cond (bool per wheel sample) holds >= min_len s."""
    out, start = [], None
    for t, c in zip(wheel[:, 0], cond):
        if c and start is None:
            start = t
        elif not c and start is not None:
            if t - start >= min_len:
                out.append((start, t))
            start = None
    if start is not None and wheel[-1, 0] - start >= min_len:
        out.append((start, wheel[-1, 0]))
    return out


def course_over_ground(gps, wheel, baseline=2.0, min_speed=0.15, max_turn=0.05):
    """Heading of travel from consecutive GPS fixes `baseline` s apart, on
    straight segments only; reversing adds pi so it is the BODY heading.
    Returns (N,2): t_mid, heading."""
    out = []
    for i in range(len(gps)):
        j = np.searchsorted(gps[:, 0], gps[i, 0] + baseline - 0.25)
        if j >= len(gps) or gps[j, 0] - gps[i, 0] > baseline + 0.5:
            continue
        t0, t1 = gps[i, 0], gps[j, 0]
        m = (wheel[:, 0] >= t0) & (wheel[:, 0] <= t1)
        if not m.any():
            continue
        v, w = wheel[m, 1], wheel[m, 2]
        if np.min(np.abs(v)) < min_speed or np.max(np.abs(w)) > max_turn or np.ptp(np.sign(v)) > 0:
            continue
        de, dn = gps[j, 2] - gps[i, 2], gps[j, 3] - gps[i, 3]
        h = math.atan2(dn, de) + (math.pi if v.mean() < 0 else 0.0)
        out.append((0.5 * (t0 + t1), h))
    return np.array(out).reshape(-1, 2)


def heading_errors(gps, wheel, ekf):
    """EKF map yaw minus GPS course over ground, deg, at each COG sample."""
    cog = course_over_ground(gps, wheel)
    if not len(cog):
        return cog
    # unwrap EKF yaw before interpolating so a +-pi crossing doesn't average
    yaw = np.interp(cog[:, 0], ekf[:, 0], np.unwrap(ekf[:, 3]))
    return np.column_stack([cog[:, 0], np.degrees(wrap(yaw - cog[:, 1]))])


def distance_driven(wheel, t0, t1):
    m = (wheel[:, 0] >= t0) & (wheel[:, 0] <= t1)
    t, v = wheel[m, 0], np.abs(wheel[m, 1])
    return float(np.sum(0.5 * (v[1:] + v[:-1]) * np.diff(t))) if len(t) > 1 else 0.0


def convergence(gps, wheel, ekf, enter=10.0, tol=5.0):
    """Heading error at the first course fix after motion; time and distance
    (wheel odometry) until the error first gets inside `enter` deg; and how
    good it is from then on: median, p95 and the share of samples outside
    `tol`. (A "stays inside tol for the rest of the run" criterion was tried
    and rejected: one noisy 8 deg course sample 50 s later moves it by 15 m.)"""
    nan = float("nan")
    he = heading_errors(gps, wheel, ekf)
    t_move = motion_start(wheel)
    he = he[he[:, 0] > t_move]
    res = dict(first_err=nan, conv_time=nan, conv_dist=nan, later_median=nan,
               later_p95=nan, later_out=nan)
    if not len(he):
        return res
    res["first_err"] = float(he[0, 1])
    inside = np.where(np.abs(he[:, 1]) < enter)[0]
    if not len(inside):
        return res
    k = inside[0]
    res["conv_time"] = float(he[k, 0] - t_move)
    res["conv_dist"] = distance_driven(wheel, t_move, he[k, 0])
    later = np.abs(he[k:, 1])
    res["later_median"] = float(np.median(later))
    res["later_p95"] = float(np.percentile(later, 95))
    res["later_out"] = float(np.mean(later > tol))
    return res


def parked_drift(ekf, wheel):
    """EKF map-yaw drift while parked before the first motion, deg/min. Uses
    the stretch after the map EKF has a GPS fix (first 10 s skipped)."""
    t_move = motion_start(wheel)
    m = (ekf[:, 0] > ekf[0, 0] + 10.0) & (ekf[:, 0] < t_move - 1.0)
    if m.sum() < 10:
        return float("nan")
    t, y = ekf[m, 0], np.unwrap(ekf[m, 3])
    return float(np.degrees(np.polyfit(t, y, 1)[0]) * 60.0)


def gyro_wheel_turn_ratio(gyro, wheel, min_w=0.2):
    """Body yaw rate (gyro) over wheel-odometry yaw rate while turning:
    1.0 = the wheels' differential speed fully becomes rotation; < 1 =
    the body turns LESS than the wheels say (skid-steer scrubbing/slip).
    The gyro's own bias is removed from the parked stretch first."""
    t_move = motion_start(wheel)
    parked = gyro[:, 0] < t_move - 1.0
    bias = np.median(gyro[parked, 1]) if parked.sum() > 50 else 0.0
    m = np.abs(wheel[:, 2]) > min_w
    if m.sum() < 10:
        return float("nan")
    gz = np.interp(wheel[m, 0], gyro[:, 0], gyro[:, 1]) - bias
    return float(np.sum(gz * wheel[m, 2]) / np.sum(wheel[m, 2] ** 2))


def straight_chord_ratio(gps, wheel, min_len=5.0, min_speed=0.3):
    """GPS straight-line displacement / wheel-odometry distance over each
    straight leg (|v| > min_speed, no turning, >= min_len s), pooled:
    < 1 = the wheels report more distance than the ground moved (slip, or an
    effective wheel radius below nominal). Chords, not summed GPS steps:
    summing 1 Hz steps adds the receiver's noise to the length."""
    cond = (np.abs(wheel[:, 1]) > min_speed) & (np.abs(wheel[:, 2]) < 0.05)
    gl = wl = 0.0
    for a, b in segments(wheel, cond, min_len):
        g = gps[(gps[:, 0] >= a) & (gps[:, 0] <= b)]
        if len(g) < 2:
            continue
        gl += math.hypot(g[-1, 2] - g[0, 2], g[-1, 3] - g[0, 3])
        wl += distance_driven(wheel, g[0, 0], g[-1, 0])
    return gl / wl if wl > 0 else float("nan")


def fix_timeline(gps):
    """Seconds spent in each fix status, and the first time status changed
    after the first motion (caller passes motion time if needed)."""
    out = {}
    dt = np.diff(gps[:, 0], append=gps[-1, 0])
    for s in np.unique(gps[:, 1]).astype(int):
        out[s] = float(np.sum(dt[gps[:, 1] == s]))
    return out


def stops(wheel, min_len=2.0):
    """[(t_start, t_end)] of the parked stretches after the first motion."""
    t_move = motion_start(wheel)
    still = (np.abs(wheel[:, 1]) < 0.01) & (np.abs(wheel[:, 2]) < 0.01) & (wheel[:, 0] > t_move)
    return segments(wheel, still, min_len)


def stop_positions(gps, wheel):
    """Mean GPS position at the start pose (parked before motion) and at each
    later stop: the field notes' 'far end' and 'back on the tape'."""
    t_move = motion_start(wheel)
    m = (gps[:, 0] > t_move - 15.0) & (gps[:, 0] < t_move - 0.5)
    out = [("start", gps[m, 2].mean(), gps[m, 3].mean())]
    for a, b in stops(wheel):
        mm = (gps[:, 0] > a + 0.5) & (gps[:, 0] < b - 0.2)
        if mm.any():
            out.append(("stop@%.0fs" % (a - t_move), gps[mm, 2].mean(), gps[mm, 3].mean()))
    return out


def align_tracks(ref, other, t_ref0, t_oth0, t_len):
    """Rigidly align `other` (t,e,n) onto `ref` (t,e,n) from their motion
    starts (same start point, rotation by least squares over the run), and
    return (t_rel, ref_e, ref_n, oth_e, oth_n, err) at ref's sample times."""
    tr = ref[:, 0] - t_ref0
    m = (tr >= -2.0) & (tr <= t_len)
    tr = tr[m]
    re, rn = ref[m, 1], ref[m, 2]
    oe = np.interp(tr, other[:, 0] - t_oth0, other[:, 1])
    on = np.interp(tr, other[:, 0] - t_oth0, other[:, 2])
    k0 = np.argmin(np.abs(tr))
    re0, rn0, oe0, on0 = re - re[k0], rn - rn[k0], oe - oe[k0], on - on[k0]
    # best rotation of other onto ref (2D Procrustes, no translation, no scale)
    num = np.sum(oe0 * rn0 - on0 * re0)
    den = np.sum(oe0 * re0 + on0 * rn0)
    th = math.atan2(num, den)
    c, s = math.cos(th), math.sin(th)
    ae, an = c * oe0 - s * on0, s * oe0 + c * on0
    err = np.hypot(ae - re0, an - rn0)
    return dict(t=tr, ref_e=re0, ref_n=rn0, oth_e=ae, oth_n=an, err=err, rot_deg=math.degrees(th))
