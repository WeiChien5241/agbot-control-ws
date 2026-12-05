#!/usr/bin/env python3
"""Sim-vs-field scorecard: the same metrics from a field bag and from its
Rumoca replay (run_replay.sh), side by side, plus a plot.

    source /opt/ros/noetic/setup.bash
    ~/agbot_venv/bin/python3 scorecard/scorecard.py \
        [--field ../stage5_rtk_1553.bag] [--sim scorecard/data/sim_stage5_seed1.bag ...]

Several --sim bags (different seeds) are reported as min..max. Writes
scorecard/<name>.md and scorecard/<name>.png.
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "agbot_gps_nav", "src"))
import metrics as M  # noqa: E402
from agbot_gps_nav.geo import latlon_to_enu  # noqa: E402

TOPICS = ["/gps/fix", "/imu/data", "/jackal_velocity_controller/odom",
          "/odometry/filtered/global", "/rumoca/ground_truth"]


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


def read(path):
    raw = {k: [] for k in TOPICS}
    datum = None
    with rosbag.Bag(path) as bag:
        for top, m, _ in bag.read_messages(topics=TOPICS):
            t = m.header.stamp.to_sec()
            if top == "/gps/fix":
                if m.status.status < 0:
                    continue
                if datum is None:
                    datum = [m.latitude, m.longitude]
                e, n = latlon_to_enu(m.latitude, m.longitude, datum)
                raw[top].append((t, m.status.status, e, n))
            elif top == "/imu/data":
                raw[top].append((t, m.angular_velocity.z))
            elif top == "/jackal_velocity_controller/odom":
                raw[top].append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
            else:
                p = m.pose.pose
                raw[top].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
    d = {k: np.array(v) for k, v in raw.items()}
    return dict(gps=d["/gps/fix"], gyro=d["/imu/data"], wheel=d["/jackal_velocity_controller/odom"],
                ekf=d["/odometry/filtered/global"], truth=d["/rumoca/ground_truth"])


def gyro_heading(r, t_move):
    """Body heading from the bias-corrected gyro, zero at the first motion."""
    g = r["gyro"]
    parked = g[:, 0] < t_move - 1.0
    bias = np.median(g[parked, 1]) if parked.sum() > 50 else 0.0
    yaw = np.concatenate([[0.0], np.cumsum(0.5 * (g[1:, 1] + g[:-1, 1] - 2 * bias) * np.diff(g[:, 0]))])
    return np.column_stack([g[:, 0], yaw - np.interp(t_move, g[:, 0], yaw)])


def score(r):
    t_move = M.motion_start(r["wheel"])
    out = {"t_move": t_move}
    out.update(M.convergence(r["gps"], r["wheel"], r["ekf"]))
    out["drift"] = M.parked_drift(r["ekf"], r["wheel"])
    out["turn_ratio"] = M.gyro_wheel_turn_ratio(r["gyro"], r["wheel"])
    out["dist_ratio"] = M.straight_chord_ratio(r["gps"], r["wheel"])
    out["fix"] = M.fix_timeline(r["gps"][r["gps"][:, 0] >= t_move])
    out["driven"] = M.distance_driven(r["wheel"], t_move, r["wheel"][-1, 0])
    stops = M.stop_positions(r["gps"], r["wheel"])
    s0 = stops[0]
    out["stops"] = [(name, math.hypot(e - s0[1], n - s0[2])) for name, e, n in stops[1:]]
    return out


def fmt(x, f="%.2f"):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f % x


def rng(vals, f="%.2f"):
    vals = [v for v in vals if v == v]
    if not vals:
        return "-"
    lo, hi = min(vals), max(vals)
    return f % lo if len(vals) == 1 or abs(hi - lo) < 1e-9 else (f % lo) + " .. " + (f % hi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", default=os.path.join(HERE, "..", "..", "stage5_rtk_1553.bag"))
    ap.add_argument("--sim", nargs="+", default=[os.path.join(HERE, "data", "sim_stage5_seed1.bag")])
    ap.add_argument("--name", default="stage5")
    a = ap.parse_args()

    field = read(a.field)
    sims = [read(p) for p in a.sim]
    fs = score(field)
    ss = [score(s) for s in sims]

    # Path and heading, sim vs field, over the whole drive.
    f_move, t_len = fs["t_move"], field["wheel"][-1, 0] - fs["t_move"]
    f_head = gyro_heading(field, f_move)
    paths, head_err, returns = [], [], []
    for s, sc in zip(sims, ss):
        tr = s["truth"]
        # truth is base_link; the field GPS is the antenna. Compare antenna to antenna.
        ae = tr[:, 1] + (-0.18) * np.cos(tr[:, 3]) - 0.126 * np.sin(tr[:, 3])
        an = tr[:, 2] + (-0.18) * np.sin(tr[:, 3]) + 0.126 * np.cos(tr[:, 3])
        truth_ant = np.column_stack([tr[:, 0], ae, an])
        p = M.align_tracks(field["gps"][:, [0, 2, 3]], truth_ant, f_move, sc["t_move"], t_len)
        paths.append(p)
        yt = np.unwrap(tr[:, 3])
        yt = yt - np.interp(sc["t_move"], tr[:, 0], yt)
        tt = f_head[:, 0] - f_move
        m = (tt > 0) & (tt < t_len)
        dy = np.interp(tt[m], tr[:, 0] - sc["t_move"], yt) - f_head[m, 1]
        head_err.append(np.degrees(np.abs(dy)))
        # sim-only: where it truly ended vs where it truly started
        t0 = tr[np.argmin(np.abs(tr[:, 0] - (sc["t_move"] - 2.0)))]
        returns.append(math.hypot(tr[-1, 1] - t0[1], tr[-1, 2] - t0[2]))

    rows = [
        ("**Drive reproduction** (same wheel motion)", None, None, ""),
        ("distance driven, wheel odometry (m)", fmt(fs["driven"], "%.1f"), rng([s["driven"] for s in ss], "%.1f"),
         "replay check: should match"),
    ]
    for i, (name, d) in enumerate(fs["stops"]):
        simv = [s["stops"][i][1] for s in ss if len(s["stops"]) > i]
        rows.append(("GPS distance from start at %s (m)" % name, fmt(d, "%.2f"), rng(simv), ""))
    rows += [
        ("path difference vs field GPS, RMS / max (m)", "", "%s / %s" % (
            rng([float(np.sqrt(np.mean(p["err"] ** 2))) for p in paths]),
            rng([float(np.max(p["err"])) for p in paths])), "sim TRUE antenna vs field GPS (float ±0.2-0.4 m for most of it)"),
        ("heading difference vs field gyro, median / max (deg)", "", "%s / %s" % (
            rng([float(np.median(h)) for h in head_err], "%.1f"), rng([float(np.max(h)) for h in head_err], "%.1f")),
         "sim TRUE yaw vs field bias-corrected gyro"),
        ("gyro / wheel yaw rate while turning", fmt(fs["turn_ratio"]), rng([s["turn_ratio"] for s in ss]),
         "1.0 = no turn slip"),
        ("GPS distance / wheel distance on straights", fmt(fs["dist_ratio"]), rng([s["dist_ratio"] for s in ss]),
         "< 1.0 = wheels over-report the ground covered"),
        ("**Localization** (stock EKF + navsat + ekf_map, unchanged)", None, None, ""),
        ("map-yaw drift while parked (deg/min)", fmt(fs["drift"], "%.1f"), rng([s["drift"] for s in ss], "%.1f"), ""),
        ("heading error at first course fix (deg)", fmt(fs["first_err"], "%.0f"),
         rng([s["first_err"] for s in ss], "%.0f"), "set by spawn_yaw"),
        ("driving until heading first within 10 deg (m)", fmt(fs["conv_dist"], "%.1f"),
         rng([s["conv_dist"] for s in ss], "%.1f"), ""),
        ("... (s)", fmt(fs["conv_time"], "%.1f"), rng([s["conv_time"] for s in ss], "%.1f"), ""),
        ("heading error afterwards, median / p95 (deg)", "%s / %s" % (fmt(fs["later_median"], "%.1f"), fmt(fs["later_p95"], "%.1f")),
         "%s / %s" % (rng([s["later_median"] for s in ss], "%.1f"), rng([s["later_p95"] for s in ss], "%.1f")),
         "EKF map yaw vs GPS course on straights"),
        ("... share of samples outside 5 deg", fmt(fs["later_out"] * 100, "%.0f%%"),
         rng([s["later_out"] * 100 for s in ss], "%.0f%%"), ""),
        ("**GPS**", None, None, ""),
        ("time in RTK float / fixed after first motion (s)", "%.0f / %.0f" % (fs["fix"].get(1, 0), fs["fix"].get(2, 0)),
         "; ".join("%.0f / %.0f" % (s["fix"].get(1, 0), s["fix"].get(2, 0)) for s in ss), "sim gps_mode:=field"),
        ("sim TRUE end position vs true start (m)", "", rng(returns), "sim only"),
    ]
    lines = ["| Metric | Field | Sim (%d run%s) | Note |" % (len(ss), "s" if len(ss) > 1 else ""),
             "|---|---|---|---|"]
    for name, f, s, note in rows:
        lines.append("| %s | | | |" % name if f is None else "| %s | %s | %s | %s |" % (name, f, s, note))
    table = "\n".join(lines)
    print(table)
    with open(os.path.join(HERE, a.name + ".md"), "w") as fh:
        fh.write("Field: `%s`\n\nSim: %s\n\n%s\n" % (os.path.basename(a.field),
                 ", ".join("`%s`" % os.path.basename(p) for p in a.sim), table))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(17, 5.5))
    p = paths[0]
    ax[0].plot(p["ref_e"], p["ref_n"], "k-", lw=2, label="field GPS")
    ax[0].plot(p["oth_e"], p["oth_n"], "-", color="tab:green", lw=1.5, label="sim true antenna")
    ax[0].set_aspect("equal")
    ax[0].set_xlabel("east (m)")
    ax[0].set_ylabel("north (m)")
    ax[0].set_title("Path, from the first motion (sim rotated onto field)")
    ax[0].legend()
    he_f = M.heading_errors(field["gps"], field["wheel"], field["ekf"])
    ax[1].plot(he_f[:, 0] - fs["t_move"], he_f[:, 1], "ko-", ms=3, label="field")
    for s, sc in zip(sims, ss):
        he = M.heading_errors(s["gps"], s["wheel"], s["ekf"])
        ax[1].plot(he[:, 0] - sc["t_move"], he[:, 1], "o-", ms=3, alpha=0.8, label="sim")
    ax[1].axhspan(-5, 5, color="0.9")
    ax[1].set_ylim(-30, 30)
    ax[1].set_xlabel("s since first motion")
    ax[1].set_ylabel("EKF map yaw − GPS course (deg)")
    ax[1].set_title("Heading estimate vs GPS course (clipped ±30°)")
    ax[1].legend()
    ax[2].plot(p["t"], p["err"], color="tab:green")
    ax[2].set_xlabel("s since first motion")
    ax[2].set_ylabel("m")
    ax[2].set_title("Sim true antenna − field GPS")
    for axis in ax:
        axis.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, a.name + ".png"), dpi=110)
    print("wrote", os.path.join(HERE, a.name + ".md"), os.path.join(HERE, a.name + ".png"))


if __name__ == "__main__":
    main()
