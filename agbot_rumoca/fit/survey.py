#!/usr/bin/env python3
"""Step 1b: how much usable data is in the extracted bags, and what does it
already say about the real Jackal, before any model fitting?

    ~/agbot_venv/bin/python3 survey.py data/*.csv      # prints a report, writes survey.png

Usable = joystick deadman NOT held (otherwise the robot followed the joystick,
whose command is not recorded). The command the wheels actually got is the
latest /cmd_vel if it is < 0.5 s old, else 0: that is twist_mux's timeout
(jackal_control/config/twist_mux.yaml), so stale rows are genuine "stop" data.
"""
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MUX_TIMEOUT = 0.5


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    d = {k: np.array([float(r[k]) for r in rows]) for k in
         ["t", "cmd_v", "cmd_w", "cmd_age", "teleop", "v", "vy", "w", "x", "y", "yaw"]}
    d["src"] = np.array([r["cmd_src"] for r in rows])
    fresh = d["cmd_age"] < MUX_TIMEOUT
    d["eff_v"] = np.where(fresh, d["cmd_v"], 0.0)
    d["eff_w"] = np.where(fresh, d["cmd_w"], 0.0)
    d["usable"] = d["teleop"] < 0.5
    d["name"] = os.path.splitext(os.path.basename(path))[0]
    return d


def runs(mask):
    """(start, end) index pairs of consecutive True."""
    edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    return list(zip(np.where(edges == 1)[0], np.where(edges == -1)[0]))


def first_order_fit(t, u, y, delays, taus):
    """Best pure delay + time constant for y' = (g*u(t-d) - y)/tau (grid search)."""
    best = (np.inf, None)
    dt = np.median(np.diff(t))
    for d in delays:
        k = int(round(d / dt))
        ud = np.concatenate([np.full(k, u[0]), u[:len(u) - k]]) if k else u
        for tau in taus:
            a = dt / tau
            ym = np.empty_like(y)
            ym[0] = y[0]
            for i in range(1, len(y)):
                ym[i] = ym[i - 1] + a * (ud[i - 1] - ym[i - 1])
            g = float(np.dot(ym, y) / max(np.dot(ym, ym), 1e-9))  # best steady-state gain
            err = float(np.sqrt(np.mean((g * ym - y) ** 2)))
            if err < best[0]:
                best = (err, (d, tau, g))
    return best


def main(paths):
    data = [load(p) for p in paths]
    print("=" * 78)
    tot = {"all": 0, "usable": 0, "moving": 0, "straight": 0, "spin": 0, "arc": 0}
    v_ratio, w_ratio_spin, w_ratio_arc = [], [], []
    for d in data:
        dt = np.median(np.diff(d["t"]))
        u = d["usable"]
        moving = u & ((np.abs(d["eff_v"]) > 0.02) | (np.abs(d["eff_w"]) > 0.05))
        straight = moving & (np.abs(d["eff_w"]) < 0.05) & (np.abs(d["eff_v"]) > 0.1)
        spin = moving & (np.abs(d["eff_v"]) < 0.03) & (np.abs(d["eff_w"]) > 0.15)
        arc = moving & ~straight & ~spin
        secs = lambda m: float(m.sum() * dt)
        print(f"{d['name']}: {d['t'][-1]:.0f} s recorded, joystick held {secs(~u):.0f} s, "
              f"usable {secs(u):.0f} s (moving {secs(moving):.0f} s: straight {secs(straight):.0f}, "
              f"spin-in-place {secs(spin):.0f}, arcs {secs(arc):.0f})")
        srcs = {}
        for s in set(d["src"][moving]):
            srcs[s or "(none)"] = secs(moving & (d["src"] == s))
        print("    moving time by commander:", ", ".join(f"{k} {v:.0f} s" for k, v in sorted(srcs.items(), key=lambda x: -x[1])))
        for k, m in [("all", np.ones_like(u)), ("usable", u), ("moving", moving),
                     ("straight", straight), ("spin", spin), ("arc", arc)]:
            tot[k] += secs(m)
        # steady-state ratios: skip the first 1.0 s of each constant-command run
        for a, b in runs(straight):
            k = a + int(1.0 / dt)
            if b - k > 10:
                v_ratio.append(np.median(d["v"][k:b] / d["eff_v"][k:b]))
        for a, b in runs(spin):
            k = a + int(1.0 / dt)
            if b - k > 10:
                w_ratio_spin.append(np.median(d["w"][k:b] / d["eff_w"][k:b]))
        for a, b in runs(arc & (np.abs(d["eff_w"]) > 0.1)):
            k = a + int(1.0 / dt)
            if b - k > 10:
                w_ratio_arc.append(np.median(d["w"][k:b] / d["eff_w"][k:b]))
    print("-" * 78)
    print(f"TOTAL: {tot['all']:.0f} s recorded, {tot['usable']:.0f} s usable, {tot['moving']:.0f} s moving "
          f"(straight {tot['straight']:.0f}, spin {tot['spin']:.0f}, arcs {tot['arc']:.0f})")

    def summ(name, xs):
        xs = np.array(xs)
        if len(xs) == 0:
            print(f"  {name}: no steady segments")
            return
        print(f"  {name}: median {np.median(xs):.3f}  (IQR {np.percentile(xs, 25):.3f}-{np.percentile(xs, 75):.3f}, {len(xs)} segments)")
    print("\nSTEADY-STATE RATIOS (actual / commanded, after 1 s settling):")
    summ("forward speed, straight driving", v_ratio)
    summ("yaw rate, spin in place      ", w_ratio_spin)
    summ("yaw rate, arcs (|w|>0.1)     ", w_ratio_arc)

    # Response speed: fit delay + first-order lag on the longest usable stretch of each bag.
    print("\nRESPONSE (pure delay + first-order lag, fitted per bag on usable stretches):")
    fits = {}
    for d in data:
        best_run = max(runs(d["usable"]), key=lambda ab: ab[1] - ab[0])
        a, b = best_run
        a, b = a, min(b, a + 6000)  # cap at 2 min for speed
        sl = slice(a, b)
        for sig, cmd, label in [("v", "eff_v", "forward speed"), ("w", "eff_w", "yaw rate")]:
            err, (dly, tau, g) = first_order_fit(d["t"][sl], d[cmd][sl], d[sig][sl],
                                                 delays=np.arange(0, 0.42, 0.02), taus=np.arange(0.04, 1.0, 0.02))
            fits[(d["name"], sig)] = (d, sl, cmd, dly, tau, g)
            print(f"  {d['name'][:32]:32s} {label:13s}: delay {dly:.2f} s, time constant {tau:.2f} s, "
                  f"gain {g:.2f}, rms error {err:.3f}  ({(b - a) * 0.02:.0f} s window)")
    plot(data, fits)


def plot(data, fits):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = max(data, key=lambda x: x["usable"].sum())
    # a 40 s window with both straight driving and turning, if possible
    dt = 0.02
    score = np.convolve((np.abs(d["eff_w"]) > 0.15) & d["usable"], np.ones(2000), "same") * \
        np.convolve((np.abs(d["eff_v"]) > 0.1) & d["usable"], np.ones(2000), "same")
    c = int(np.argmax(score))
    sl = slice(max(0, c - 1000), c + 1000)
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    t = d["t"][sl]
    for k, (sig, cmd, unit, label) in enumerate([("v", "eff_v", "m/s", "forward speed"), ("w", "eff_w", "rad/s", "yaw rate")]):
        ax[k].plot(t, d[cmd][sl], color="#e07b39", lw=1.6, label=f"commanded (/cmd_vel, after twist_mux timeout)")
        ax[k].plot(t, d[sig][sl], color="#1f1f1f", lw=1.2, label=f"actual (/odometry/filtered)")
        tele = d["teleop"][sl] > 0.5
        if tele.any():
            ax[k].fill_between(t, *ax[k].get_ylim(), where=tele, color="#c33", alpha=0.12, label="joystick held (excluded)")
        ax[k].set_ylabel(f"{label} [{unit}]")
        ax[k].grid(alpha=0.25)
        ax[k].legend(loc="upper right", fontsize=8, frameon=False)
    ax[1].set_xlabel("time in bag [s]")
    fig.suptitle(f"Real Jackal, corn field Nov 17 ({d['name']}): what it was told vs what it did", fontsize=11)
    fig.tight_layout()
    out = os.path.join(HERE, "survey.png")
    fig.savefig(out, dpi=130)
    print(f"\nplot: {out}")


if __name__ == "__main__":
    main(sys.argv[1:] or sorted(os.path.join(HERE, "data", f) for f in os.listdir(os.path.join(HERE, "data"))))
