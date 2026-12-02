#!/usr/bin/env python3
"""Step 2: fit JackalSkidSteer.mo's unknown drivetrain/soil knobs to field data.

    ./build_model.sh                                  # .mo -> C (Rumoca) -> library
    ~/agbot_venv/bin/python3 fit_model.py             # fit, validate, plot

Method
  * The recorded commands (after twist_mux's 0.5 s timeout, joystick time
    removed; see survey.py) are replayed through the Rumoca-compiled model.
  * Its encoder speed R*(wL+wR)/2 and yaw rate r are compared with the bag's
    /odometry/filtered v and w (whose yaw rate equals the gyro:
    check_yaw_sources.py).
  * scipy least_squares adjusts the knobs to minimize that difference on the
    TRAIN bag; the other bags are VALIDATION only, never seen by the fit.
  * A pure input delay (ROS transport + twist_mux + controller) is not in the
    model; it is fitted on a small grid outside the optimizer.
"""
import ctypes
import os
import sys

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from survey import load, runs  # noqa: E402

TRAIN = ["corn_1117_deploy_2026-11-17-12-41-20"]
VALID = ["corn_1117_deploy_2026-11-17-12-50-38", "transit1_1324"]
DT = 0.02          # data rate (odometry at 50 Hz)
SUBSTEPS = 10      # 2 ms RK4 steps inside each data sample
SETTLE = 1.0       # s skipped at the start of each stretch (unknown initial sideslip)
# (name, guessed value from JackalSkidSteer.mo, lower, upper)
KNOBS = [
    ("K_speed", 2.0, 0.2, 10.0),    # wheel speed-loop gain [N m/(rad/s)]
    ("tau_max", 4.0, 0.5, 20.0),    # peak torque per wheel [N m]
    ("J_wheel", 0.03, 0.01, 0.5),   # wheel + reflected motor inertia [kg m2]
    ("mu_long", 0.6, 0.2, 1.5),     # soil friction, rolling direction
    ("mu_lat", 0.5, 0.1, 1.5),      # soil friction, sideways scrub
    ("c_rr", 0.06, 0.0, 0.3),       # rolling resistance
]
DELAYS = [0.0, 0.02, 0.04, 0.08, 0.12]
# Soil friction is not identifiable from these bags: at 0.15 m/s with gentle
# turns, "slippery soil" and "weak speed loop" produce the same shortfall, and
# a free fit runs mu_long/mu_lat to their bounds (2026-12-02: 1.5 / 0.1).
# Default: hold them at dry-loam values and fit only the drivetrain.
# `fit_model.py --soil free` fits all six.
SOIL = {"mu_long", "mu_lat"}


class Model:
    def __init__(self):
        lib = ctypes.CDLL(os.path.join(HERE, "build", "libjackal_replay.so"))
        lib.JackalSkidSteer_y_slot.restype = ctypes.c_int
        lib.JackalSkidSteer_p_slot.restype = ctypes.c_int
        self.lib = lib
        self.ys = lambda n: lib.JackalSkidSteer_y_slot(n.encode())
        self.ps = lambda n: lib.JackalSkidSteer_p_slot(n.encode())
        self.default_p = np.array(list((ctypes.c_double * 30).in_dll(lib, "JackalSkidSteer_default_p")))
        self.ny = 40
        P = ctypes.POINTER(ctypes.c_double)
        lib.replay.argtypes = [P, ctypes.c_int, ctypes.c_int, ctypes.c_double, P, P, P,
                               ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                               ctypes.c_double, P, P]
        lib.JackalSkidSteer_init_params.argtypes = [P]
        self.R = self.default_p[self.ps("R")]
        self.B = self.default_p[self.ps("B")]

    def params(self, knobs):
        p = self.default_p.copy()
        p[self.ps("v_max")] = 1.0      # feed /cmd_vel directly: throttle = v [m/s]
        p[self.ps("w_max")] = 1.0      #                         turn = w [rad/s]
        p[self.ps("tau_cmd")] = 0.01   # the real robot has no stick smoothing
        for (name, *_), val in zip(KNOBS, knobs):
            p[self.ps(name)] = val
        self.lib.JackalSkidSteer_init_params(p.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
        return p

    def replay(self, p, u_v, u_w, v0, w0):
        """Return model (v, w) for one stretch, starting at the measured motion."""
        n = len(u_v)
        y = np.zeros(self.ny)
        sm = self.default_p[self.ps("sep_mult")]
        y[self.ys("vx")], y[self.ys("r")] = v0, w0
        y[self.ys("wL")] = (v0 - w0 * sm * self.B / 2) / self.R
        y[self.ys("wR")] = (v0 + w0 * sm * self.B / 2) / self.R
        y[self.ys("v_cmd")], y[self.ys("w_cmd")] = u_v[0], u_w[0]
        v_out, w_out = np.zeros(n), np.zeros(n)
        P = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
        pc = p.copy()
        uv, uw = np.ascontiguousarray(u_v, float), np.ascontiguousarray(u_w, float)
        rc = self.lib.replay(P(pc), n, SUBSTEPS, DT, P(uv), P(uw), P(y),
                             self.ps("throttle"), self.ps("turn"), self.ys("wL"), self.ys("wR"),
                             self.ys("r"), self.R, P(v_out), P(w_out))
        if rc != 0 or not np.all(np.isfinite(v_out)) or not np.all(np.isfinite(w_out)):
            return None
        return v_out, w_out


def stretches(d, min_len=8.0):
    """Usable stretches around motion: joystick not held, padded 2 s around
    commanded motion, at least min_len seconds."""
    moving = (np.abs(d["eff_v"]) > 0.02) | (np.abs(d["eff_w"]) > 0.05)
    pad = int(2.0 / DT)
    near = np.convolve(moving.astype(int), np.ones(2 * pad + 1), "same") > 0
    out = []
    for a, b in runs(near & d["usable"]):
        if (b - a) * DT >= min_len:
            out.append((a, b))
    return out


def make_set(names):
    sets = []
    for n in names:
        d = load(os.path.join(HERE, "data", n + ".csv"))
        sets.append((d, stretches(d)))
    return sets


def simulate_set(model, p, delay, sets):
    """Concatenated (model_v, model_w, data_v, data_w, weight-mask) over all stretches."""
    k = int(round(delay / DT))
    mv, mw, dv, dw = [], [], [], []
    for d, sts in sets:
        for a, b in sts:
            a0 = max(0, a - k)
            u_v = d["eff_v"][a0:b - k] if k else d["eff_v"][a:b]
            u_w = d["eff_w"][a0:b - k] if k else d["eff_w"][a:b]
            if len(u_v) < b - a:  # pad the start if the delay reaches before the bag
                u_v = np.concatenate([np.full(b - a - len(u_v), u_v[0]), u_v])
                u_w = np.concatenate([np.full(b - a - len(u_w), u_w[0]), u_w])
            r = model.replay(p, u_v, u_w, d["v"][a], d["w"][a])
            if r is None:
                return None
            s = int(SETTLE / DT)
            mv.append(r[0][s:]); mw.append(r[1][s:]); dv.append(d["v"][a + s:b]); dw.append(d["w"][a + s:b])
    return [np.concatenate(x) for x in (mv, mw, dv, dw)]


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def main():
    global KNOBS
    soil_free = "--soil" in sys.argv and sys.argv[sys.argv.index("--soil") + 1] == "free"
    fixed = {} if soil_free else {k[0]: k[1] for k in KNOBS if k[0] in SOIL}
    print("soil friction:", "FITTED" if soil_free else f"held at {fixed}")
    model = Model()
    for name, val in fixed.items():
        model.default_p[model.ps(name)] = val
    KNOBS = [k for k in KNOBS if k[0] not in fixed]
    train, valid = make_set(TRAIN), make_set(VALID)
    n_tr = sum(b - a for _, s in train for a, b in s) * DT
    n_va = sum(b - a for _, s in valid for a, b in s) * DT
    print(f"train: {n_tr:.0f} s in {sum(len(s) for _, s in train)} stretches | "
          f"validation: {n_va:.0f} s in {sum(len(s) for _, s in valid)} stretches")
    # normalize the two signals so speed and yaw rate count equally
    tv = simulate_set(model, model.params([k[1] for k in KNOBS]), 0.1, train)
    sv, sw = np.std(tv[2]), np.std(tv[3])

    def residual(x, delay, sets):
        out = simulate_set(model, model.params(x), delay, sets)
        if out is None:
            return np.full(2 * 200000, 10.0)[: residual.n]
        mv, mw, dv, dw = out
        res = np.concatenate([(mv - dv) / sv, (mw - dw) / sw])
        residual.n = len(res)
        return res
    residual.n = 2 * int(n_tr / DT)

    guess = np.array([k[1] for k in KNOBS])
    lo, hi = np.array([k[2] for k in KNOBS]), np.array([k[3] for k in KNOBS])
    best = None
    for delay in DELAYS:
        r = least_squares(residual, guess, bounds=(lo, hi), args=(delay, train),
                          x_scale=guess, diff_step=1e-3, max_nfev=120)
        cost = rms(r.fun)
        print(f"  delay {delay:.2f} s -> normalized rms {cost:.4f}  "
              + "  ".join(f"{k[0]}={v:.3g}" for k, v in zip(KNOBS, r.x)))
        if best is None or cost < best[0]:
            best = (cost, delay, r.x)
    _, delay, xfit = best

    print("\nFITTED vs GUESSED")
    for (name, g, *_), v in zip(KNOBS, xfit):
        print(f"  {name:8s} guessed {g:7.3f}   fitted {v:7.3f}")
    print(f"  delay    (not in the guessed model)  fitted {delay:.2f} s")

    print("\nERROR (rms), guessed vs fitted model")
    results = {}
    for label, sets in [("TRAIN", train), ("VALIDATION (never seen by the fit)", valid)]:
        for tag, x, dl in [("guessed", guess, 0.0), ("fitted", xfit, delay)]:
            mv, mw, dv, dw = simulate_set(model, model.params(x), dl, sets)
            results[(label, tag)] = (mv, mw, dv, dw)
            print(f"  {label:36s} {tag:8s}: speed {rms(mv - dv):.4f} m/s   yaw rate {rms(mw - dw):.4f} rad/s")

    print("\nSPIN IN PLACE at 0.5 rad/s commanded (steady state)")
    n = int(6 / DT)
    for tag, x in [("guessed", guess), ("fitted", xfit)]:
        _, w = model.replay(model.params(x), np.zeros(n), np.full(n, 0.5), 0.0, 0.0)
        print(f"  {tag:8s}: {w[-1] / 0.5 * 100:.0f} % of command (field measurement: 64 %)")
    plot(model, guess, xfit, delay, valid)
    tag = "soil_free" if soil_free else "soil_fixed"
    os.replace(os.path.join(HERE, "fit_result.png"), os.path.join(HERE, f"fit_result_{tag}.png"))
    print(f"plot: fit/fit_result_{tag}.png")
    np.savetxt(os.path.join(HERE, f"fitted_params_{tag}.txt"), np.r_[xfit, delay][None],
               header=" ".join([k[0] for k in KNOBS] + ["delay"]), fmt="%.5g")


def plot(model, guess, xfit, delay, valid):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d, sts = valid[0]
    # the validation stretch with the most turning
    a, b = max(sts, key=lambda ab: np.sum(np.abs(d["eff_w"][ab[0]:ab[1]]) > 0.2))
    b = min(b, a + int(60 / DT))
    t = d["t"][a:b]
    curves = {}
    for tag, x, dl in [("guessed", guess, 0.0), ("fitted", xfit, delay)]:
        k = int(round(dl / DT))
        u_v = np.r_[np.full(k, d["eff_v"][a]), d["eff_v"][a:b - k]] if k else d["eff_v"][a:b]
        u_w = np.r_[np.full(k, d["eff_w"][a]), d["eff_w"][a:b - k]] if k else d["eff_w"][a:b]
        curves[tag] = model.replay(model.params(x), u_v, u_w, d["v"][a], d["w"][a])
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    for i, (sig, cmd, unit, lab) in enumerate([("v", "eff_v", "m/s", "forward speed"), ("w", "eff_w", "rad/s", "yaw rate")]):
        ax[i].plot(t, d[cmd][a:b], color="#bbbbbb", lw=1.0, label="commanded")
        ax[i].plot(t, d[sig][a:b], color="#111111", lw=1.6, label="real robot")
        ax[i].plot(t, curves["guessed"][i], color="#d0453b", lw=1.2, label="model, guessed knobs")
        ax[i].plot(t, curves["fitted"][i], color="#2e9e4f", lw=1.4, label="model, fitted knobs")
        ax[i].set_ylabel(f"{lab} [{unit}]")
        ax[i].grid(alpha=0.25)
        ax[i].legend(loc="upper right", fontsize=8, frameon=False, ncol=2)
    ax[1].set_xlabel("time in bag [s]")
    fig.suptitle(f"Validation bag {d['name']} (not used for fitting): real Jackal vs Rumoca model", fontsize=11)
    fig.tight_layout()
    out = os.path.join(HERE, "fit_result.png")
    fig.savefig(out, dpi=130)
    print(f"\nplot: {out}")


if __name__ == "__main__":
    main()
