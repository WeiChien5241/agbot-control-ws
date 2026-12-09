"""Compare two GNSS recordings (e.g. antenna without / with a base plate).

rospy-free core. Inputs are an NMEA log from the Reach (GGA + GST, and GSV if
enabled -- GSV is the only source of C/N0 by elevation) or a rosbag holding
`/gps/fix`. Everything is reduced to `Epoch`s, then to per-block `Stats`.

Design rules (they come from the field plan, not from taste):
  * Accuracy is computed on RTK-FIXED epochs only, and availability is reported
    separately -- fix-only scatter looks great while availability is poor.
  * Each static recording is split into two halves. The half-vs-half spread is
    the noise floor: a plate effect counts only if it beats that.
  * 1 Hz epochs are autocorrelated, so the CEP95 confidence interval is a
    MOVING-BLOCK bootstrap, not a per-epoch one.
  * Status mapping matches reach_ros_node: NavSatFix 2=fix, 1=float, 0=single,
    -1=none; NMEA GGA quality 4=fix, 5/2=float, 1=single.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from agbot_gps_nav.geo import latlon_to_enu

FIX, FLOAT, SINGLE, NONE = "fix", "float", "single", "none"
GAP_S = 3.0   # a silence longer than this is a dead link, not a bad fix
ELEV_BANDS = (("<30", 0.0, 30.0), ("30-60", 30.0, 60.0), (">60", 60.0, 91.0))

_GGA_STATUS = {4: FIX, 5: FLOAT, 2: FLOAT, 1: SINGLE, 0: NONE}
_FIX_STATUS = {2: FIX, 1: FLOAT, 0: SINGLE, -1: NONE}


@dataclass
class Epoch:
    t: float                      # seconds (UTC time of day for NMEA, stamp for bags)
    lat: float
    lon: float
    status: str
    sigma: float = float("nan")   # receiver-reported horizontal sigma, m
    snr: list = field(default_factory=list)   # [(elevation_deg, cn0_dbhz), ...]


# --------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------

def _nmea_ok(line):
    """True if the NMEA checksum is absent or matches."""
    line = line.strip()
    if not line.startswith("$"):
        return False
    if "*" not in line:
        return True
    body, _, cs = line[1:].partition("*")
    try:
        want = int(cs[:2], 16)
    except ValueError:
        return False
    got = 0
    for ch in body:
        got ^= ord(ch)
    return got == want


def _hms(s):
    return int(s[0:2]) * 3600 + int(s[2:4]) * 60 + float(s[4:])


def _deg(dm, hemi):
    d = int(float(dm) // 100)
    v = d + (float(dm) - d * 100) / 60.0
    return -v if hemi in ("S", "W") else v


def parse_nmea(lines):
    """Epochs from NMEA text. One epoch per GGA; GST/GSV attach by timestamp."""
    epochs, by_t = [], {}
    gst_sigma = {}
    for raw in lines:
        if not _nmea_ok(raw):
            continue
        f = raw.strip()[1:].split("*")[0].split(",")
        kind = f[0][-3:]
        try:
            if kind == "GGA" and len(f) > 6 and f[2] and f[4]:
                st = _GGA_STATUS.get(int(f[6] or 0), NONE)
                e = Epoch(_hms(f[1]), _deg(f[2], f[3]), _deg(f[4], f[5]), st)
                epochs.append(e)
                by_t[round(e.t, 2)] = e
            elif kind == "GST" and len(f) > 7 and f[6] and f[7]:
                gst_sigma[round(_hms(f[1]), 2)] = math.hypot(float(f[6]), float(f[7]))
            elif kind == "GSV":
                # GSV has no timestamp: it belongs to the most recent GGA.
                if epochs:
                    ep = epochs[-1]
                    for i in range(4, len(f) - 3, 4):
                        el, snr = f[i + 1], f[i + 3]
                        if el and snr:
                            ep.snr.append((float(el), float(snr)))
        except (ValueError, IndexError):
            continue
    for t, s in gst_sigma.items():
        if t in by_t:
            by_t[t].sigma = s
    return epochs


def load_nmea(path):
    with open(path, errors="replace") as fh:
        return parse_nmea(fh)


def load_bag(path, topic="/gps/fix"):
    import rosbag  # ROS1 only; imported lazily so the core stays testable
    out = []
    with rosbag.Bag(path) as bag:
        for _, m, t in bag.read_messages(topics=[topic]):
            st = _FIX_STATUS.get(int(m.status.status), NONE)
            stamp = m.header.stamp.to_sec() or t.to_sec()
            cov = m.position_covariance
            sig = math.sqrt(max(cov[0], 0) + max(cov[4], 0)) if cov[0] > 0 else float("nan")
            out.append(Epoch(stamp, m.latitude, m.longitude, st, sig))
    return out


def load(path, topic="/gps/fix"):
    return load_bag(path, topic) if path.endswith(".bag") else load_nmea(path)


def trim(epochs, start=0.0, end=0.0):
    """Drop `start` s from the front and `end` s from the back (handling time)."""
    if not epochs:
        return epochs
    t0, t1 = epochs[0].t + start, epochs[-1].t - end
    return [e for e in epochs if t0 <= e.t <= t1]


def split_halves(epochs):
    if len(epochs) < 2:
        return epochs, []
    mid = 0.5 * (epochs[0].t + epochs[-1].t)
    return [e for e in epochs if e.t < mid], [e for e in epochs if e.t >= mid]


# --------------------------------------------------------------------------
# Statistics
# --------------------------------------------------------------------------

@dataclass
class Stats:
    n: int = 0
    duration_s: float = 0.0
    pct_fix: float = float("nan")
    pct_float: float = float("nan")
    pct_single: float = float("nan")
    pct_none: float = float("nan")
    drops: int = 0                 # fix -> anything-else transitions
    single_events: int = 0         # entries into SINGLE (corrections-link signature)
    longest_outage_s: float = 0.0  # longest run of non-fix epochs
    gaps: int = 0                  # silences > GAP_S between epochs (link loss, NOT a status)
    gap_total_s: float = 0.0
    n_fix: int = 0
    std_e: float = float("nan")
    std_n: float = float("nan")
    cep50: float = float("nan")
    cep95: float = float("nan")
    cep95_ci: tuple = (float("nan"), float("nan"))
    step_rms: float = float("nan")
    sigma_med: float = float("nan")
    cn0: dict = field(default_factory=dict)       # band -> (mean dB-Hz, n samples)
    mean_en: tuple = (float("nan"), float("nan"))


def _enu(epochs, datum):
    return np.array([latlon_to_enu(e.lat, e.lon, datum) for e in epochs]).reshape(-1, 2)


def block_bootstrap_cep95(xy, block=30, reps=400, seed=0):
    """95 % CI of CEP95 via a moving-block bootstrap (autocorrelation-aware)."""
    n = len(xy)
    if n < 2 * block:
        return (float("nan"), float("nan"))
    rng = np.random.default_rng(seed)
    n_blocks = int(math.ceil(n / block))
    vals = []
    for _ in range(reps):
        starts = rng.integers(0, n - block + 1, n_blocks)
        s = np.concatenate([xy[i:i + block] for i in starts])[:n]
        r = np.hypot(*(s - s.mean(axis=0)).T)
        vals.append(np.percentile(r, 95))
    return float(np.percentile(vals, 2.5)), float(np.percentile(vals, 97.5))


def compute_stats(epochs, datum, bootstrap=True):
    s = Stats(n=len(epochs))
    if not epochs:
        return s
    s.duration_s = epochs[-1].t - epochs[0].t
    for key, name in (("pct_fix", FIX), ("pct_float", FLOAT),
                      ("pct_single", SINGLE), ("pct_none", NONE)):
        setattr(s, key, 100.0 * sum(e.status == name for e in epochs) / len(epochs))

    longest, prev, run_start = 0.0, None, None
    for e in epochs:
        if prev is not None:
            if e.t - prev.t > GAP_S:
                s.gaps += 1
                s.gap_total_s += e.t - prev.t
            if prev.status == FIX and e.status != FIX:
                s.drops += 1
            if e.status == SINGLE and prev.status != SINGLE:
                s.single_events += 1
        if e.status != FIX:
            run_start = e.t if run_start is None else run_start
            longest = max(longest, e.t - run_start)
        else:
            run_start = None
        prev = e
    s.longest_outage_s = longest

    sig = [e.sigma for e in epochs if e.status == FIX and not math.isnan(e.sigma)]
    if sig:
        s.sigma_med = float(np.median(sig))

    fixes = [e for e in epochs if e.status == FIX]
    s.n_fix = len(fixes)
    if len(fixes) >= 3:
        xy = _enu(fixes, datum)
        mean = xy.mean(axis=0)
        s.mean_en = (float(mean[0]), float(mean[1]))
        s.std_e, s.std_n = float(xy[:, 0].std()), float(xy[:, 1].std())
        r = np.hypot(*(xy - mean).T)
        s.cep50, s.cep95 = float(np.percentile(r, 50)), float(np.percentile(r, 95))
        if bootstrap:
            s.cep95_ci = block_bootstrap_cep95(xy)
        # jitter: consecutive fix epochs that are actually consecutive in time
        t = np.array([e.t for e in fixes])
        dt = np.diff(t)
        ok = dt <= 1.5 * np.median(dt)
        d = np.hypot(*np.diff(xy, axis=0).T)[ok]
        if len(d):
            s.step_rms = float(np.sqrt(np.mean(d ** 2)))

    for name, lo, hi in ELEV_BANDS:
        v = [snr for e in epochs for el, snr in e.snr if lo <= el < hi and snr > 0]
        if v:
            s.cn0[name] = (float(np.mean(v)), len(v))
    return s


def return_to_start(epochs, datum, k=5):
    """Distance (m) between the first and last k RTK-fixed epochs, and path length."""
    fixes = [e for e in epochs if e.status == FIX]
    if len(fixes) < 2 * k:
        return float("nan"), float("nan")
    xy = _enu(fixes, datum)
    gap = float(np.hypot(*(np.median(xy[:k], axis=0) - np.median(xy[-k:], axis=0))))
    path = float(np.hypot(*np.diff(xy, axis=0).T).sum())
    return gap, path


# --------------------------------------------------------------------------
# Verdict (decision rule set BEFORE looking at the data)
# --------------------------------------------------------------------------

CN0_TOLERANCE_DBHZ = 0.5


def verdict(orig_halves, plate_halves, orig_all, plate_all):
    """Apply the pre-registered rule. Returns (label, [reason lines])."""
    lines = []
    noise_fix = max(abs(orig_halves[0].pct_fix - orig_halves[1].pct_fix),
                    abs(plate_halves[0].pct_fix - plate_halves[1].pct_fix))
    noise_cep = max(abs(orig_halves[0].cep95 - orig_halves[1].cep95),
                    abs(plate_halves[0].cep95 - plate_halves[1].cep95))
    d_fix = plate_all.pct_fix - orig_all.pct_fix
    d_cep = plate_all.cep95 - orig_all.cep95

    fix_ok = d_fix > 0 and abs(d_fix) > noise_fix
    cep_ok = d_cep < 0 and abs(d_cep) > noise_cep
    lines.append(f"fix %: plate - orig = {d_fix:+.1f} (noise floor {noise_fix:.1f}) -> "
                 f"{'beats noise, better' if fix_ok else 'not a clear improvement'}")
    lines.append(f"CEP95: plate - orig = {d_cep * 100:+.1f} cm (noise floor {noise_cep * 100:.1f} cm) -> "
                 f"{'beats noise, better' if cep_ok else 'not a clear improvement'}")

    low_ok = True
    lo_o, lo_p = orig_all.cn0.get("<30"), plate_all.cn0.get("<30")
    if lo_o and lo_p:
        d = lo_p[0] - lo_o[0]
        low_ok = d > -CN0_TOLERANCE_DBHZ
        lines.append(f"C/N0 <30 deg: plate - orig = {d:+.1f} dB-Hz -> "
                     f"{'not worse' if low_ok else 'WORSE'}")
    else:
        lines.append("C/N0 <30 deg: no GSV data in one or both files -> not checked "
                     "(enable GSV in the Reach NMEA output)")

    if fix_ok and cep_ok and low_ok:
        label = "IMPROVEMENT: fix % and CEP95 both beat the noise floor"
    elif not low_ok:
        label = "PLATE HURTS low-elevation signal, whatever the position numbers say"
    else:
        label = "NO MEASURABLE EFFECT (one session each; see caveat)"
    if orig_all.single_events or plate_all.single_events:
        lines.append(f"status SINGLE events: orig {orig_all.single_events}, plate "
                     f"{plate_all.single_events} -- these are correction-link drops, not antenna")
    return label, lines
