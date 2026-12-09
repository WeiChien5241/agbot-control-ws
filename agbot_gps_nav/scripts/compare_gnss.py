#!/usr/bin/env python3
"""Compare GNSS recordings without / with the antenna base plate.

  compare_gnss.py --orig-static A.nmea --plate-static B.nmea \
      [--orig-moving A2.bag --plate-moving B2.bag] [--trim-start 60]

Files ending in .bag are read as rosbag `/gps/fix` (needs ROS1); anything else
is parsed as an NMEA log. Run with the system python of the ROS box, or any
python3 with numpy for NMEA-only use.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from agbot_gps_nav import gnss_compare as gc  # noqa: E402


def _row(label, s):
    ci = "" if s.cep95_ci[0] != s.cep95_ci[0] else f" [{s.cep95_ci[0]*100:.1f}-{s.cep95_ci[1]*100:.1f}]"
    return (f"{label:<14}{s.n:>6} {s.pct_fix:>6.1f} {s.pct_float:>6.1f} {s.pct_single:>6.1f} "
            f"{s.drops:>5} {s.longest_outage_s:>6.0f} "
            f"{s.std_e*100:>6.1f} {s.std_n*100:>6.1f} {s.cep50*100:>6.1f} "
            f"{s.cep95*100:>6.1f}{ci} {s.step_rms*100:>6.2f} {s.sigma_med*100:>6.1f}")


HEADER = (f"{'':<14}{'epochs':>6} {'fix%':>6} {'flt%':>6} {'sgl%':>6} {'drops':>5} {'maxout':>6} "
          f"{'sdE cm':>6} {'sdN cm':>6} {'CEP50':>6} {'CEP95 cm [95% CI]':>6} "
          f"{'step':>6} {'GSTsig':>6}")


def _cn0(label, s):
    parts = [f"{b}: {s.cn0[b][0]:.1f} dB-Hz (n={s.cn0[b][1]})" if b in s.cn0 else f"{b}: --"
             for b, _, _ in gc.ELEV_BANDS]
    return f"  {label:<8}" + "   ".join(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--orig-static", required=True)
    ap.add_argument("--plate-static", required=True)
    ap.add_argument("--orig-moving")
    ap.add_argument("--plate-moving")
    ap.add_argument("--topic", default="/gps/fix")
    ap.add_argument("--trim-start", type=float, default=0.0, help="drop first N s of each STATIC file")
    ap.add_argument("--trim-end", type=float, default=0.0, help="drop last N s of each STATIC file")
    a = ap.parse_args()

    def get(p, trim=True):
        ep = gc.load(p, a.topic)
        # Trim is for STATIC runs (handling time). Never trim a moving loop: it
        # moves the "start" mid-lap and ruins return-to-start.
        return gc.trim(ep, a.trim_start, a.trim_end) if trim else ep

    oa, pa = get(a.orig_static), get(a.plate_static)
    if not oa or not pa:
        sys.exit("no epochs parsed from a static file (wrong file, or topic?)")
    first_fix = next((e for e in oa if e.status == gc.FIX), oa[0])
    datum = (first_fix.lat, first_fix.lon)   # same frame for both, so bias is visible

    oh, ph = gc.split_halves(oa), gc.split_halves(pa)
    so, sp = gc.compute_stats(oa, datum), gc.compute_stats(pa, datum)
    soh = [gc.compute_stats(h, datum, bootstrap=False) for h in oh]
    sph = [gc.compute_stats(h, datum, bootstrap=False) for h in ph]

    print("STATIC (accuracy columns use RTK-fixed epochs only; cm)")
    print(HEADER)
    for lab, s in (("orig all", so), ("orig half 1", soh[0]), ("orig half 2", soh[1]),
                   ("plate all", sp), ("plate half 1", sph[0]), ("plate half 2", sph[1])):
        print(_row(lab, s))
    for lab, s in (("orig", so), ("plate", sp)):
        if s.gaps:
            print(f"\nWARNING {lab} static: {s.gaps} silent gap(s), {s.gap_total_s:.0f} s total "
                  f"with no data (USB/driver dropout). Those seconds are NOT counted as outages; "
                  f"do not trust fix % from this file.")
    print(f"\nblock mean offset plate - orig (confounded by phase centre / re-centering): "
          f"dE {(sp.mean_en[0]-so.mean_en[0])*100:+.1f} cm, dN {(sp.mean_en[1]-so.mean_en[1])*100:+.1f} cm")

    print("\nMean C/N0 by elevation band (from NMEA GSV)")
    print(_cn0("orig", so))
    print(_cn0("plate", sp))

    if a.orig_moving and a.plate_moving:
        print("\nMOVING (same loop, same laps)")
        for lab, p in (("orig", a.orig_moving), ("plate", a.plate_moving)):
            ep = get(p, trim=False)
            s = gc.compute_stats(ep, datum, bootstrap=False)
            gap, path = gc.return_to_start(ep, datum)
            print(f"  {lab:<6} epochs {s.n}  fix {s.pct_fix:.1f}%  float {s.pct_float:.1f}%  "
                  f"single {s.pct_single:.1f}%  drops {s.drops}  longest outage {s.longest_outage_s:.0f}s  "
                  f"return-to-start {gap:.2f} m  path {path:.1f} m")

    label, lines = gc.verdict(soh, sph, so, sp)
    print("\nVERDICT (rule fixed before the data): " + label)
    for ln in lines:
        print("  - " + ln)
    print("\nCaveat: one session per condition, ~45 min apart, so satellite geometry and the "
          "correction link differ between them. Treat as suggestive; repeat at the same clock "
          "time on another day to firm it up.")


if __name__ == "__main__":
    main()
