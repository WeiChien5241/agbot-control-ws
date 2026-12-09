"""Tests for gnss_compare: NMEA parsing, status mapping, stats, verdict."""
import numpy as np

from agbot_gps_nav import gnss_compare as gc


def _cs(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"${body}*{c:02X}"


def _gga(sec, quality, lat_dm="4025.3337269", lon_dm="08655.2196090"):
    hh, mm, ss = sec // 3600, (sec // 60) % 60, sec % 60
    t = f"{hh:02d}{mm:02d}{ss:02d}.00"
    return _cs(f"GNGGA,{t},{lat_dm},N,{lon_dm},W,{quality},16,2.3,189.4,M,-34.2,M,0.4,0005")


def _gst(sec, sd=0.01):
    hh, mm, ss = sec // 3600, (sec // 60) % 60, sec % 60
    return _cs(f"GNGST,{hh:02d}{mm:02d}{ss:02d}.00,4.1,,,,{sd},{sd},0.03")


def test_parse_status_mapping_and_checksum():
    lines = [_gga(100, 4), _gga(101, 5), _gga(102, 1), _gga(103, 0),
             "$GNGGA,000104.00,4025.3,N,08655.2,W,4,16,2.3,1,M,1,M,0.4,0005*00"]  # bad checksum
    ep = gc.parse_nmea(lines)
    assert [e.status for e in ep] == [gc.FIX, gc.FLOAT, gc.SINGLE, gc.NONE]


def test_gst_and_gsv_attach_to_their_epoch():
    gsv = _cs("GPGSV,1,1,02,01,15,100,40,02,70,200,50")
    ep = gc.parse_nmea([_gga(100, 4), _gst(100, 0.02), gsv])
    assert abs(ep[0].sigma - np.hypot(0.02, 0.02)) < 1e-12
    assert ep[0].snr == [(15.0, 40.0), (70.0, 50.0)]


def _epochs(n, statuses=None, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        st = statuses[i] if statuses else gc.FIX
        out.append(gc.Epoch(float(i), 40.4222 + rng.normal(0, noise) / 111000.0,
                            -86.9203 + rng.normal(0, noise) / 85000.0, st, 0.02))
    return out


DATUM = (40.4222, -86.9203)


def test_availability_drops_and_outage():
    st = [gc.FIX] * 10 + [gc.FLOAT] * 5 + [gc.FIX] * 5 + [gc.SINGLE] * 3 + [gc.FIX] * 7
    s = gc.compute_stats(_epochs(30, st), DATUM, bootstrap=False)
    assert s.n == 30
    assert abs(s.pct_fix - 100 * 22 / 30) < 1e-9
    assert s.drops == 2
    assert s.single_events == 1
    assert s.longest_outage_s >= 2.0          # the 3-epoch single run


def test_scatter_scales_with_noise():
    lo = gc.compute_stats(_epochs(600, noise=0.01), DATUM, bootstrap=False)
    hi = gc.compute_stats(_epochs(600, noise=0.04), DATUM, bootstrap=False)
    assert hi.cep95 > 3 * lo.cep95
    assert 0.008 < lo.std_e < 0.012


def test_bootstrap_ci_brackets_estimate():
    s = gc.compute_stats(_epochs(900, noise=0.02), DATUM)
    assert s.cep95_ci[0] < s.cep95 < s.cep95_ci[1]


def test_cn0_bands():
    e = _epochs(3)
    e[0].snr = [(10, 30.0), (45, 40.0), (80, 50.0)]
    s = gc.compute_stats(e, DATUM, bootstrap=False)
    assert s.cn0["<30"][0] == 30.0 and s.cn0["30-60"][0] == 40.0 and s.cn0[">60"][0] == 50.0


def test_return_to_start():
    ep = _epochs(40)
    gap, path = gc.return_to_start(ep, DATUM)
    assert gap < 0.01 and path < 0.01


def _verdict(noise_o, noise_p, st_o=None, st_p=None):
    o, p = _epochs(1200, st_o, noise_o, 1), _epochs(1200, st_p, noise_p, 2)
    h = lambda x: [gc.compute_stats(v, DATUM, False) for v in gc.split_halves(x)]
    return gc.verdict(h(o), h(p), gc.compute_stats(o, DATUM), gc.compute_stats(p, DATUM))


def test_verdict_improvement_needs_both():
    flaky = ([gc.FIX] * 8 + [gc.FLOAT] * 2) * 120
    label, _ = _verdict(0.04, 0.01, flaky, None)
    assert label.startswith("IMPROVEMENT")


def test_verdict_identical_is_no_effect():
    label, _ = _verdict(0.02, 0.02)
    assert label.startswith("NO MEASURABLE")


def test_verdict_worse_low_elevation_flags_plate():
    o, p = _epochs(1200, noise=0.04, seed=1), _epochs(1200, noise=0.01, seed=2)
    for e in o:
        e.snr = [(10, 40.0)]
    for e in p:
        e.snr = [(10, 35.0)]
    h = lambda x: [gc.compute_stats(v, DATUM, False) for v in gc.split_halves(x)]
    label, _ = gc.verdict(h(o), h(p), gc.compute_stats(o, DATUM), gc.compute_stats(p, DATUM))
    assert label.startswith("PLATE HURTS")


def test_silent_gap_is_counted_not_called_an_outage():
    ep = _epochs(30)
    for e in ep[15:]:
        e.t += 40.0           # 40 s of dead link in the middle
    s = gc.compute_stats(ep, DATUM, bootstrap=False)
    assert s.gaps == 1 and abs(s.gap_total_s - 41.0) < 1e-6
    assert s.pct_fix == 100.0 and s.drops == 0
