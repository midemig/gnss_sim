import numpy as np
import pytest

import os
from gnss_sim_core.ephemeris import Ephemerides, glonass_pos_clk, kepler_pos_clk
from gnss_sim_core.sp3 import read_sp3

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'data')
NAV = os.path.join(DATA, 'rinex', 'BRDC00IGS_R_20263170000_01D_MN.rnx.gz')
SP3 = os.path.join(DATA, 'sp3', 'IGS0OPSRAP_20263170000_01D_15M_ORB.SP3.gz')


def test_header(nav):
    a, b = nav.klobuchar()
    assert a[0] == pytest.approx(2.5146e-08) and b[3] == pytest.approx(-3.9322e+05)
    assert {'G', 'R', 'E', 'C', 'J'} <= {p[0] for p in nav.satellites}


def test_gps_broadcast_vs_igs_rapid_sp3(nav):
    """broadcast orbit vs IGS rapid orbit (centre of mass): a few metres at most."""
    eph = Ephemerides(nav, systems=('G',))
    t, sp = read_sp3(SP3)
    errs = []
    for prn, xyz in sp.items():
        if prn not in eph.satellites:
            continue
        x, _ = eph.pos_clk(prn, t)
        e = np.linalg.norm(x - xyz, axis=1)
        errs.append(e[np.isfinite(e)])
    e = np.concatenate(errs)
    assert len(e) > 2000
    assert np.sqrt(np.mean(e ** 2)) < 2.5
    assert e.max() < 6.0


def test_glonass_arc_consistency(nav):
    """two consecutive GLONASS ephemerides (30 min apart) integrated to the midpoint agree to a few metres."""
    d = []
    for prn in [p for p in nav.satellites if p[0] == 'R'][:8]:
        recs = [r for r in nav.records[prn] if r['health'] == 0]
        for a, b in zip(recs[:-1], recs[1:]):
            if b['toe_gps'] - a['toe_gps'] > 1900:
                continue
            tm = np.array([(a['toe_gps'] + b['toe_gps']) / 2])
            d.append(np.linalg.norm(glonass_pos_clk(a, tm)[0] - glonass_pos_clk(b, tm)[0]))
    d = np.array(d)
    assert len(d) > 50
    assert np.median(d) < 2.0 and d.max() < 6.0


def test_against_gnss_lib_py(nav, tmp_path):
    glp = pytest.importorskip('gnss_lib_py')
    import gzip
    from gnss_lib_py.parsers.rinex_nav import RinexNav
    from gnss_lib_py.utils.sv_models import find_sv_states
    p = tmp_path / 'nav.rnx'
    p.write_bytes(gzip.open(NAV).read())
    rn = RinexNav(str(p), satellites=['G05', 'G18', 'E02', 'E11'])
    n = 0
    for k in range(rn.shape[1]):
        row = rn.copy(cols=[k])
        sv = str(row['gnss_sv_id'])
        rec = [r for r in nav.records[sv] if abs(r['toe'] - float(row['t_oe'])) < 1 and r['m0'] == float(row['M_0'])]
        if not rec:
            continue
        # note: gnss_lib_py stamps the record 18 s late (reads the GPST epoch as UTC); evaluate by toe instead
        t = rec[0]['toe_gps'] + 600.0
        st = find_sv_states(np.array([t * 1e3]), row)
        ref = np.array([st['x_sv_m'], st['y_sv_m'], st['z_sv_m']]).ravel()
        x, _ = kepler_pos_clk(rec[0], np.array([t]))
        tol = 0.01 if sv[0] == 'G' else 0.3     # Galileo: gnss_lib_py uses the GPS mu (0.16 m after 600 s)
        assert np.linalg.norm(x[0] - ref) < tol
        n += 1
    assert n > 10


def test_sagnac_and_light_time(nav):
    eph = Ephemerides(nav, systems=('G',))
    from gnss_sim_core.frames import LocalFrame
    fr = LocalFrame(40.28, -3.82, 700.0)
    t = 1478563200.0 + 37000
    pos, clk = eph.at_reception(t, fr.origin_ecef)
    ok = np.isfinite(clk)
    r = np.linalg.norm(pos[ok] - fr.origin_ecef, axis=1)
    assert np.all((r > 1.9e7) & (r < 3.4e7))     # zenith .. antipode side
    assert np.all(np.abs(clk[ok]) < 2e-3)
