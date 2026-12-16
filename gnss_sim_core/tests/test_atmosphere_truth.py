import os

import numpy as np
import pytest

from gnss_sim_core import atmosphere as atm
from gnss_sim_core.atmosphere_state import AtmosphereModel
from gnss_sim_core.config import load_config
from gnss_sim_core.frames import LocalFrame

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FR = LocalFrame(40.28, -3.82, 730.0)
RC = load_config()['receiver']['atmosphere']


def _model(**trop):
    cfg = load_config(overrides={'atmosphere': {'troposphere': trop}})
    return AtmosphereModel(cfg, FR)


def test_standard_truth_has_no_tropo_residual():
    t, m = _model(source='standard').tropo(0.0, np.array([10.0, 45.0, 90.0]), 40.0, 680.0, 300, RC)
    assert np.allclose(t, m)


def test_humid_session_leaves_wet_residual():
    """a humid warm day vs the receiver's standard atmosphere: ZWD differs by several cm, x ~10 at 5 deg."""
    hum = _model(source='values', values=dict(pressure_hpa=935.0, temperature_c=25.0, rel_humidity=0.9))
    dry = _model(source='values', values=dict(pressure_hpa=935.0, temperature_c=5.0, rel_humidity=0.2))
    th, m = hum.tropo(0.0, np.array([90.0, 5.0]), 40.0, 680.0, 200, RC)
    td, _ = dry.tropo(0.0, np.array([90.0, 5.0]), 40.0, 680.0, 200, RC)
    assert 0.1 < th[0] - td[0] < 0.4 and (th[1] - td[1]) > 7 * (th[0] - td[0])
    assert abs(th[0] - m[0]) > 0.05


def test_random_session_is_seeded_and_varies_between_sessions():
    a = AtmosphereModel(load_config(overrides={'atmosphere': {'session_seed': 1}}), FR).met(0.0, 680.0)
    b = AtmosphereModel(load_config(overrides={'atmosphere': {'session_seed': 1}}), FR).met(0.0, 680.0)
    c = AtmosphereModel(load_config(overrides={'atmosphere': {'session_seed': 2}}), FR).met(0.0, 680.0)
    assert a == b and a != c


def test_ionosphere_receiver_models():
    cfg = load_config(overrides={'atmosphere': {'ionosphere': {'scale_sigma': 0.0, 'scale_mean': 1.4}}})
    am = AtmosphereModel(cfg, FR)
    klob = (np.array([2.5e-08, -7.5e-09, -1.2e-07, 1.8e-07]), np.array([1.3e5, -8.2e4, 6.6e4, -3.9e5]))
    args = (0.0, 50400.0, 40.28, -3.82, np.array([0.0]), np.array([45.0]), np.array([1575.42e6]), klob)
    t, mk = am.iono(*args, dict(RC, ionosphere_model='klobuchar'))
    assert t[0] == pytest.approx(1.4 * mk[0])                       # truth 40 % above Klobuchar
    _, md = am.iono(*args, dict(RC, ionosphere_model='dual_frequency'))
    assert t[0] - md[0] == pytest.approx(0.02 * t[0])


def test_true_gps_ure_from_precise_products():
    """broadcast vs IGS rapid (2026-11-13): ~0.6 m rms per satellite once the common clock offset is removed."""
    from gnss_sim_core.ephemeris import Ephemerides
    from gnss_sim_core.precise import PreciseOrbitClock
    from gnss_sim_core.rinex import NavData
    d = os.path.join(REPO, 'data')
    eph = Ephemerides(NavData.from_files(os.path.join(d, 'rinex', 'BRDC00IGS_R_20263170000_01D_MN.rnx.gz')), ('G',))
    pc = PreciseOrbitClock.for_day(1478563200.0 + 40000, os.path.join(d, 'precise'))
    assert pc is not None and pc.pco
    rx = FR.origin_ecef
    res = []
    for k in range(0, 86400, 3600):
        t = 1478563200.0 + k + 60
        ep = []
        for p in eph.satellites:
            s, _ = eph.pos_clk(p, t)
            if np.all(np.isfinite(s)) and (s[0] - rx) @ rx > 0:
                v = pc.ure(p, t, s[0], eph.clock_poly(p, t), rx)
                if v is not None:
                    ep.append(v)
        res += list(np.array(ep) - np.median(ep))
    res = np.array(res)
    assert len(res) > 150 and 0.3 < np.sqrt(np.mean(res ** 2)) < 1.0
