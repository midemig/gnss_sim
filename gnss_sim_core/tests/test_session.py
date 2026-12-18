"""Session support added for the web configurator: ephemerides for epochs later than now (ground track repeat),
the weather fallback and the configuration sections session / corrections."""
import numpy as np
import pytest

from gnss_sim_core.config import load_config
from gnss_sim_core.ephemeris import Ephemerides
from gnss_sim_core.ephemeris_provider import REPEAT_S, AutoEphemeris
from gnss_sim_core.frames import LocalFrame
from gnss_sim_core.timeconv import gps_to_unix, unix_to_gps

from conftest import NAV

T0 = 1794571200.0          # 2026-11-13 12:00:00 UTC, inside the committed navigation file


def test_time_shift_evaluates_the_earlier_orbit(nav):
    t = float(unix_to_gps(T0))
    plain = Ephemerides(nav, systems=('G', 'R', 'E'))
    shifted = Ephemerides(nav, systems=('G', 'R', 'E'), time_shift={'G': 86154.0, 'R': 3600.0})
    for prn in ('G05', 'R07', 'E11'):
        k = {'G': 86154.0, 'R': 3600.0}.get(prn[0], 0.0)
        a, ca = shifted.pos_clk(prn, t + k)
        b, cb = plain.pos_clk(prn, t)
        assert np.all(np.isfinite(b)) and np.allclose(a, b) and np.allclose(ca, cb)
    assert shifted.clock_poly('G05', t + 86154.0) == plain.clock_poly('G05', t)
    # without the shift that epoch has no valid GPS ephemeris in the file
    assert not np.all(np.isfinite(plain.pos_clk('G05', t + 86154.0)[0]))


def test_future_epochs_use_whole_repeat_periods(monkeypatch):
    ae = AutoEphemeris(cache_dir='/nonexistent')
    asked = []
    monkeypatch.setattr(ae, '_fetch', lambda y, doy, today: asked.append((y, doy, today)) or NAV)
    now = T0 + 86400.0                                   # "now" is 2026-11-14 12:00
    limit = np.floor(now / 86400.0) * 86400.0 - 1800.0   # the end of 2026-11-13
    t = now + 40 * 86400.0 + 1234.0
    paths, changed = ae._future(t, now)
    assert changed and paths and set(ae.shift) == set(REPEAT_S)
    for s, T in REPEAT_S.items():
        k = ae.shift[s] / T
        assert k == round(k) and k >= 1
        assert limit - T < t - ae.shift[s] <= limit      # the latest repeat that has data
    assert all(not today for _, _, today in asked)
    assert ae._future(t + 1.0, now)[1] is False          # same shifts, same files: nothing to reload
    # the simulator accepts the shifted provider state
    past = AutoEphemeris(cache_dir='/nonexistent')
    monkeypatch.setattr(past, '_fetch', lambda y, doy, today: NAV)
    assert past.files_for(float(unix_to_gps(T0)))[0] == [NAV] and past.shift == {}
    assert float(gps_to_unix(unix_to_gps(T0))) == T0


def test_open_meteo_fallback(monkeypatch):
    from gnss_sim_core import meteo
    from gnss_sim_core.atmosphere_state import AtmosphereModel

    def boom(*a, **k):
        raise OSError('HTTP Error 400: Bad Request')
    monkeypatch.setattr(meteo, 'fetch_day', boom)
    fr = LocalFrame(40.28, -3.82, 700.0)
    cfg = load_config(overrides={'atmosphere': {'troposphere': {'source': 'open_meteo'}}})
    with pytest.raises(OSError):                         # the default: as before
        AtmosphereModel(cfg, fr).met(T0, 650.0)
    cfg['atmosphere']['troposphere']['on_error'] = 'random'
    with pytest.warns(UserWarning, match='Open-Meteo'):
        m = AtmosphereModel(cfg, fr)
        p, T, rh = m.met(T0, 650.0)
    assert 850 < p < 1000 and 250 < T < 320 and 0.2 <= rh <= 0.95
    assert m.met(T0 + 60, 650.0) == (p, T, rh)           # one draw per session, no second warning needed
    cfg['atmosphere']['troposphere']['on_error'] = 'standard'
    with pytest.warns(UserWarning):
        assert AtmosphereModel(cfg, fr).met(T0, 650.0) is None


def test_session_and_corrections_defaults(tmp_path):
    cfg = load_config()
    assert cfg['session'] == dict(start_utc=None, duration_s=600.0, scene=None, rover_xy=None,
                                  rover_antenna_height_m=1.0)
    c = cfg['corrections']
    assert (c['source'], c['link']) == ('off', 'internet')
    # the values the ROS nodes had as parameter defaults
    assert (c['base']['lat'], c['base']['lon'], c['base']['h']) == (40.2889, -3.8195, 735.0)
    r = c['radio']
    assert (r['freq_mhz'], r['tx_power_dbm'], r['sensitivity_dbm'], r['path_loss_exponent']) == (868.0, 27.0, -110.0, 2.7)
    p = tmp_path / 'c.yaml'
    p.write_text('session: {scene: scenes/a.npz, start_utc: "2026-12-20T09:00:00Z"}\n'
                 'corrections: {source: radio, radio: {rays: {wall_reflections: false}}}\n')
    cfg = load_config(str(p))
    assert cfg['session']['scene'] == str(tmp_path / 'scenes' / 'a.npz')      # relative to the YAML
    assert cfg['corrections']['radio']['rays'] == dict(c['radio']['rays'], wall_reflections=False)
