import os
import struct

import numpy as np
import pytest

from gnss_sim_core import rtcm, ubx
from gnss_sim_core.basestation import BaseStation
from gnss_sim_core.config import load_config
from gnss_sim_core.links import InternetLink, RadioLink
from gnss_sim_core.receiver_emulator import ZedF9pEmulator
from gnss_sim_core.rtk import DGNSS, FIXED, FLOAT, SPP, RtkModel
from gnss_sim_core.scene import CONCRETE, GROUND, Scene, box, quad
from gnss_sim_core.simulator import GnssSimulator

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
T0 = 1794565200.0


def _cfg():
    return load_config(os.path.join(REPO, 'config', 'synthetic.yaml'), {'visibility': {'ray_backend': 'numpy'}})


def _open_scene():
    return Scene().add(*quad([-500, -500, 0], [500, -500, 0], [500, 500, 0], [-500, 500, 0]), GROUND)


# ------------------------------------------------------------------ protocol
def test_ubx_frame_and_parser():
    f = ubx.frame(0x06, 0x24, bytes(range(36)))
    out = ubx.StreamParser().feed(b'junk' + f[:10]) + ubx.StreamParser().feed(f)
    assert out[-1] == ('ubx', 0x06, 0x24, bytes(range(36)))


def test_nav_pvt_layout():
    f = ubx.nav_pvt(123000, (2026, 11, 13, 10, 0, 0), 3, 0x83, 0xEB, 17, 40.28, -3.82, 712.3, 662.1, 0.014, 0.02,
                    (0.1, -0.2, 0.0), 0.22, 30.0, 0.1, 1.0, 1.25)
    p = f[6:-2]
    assert len(p) == 92
    itow, year = struct.unpack_from('<IH', p, 0)
    lon, lat = struct.unpack_from('<ii', p, 24)
    hacc = struct.unpack_from('<I', p, 40)[0]
    assert (itow, year, p[20], p[21], p[23]) == (123000, 2026, 3, 0x83, 17)
    assert lat == 402800000 and lon == -38200000 and hacc == 14


def test_rtcm_msm4_and_1005_roundtrip():
    ecef = np.array([4849202.1234, -323938.5, 4114913.25])
    assert np.allclose(rtcm.decode_1005(rtcm.encode_1005(7, ecef))[1], ecef, atol=1e-4)
    obs = [(5, {'L1': (21234567.123, 21234567.9, 45, 100), 'L2': (21234569.0, 21234570.0, 40, 50)}),
           (30, {'L1': (24000000.5, 24000001.0, 38, 10)})]
    d = rtcm.decode_msm4(rtcm.encode_msm4('G', 7, 123456789, obs))
    assert d['station'] == 7 and d['epoch_ms'] == 123456789 and set(d['obs']) == {5, 30}
    assert d['obs'][5]['L1'][0] == pytest.approx(21234567.123, abs=0.02)      # 2^-24 ms = 1.8 cm
    assert d['obs'][5]['L2'][1] == pytest.approx(21234570.0, abs=0.001)


# ------------------------------------------------------------------ emulator <-> driver handshake
def test_emulator_answers_driver_configuration():
    emu = ZedF9pEmulator(_cfg(), scene=_open_scene())
    out = ubx.StreamParser().feed(emu.handle_input(ubx.frame(ubx.MON, ubx.MON_VER), 0.0))
    assert out[0][1:3] == (ubx.MON, ubx.MON_VER) and b'MOD=ZED-F9P' in out[0][3]
    nav5 = struct.pack('<HBBiIbBHHHHBBBBHHBBxxxx', 0x83, 3, 3, 0, 0, 15, 0, 0, 0, 0, 0, 0, 0, 4, 30, 0, 0, 0, 0)
    ans = ubx.StreamParser().feed(emu.handle_input(ubx.frame(ubx.CFG, ubx.CFG_NAV5, nav5), 0.0))
    assert ans[0][1:3] == (ubx.ACK, 0x01) and ans[0][3] == bytes([ubx.CFG, ubx.CFG_NAV5])
    nf = emu.sim.cfg['receiver']['navigation_filter']
    assert nf['dynamic_model'] == 'pedestrian' and emu.sim.cfg['elevation_mask_deg'] == 15.0
    assert nf['cno_thresh_dbhz'] == 30.0 and nf['cno_thresh_num_svs'] == 4
    emu.handle_input(ubx.frame(ubx.CFG, ubx.CFG_MSG, bytes([ubx.NAV, ubx.NAV_PVT, 1])), 0.0)
    data, info = emu.epoch(T0, [0, 0, 1.5], [0, 0, 0], T0)
    msgs = [m for m in ubx.StreamParser().feed(data) if m[0] == 'ubx']
    assert any(m[1:3] == (ubx.NAV, ubx.NAV_PVT) for m in msgs)
    assert b'$GNGGA' in data and b'$GPGSV' in data


def test_emulator_reaches_rtk_fixed_and_degrades_without_corrections():
    """the behaviour of the ZED-F9P recordings of 2026-12-22: corrections used ~2.5 s after the first one, the fix
    kept until the corrections are max_correction_age_s old, then SPP relaxing from the RTK position."""
    cfg = _cfg()
    emu = ZedF9pEmulator(cfg, scene=_open_scene())
    base = BaseStation(GnssSimulator(dict(cfg, constellations=['G', 'R'])), 40.4258, -3.7038, 700.0)  # ~1 km N
    states, herr = [], []
    for k in range(110):
        t = T0 + k
        if k < 40:
            emu.handle_input(base.frames(t, with_station=(k % 10 == 0)), t)
        _, info = emu.epoch(t, [0, 0, 1.5], [0, 0, 0], t)
        states.append(info['state'])
        herr.append(np.hypot(*info['error'][:2]))
        if info['state'] == FIXED:
            assert herr[-1] < 0.15
    assert states[0] == SPP and states[4] in (DGNSS, FLOAT) and FIXED in states[:40]
    assert all(s == FIXED for s in states[45:98])          # corrections 58 s old at k = 97: fix kept
    assert all(s == SPP for s in states[101:])             # older than 60 s
    assert herr[101] < herr[109]                            # the output relaxes from the RTK position


def test_rtk_model_baseline_limits_fix():
    p = load_config()['receiver']['rtk']
    far = RtkModel(p)
    assert all(far.step(t, 1.0, 60.0, set(range(14)), 0)[0] != FIXED for t in range(120))
    near = RtkModel(p)
    assert any(near.step(t, 1.0, 1.0, set(range(14)), 0)[0] == FIXED for t in range(60))
    assert RtkModel(p).step(0, None, 1.0, set(range(14)), 0)[0] == SPP


def test_rtk_model_fix_needs_more_satellites_than_it_keeps():
    p = load_config()['receiver']['rtk']
    few = RtkModel(p)                                    # 10 clean carriers: float, never fixed (bag 123248)
    assert all(few.step(t, 1.0, 17.9, set(range(10)), 0)[0] != FIXED for t in range(200))
    m = RtkModel(p)
    st = [m.step(t, 0.0, 17.9, set(range(14)), 0)[0] for t in range(150)]   # a correction every epoch
    assert st[2] == SPP and st[3] == DGNSS and st[4] == FLOAT and FIXED in st   # startup 2.5 s, float 1 s later
    assert all(m.step(150 + t, 1.0, 17.9, set(range(8)), 0)[0] == FIXED for t in range(30))   # kept with 8


def test_rtk_model_float_error_follows_the_code_error():
    p = load_config()['receiver']['rtk']
    m = RtkModel(p)
    code = np.array([3.0, 0.0, 0.0])
    out = [m.step(t, 1.0, 17.9, set(range(8)), 0, code_err=code) for t in range(200)]
    e = np.array([o[1][0] for o in out if o[0] == FLOAT])
    assert e[0] > 2.0 and abs(np.mean(e[-50:]) - p['float_code_weight_end'] * 3.0) < 0.3


# ------------------------------------------------------------------ links
def test_radio_link_obstruction_and_distance():
    from gnss_sim_core.raycast import NumpyBackend
    sc = Scene().add(*box([40, -50, 0], [60, 50, 20]), CONCRETE)
    cfg = load_config()
    lk = RadioLink(np.array([0, 0, 2.0]), backend=NumpyBackend(sc), materials=cfg['materials'], shadowing_db=0.0)
    p_clear, _, o1, _ = lk.power(np.array([-100.0, 0, 1.0]))
    p_blocked, _, o2, _ = lk.power(np.array([100.0, 0, 1.0]))
    assert o1 == 0 and o2 > 10 and p_blocked < p_clear - 10
    assert lk.power(np.array([-1000.0, 0, 1]))[0] < p_clear - 20      # 10 n log10(10) = 27 dB


def test_internet_link_windows_and_indoor():
    from gnss_sim_core.raycast import NumpyBackend
    sc = Scene().add(*box([-5, -5, 0], [5, 5, 4]), CONCRETE)
    lk = InternetLink(loss_probability=0.0, backend=NumpyBackend(sc), outage_windows=[(10, 20)])
    assert lk.decide(0.0, np.array([20.0, 0, 1]))[0]
    assert not lk.decide(15.0, np.array([20.0, 0, 1]))[0]
    assert not lk.decide(30.0, np.array([0.0, 0, 1]))[0]          # under the roof


def test_etrs89_base_puts_the_rtk_solution_in_etrs89():
    pytest.importorskip('pyproj')
    cfg = _cfg()
    sim = GnssSimulator(dict(cfg, constellations=['G', 'R']))
    t = 1797938148.0                                         # 2026-12-22
    itrf = BaseStation(sim, 40.4072447, -3.686131, 724.477, t_unix=t)
    etrs = BaseStation(sim, 40.4072447, -3.686131, 724.477, datum='ETRS89', t_unix=t)
    d = sim.frame.ecef2enu(etrs.ecef) - sim.frame.ecef2enu(itrf.ecef)      # the true base moves ~0.98 m north-east
    assert d[0] == pytest.approx(0.69, abs=0.05) and d[1] == pytest.approx(0.69, abs=0.05)
    off = etrs.pos_err @ sim.frame.R.T                     # broadcast - true: the rover output shifts by it
    assert np.allclose(off[:2], -d[:2], atol=1e-3) and np.allclose(itrf.pos_err, 0.0)
