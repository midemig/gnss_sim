import os

import numpy as np
import pytest

from gnss_sim_tools import georef, nmea


def _cs(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return '$%s*%02X' % (body, c)


def test_nmea_epoch_parsing():
    s = [_cs('GNRMC,101906.00,A,4017.04061,N,00349.29018,W,0.729,,131126,,,A,V'),
         _cs('GNGGA,101906.00,4017.04061,N,00349.29018,W,1,12,0.89,661.8,M,50.2,M,,'),
         _cs('GNGSA,A,3,18,22,15,,,,,,,,,,1.62,0.89,1.35,1'),
         _cs('GNGSA,A,3,68,69,,,,,,,,,,,1.62,0.89,1.35,2'),
         _cs('GPGSV,1,1,04,05,49,194,16,12,04,197,,15,57,313,16,40,30,200,40,1'),
         _cs('GLGSV,1,1,01,68,67,082,13,1')]
    ep = nmea.parse_epochs(np.arange(len(s)), s)
    assert len(ep) == 1
    e = ep[0]
    assert e.utc == pytest.approx(1794565146.0)
    assert e.used == {'G18', 'G22', 'G15', 'R04', 'R05'}
    assert e.sats['G05'] == [49.0, 194.0, 16.0]
    assert np.isnan(e.sats['G12'][2])                 # in view, not tracked
    assert 'G40' not in e.sats                        # SBAS skipped
    assert e.sats['R04'][2] == 13.0
    assert e.dops == (1.62, 0.89, 1.35) and e.gga_nsat == 12


def test_nmea_bad_checksum_ignored():
    ep = nmea.parse_epochs([0], ['$GNRMC,101906.00,A,,,,,,,131126,,,A,V*00'])
    assert ep == []


def test_umeyama_ransac_recovers_transform():
    rng = np.random.default_rng(3)
    src = rng.uniform(-50, 50, (300, 2))
    th = np.deg2rad(1.3)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    t = np.array([2.0, -1.0])
    dst = src @ R.T + t + rng.normal(0, 0.3, src.shape)
    dst[:30] += rng.uniform(10, 30, (30, 2))          # outliers
    R2, t2, inl, _ = georef.ransac_rigid_2d(src, dst, thresh=1.5)
    s = georef.summary(R2, t2, inl, np.linalg.norm(dst - (src @ R2.T + t2), axis=1))
    assert s['rotation_deg'] == pytest.approx(1.3, abs=0.05)
    assert np.allclose(t2, t, atol=0.1)
    assert inl[:30].sum() == 0 and inl[30:].mean() > 0.95


def test_synthetic_example_runs(tmp_path):
    pytest.importorskip('matplotlib')
    from gnss_sim_tools import synthetic
    synthetic.main(['--out', str(tmp_path), '--backend', 'numpy'])
    rows = open(tmp_path / 'walk.txt').read().splitlines()[1:]
    usable = np.array([int(r.split('|')[1]) for r in rows])
    assert usable.min() >= 4 and os.path.exists(tmp_path / 'skyplots.png')
