import os

import numpy as np

from gnss_sim_core.config import load_config
from gnss_sim_core.navfilter import ReceiverFilter
from gnss_sim_core.scene import GROUND, Scene, quad
from gnss_sim_core.simulator import GnssSimulator

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
T0 = 1794565200.0


def _sim(**nf):
    cfg = load_config(os.path.join(REPO, 'config', 'synthetic.yaml'),
                      {'visibility': {'ray_backend': 'numpy'},
                       'receiver': {'sisre_m': 0.0, 'atmosphere': {'iono_residual_fraction': 0.0,
                                                                     'tropo_residual_fraction': 0.0},
                                    'navigation_filter': nf}})
    sc = Scene().add(*quad([-500, -500, 0], [500, -500, 0], [500, 500, 0], [-500, 500, 0]), GROUND)
    return GnssSimulator(cfg, scene=sc)


def test_filter_reduces_noise_and_tracks_motion():
    rf = ReceiverFilter(_sim())
    v = np.array([1.0, 0.5, 0.0])
    e_f, e_s = [], []
    for k in range(60):
        p = np.array([0, 0, 1.5]) + v * k
        m, o = rf.step(T0 + k, p, v)
        if k >= 20:
            e_f.append(np.linalg.norm(o.error_enu[:2]))
            e_s.append(np.linalg.norm(m.solution.error_enu[:2]))
            assert np.linalg.norm(o.vel_enu[:2] - v[:2]) < 0.2
    assert np.median(e_f) < 0.5 * np.median(e_s)


def test_filter_error_is_time_correlated():
    rf = ReceiverFilter(_sim())
    e = []
    for k in range(80):
        _, o = rf.step(T0 + k, [0, 0, 1.5])
        e.append(o.error_enu[0])
    e = np.array(e[20:]) - np.mean(e[20:])
    assert np.corrcoef(e[:-1], e[1:])[0, 1] > 0.5


def test_reported_covariance_options():
    for rep in ('filter', 'snapshot', 'max'):
        rf = ReceiverFilter(_sim(reported_covariance=rep))
        for k in range(5):
            m, o = rf.step(T0 + k, [0, 0, 1.5])
        assert np.all(np.linalg.eigvalsh(o.cov_enu) > 0)
        if rep == 'snapshot':
            assert np.allclose(o.cov_enu, m.solution.cov_reported)
