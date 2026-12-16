import os

import numpy as np
import pytest

from gnss_sim_core.config import load_config
from gnss_sim_core.frames import LocalFrame, unit_from_az_el
from gnss_sim_core.materials import MaterialTable
from gnss_sim_core.receiver import wls
from gnss_sim_core.scene import CONCRETE, FACADE, GROUND, Scene, box, extrude_footprint, quad, triangulate_polygon
from gnss_sim_core.simulator import GnssSimulator

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
T0 = 1794565200.0


def fake_constellation(n=10, seed=0):
    rng = np.random.default_rng(seed)
    fr = LocalFrame(40.28, -3.82, 700)
    u = unit_from_az_el(rng.uniform(0, 360, n), rng.uniform(15, 85, n))
    sat = fr.enu2ecef(u * 2.2e7)
    return fr, sat


def test_wls_recovers_position_and_clocks():
    fr, sat = fake_constellation(10)
    x = fr.origin_ecef + [30.0, -20.0, 5.0]
    systems = np.array(['G'] * 6 + ['R'] * 4)
    rho = np.linalg.norm(sat - x, axis=1) + np.where(systems == 'G', 1000.0, 1015.0)
    xh, clk, v, G, W, it = wls(sat, rho, systems, np.ones(10), fr.origin_ecef)
    assert np.allclose(xh, x, atol=1e-6) and clk['G'] == pytest.approx(1000) and clk['R'] == pytest.approx(1015)
    assert np.allclose(v, 0, atol=1e-6)


def test_wls_linear_error_propagation():
    """a bias on one pseudorange moves the solution by H e (first-order)."""
    fr, sat = fake_constellation(9, 3)
    x = fr.origin_ecef.copy()
    systems = np.array(['G'] * 9)
    e = np.zeros(9)
    e[2] = 50.0
    rho = np.linalg.norm(sat - x, axis=1) + e
    xh, _, _, G, W, _ = wls(sat, rho, systems, np.ones(9), x + 100)
    H = np.linalg.inv(G.T @ G) @ G.T
    assert np.allclose(xh - x, (H @ e)[:3], atol=1e-3)


def test_facade_window_fraction():
    cfg = load_config()
    mt = MaterialTable(cfg['materials'])
    blind = float(mt.penetration_db(FACADE))
    cfg['materials']['facade']['window_fraction'] = 0.3
    mt2 = MaterialTable(cfg['materials'])
    win = float(mt2.penetration_db(FACADE))
    assert blind == pytest.approx(float(mt.penetration_db(CONCRETE)))
    assert win < blind - 4


def test_triangulate_concave_polygon():
    L = np.array([[0, 0], [4, 0], [4, 1], [1, 1], [1, 3], [0, 3.0]])
    t = triangulate_polygon(L)
    e1, e2 = L[t[:, 1]] - L[t[:, 0]], L[t[:, 2]] - L[t[:, 0]]
    a = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]).sum()
    assert len(t) == 4 and a == pytest.approx(6.0)


def test_extrusion_slabs_are_crossed():
    from gnss_sim_core.raycast import NumpyBackend
    sq = np.array([[0, 0], [10, 0], [10, 10], [0, 10.0]])
    sc = extrude_footprint(sq, 0.0, 12.0, slabs=[4.0, 8.0], wall_material=FACADE)
    hits = NumpyBackend(sc).opaque_hits(np.array([[5, 5, 1.0]]), np.array([[0, 0, 1.0]]))[0]
    assert np.allclose(hits[0], [3, 7, 11])
    assert set(sc.materials[hits[1]]) == {CONCRETE}


def _street():
    sc = Scene()
    sc.add(*box([-26, -40, 0], [-6, 40, 20]), CONCRETE)
    sc.add(*box([6, -40, 0], [22, 40, 12]), CONCRETE)
    sc.add(*quad([-60, -80, 0], [60, -80, 0], [60, 80, 0], [-60, 80, 0]), GROUND)
    return sc


def _sim(atmosphere=None, **rc):
    cfg = load_config(os.path.join(REPO, 'config', 'synthetic.yaml'),
                      {'visibility': {'ray_backend': 'numpy'}, 'receiver': rc, 'atmosphere': atmosphere or {}})
    return GnssSimulator(cfg, scene=_street())


def test_open_sky_noise_free_solution_is_exact():
    # truth = receiver model: standard troposphere, ionosphere exactly Klobuchar (session factor 1)
    sim = _sim(thermal_noise=False, sisre_m=0.0, reflections={'enabled': False},
               atmosphere={'troposphere': {'source': 'standard'}, 'ionosphere': {'scale_sigma': 0.0}})
    sim.scene = Scene().add(*quad([-60, -80, 0], [60, -80, 0], [60, 80, 0], [-60, 80, 0]), GROUND)
    from gnss_sim_core.raycast import NumpyBackend
    sim.backend = NumpyBackend(sim.scene)
    m = sim.measure(T0, [0, 0, 1.5])
    assert m.solution.ok and np.linalg.norm(m.solution.error_enu) < 1e-3
    assert np.all(m.path[m.used] == 0)


def test_street_canyon_measurement():
    sim = _sim()
    m = sim.measure(T0, [0, 0, 1.5])
    s = m.solution
    assert s.ok and s.n_used >= 5
    assert 0 in set(m.path[m.epoch.el > 10].tolist())
    # NLOS satellites mostly carry a positive bias (echoes are late; several echoes in opposite phase can make
    # the correlation flat and the lock point early, which is the physics of the composite model, not a bug)
    nlos = (m.path == 2) & m.tracked
    assert nlos.sum() >= 2 and np.median(m.code_error_m[nlos]) > 0
    # reported covariance is a valid covariance
    assert np.all(np.linalg.eigvalsh(s.cov_reported) > 0)


def test_measure_is_reproducible():
    a = _sim().measure(T0, [0, 0, 1.5])
    b = _sim().measure(T0, [0, 0, 1.5])
    assert np.allclose(a.pseudorange, b.pseudorange) and np.allclose(a.solution.enu, b.solution.enu)
