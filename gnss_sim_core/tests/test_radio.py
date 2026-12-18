"""Radio link through the scene (radio.RadioRays, links.RadioLink model 'rays'): free space, two-ray ground
reflection, occlusion by a wall and single-bounce reflection on a wall, on synthetic scenes."""
import numpy as np
import pytest

from gnss_sim_core.config import load_config
from gnss_sim_core.links import RadioLink, make_link
from gnss_sim_core.radio import RadioRays
from gnss_sim_core.raycast import NumpyBackend
from gnss_sim_core.scene import CONCRETE, GROUND, METAL, Scene, box, quad

F = 868.0
LAM = 299792458.0 / (F * 1e6)
CFG = load_config()
GROUND_QUAD = quad([-500, -500, 0], [500, -500, 0], [500, 500, 0], [-500, 500, 0])


def fspl_db(d):
    return 20 * np.log10(4 * np.pi * d / LAM)


def rays(scene, **kw):
    return RadioRays(NumpyBackend(scene), CFG['materials'], F, **kw)


def far_scene():
    """a scene with nothing near the link (the ray caster needs at least one triangle)."""
    return Scene().add(*box([900, 900, 0], [910, 910, 5]), CONCRETE)


def test_free_space():
    r = rays(far_scene(), ground_reflection=False, wall_reflections=False)
    g = r.gain([0, 0, 2.0], [[100.0, 0, 2.0], [0.0, 400.0, 2.0]])
    assert np.allclose(g['gain_db'], -fspl_db(np.array([100.0, 400.0])), atol=1e-6)
    assert g['los'].all() and np.all(g['n_walls'] == 0) and np.all(g['obstruction_db'] == 0)


def test_two_ray_ground_reflection():
    sc = far_scene().add(*GROUND_QUAD, GROUND)
    r = rays(sc, wall_reflections=False)
    ht, hr = 2.0, 1.0
    d = np.array([5.0, 10.0, 200.0, 400.0, 800.0])
    g = r.gain([0, 0, ht], np.c_[d, np.zeros(len(d)), np.full(len(d), hr)])
    assert np.allclose(g['h_tx_m'], ht) and np.allclose(g['h_rx_m'], hr)
    # far beyond the breakpoint 4 ht hr / lambda (23 m) the fourth-power law: gain -> (ht hr / d^2)^2
    asym = 20 * np.log10(ht * hr / d[2:] ** 2)
    assert np.allclose(g['gain_db'][2:], asym, atol=1.5)
    assert g['gain_db'][3] - g['gain_db'][4] == pytest.approx(12.0, abs=0.5)      # 40 dB / decade
    # and far below free space there; near the base the interference stays within +6 / deep nulls
    assert np.all(g['gain_db'][2:] < -fspl_db(d[2:]) - 8) and g['gain_db'][4] < -fspl_db(800.0) - 20
    assert np.all(g['gain_db'][:2] < -fspl_db(d[:2]) + 6.1)
    # the exact two-ray field for one distance (Fresnel TM coefficient of the ITU ground)
    from gnss_sim_core.materials import complex_permittivity, fresnel
    dg, dd = np.hypot(200, ht + hr), np.hypot(200, ht - hr)
    gam = fresnel(complex_permittivity('ground', F * 1e6), (ht + hr) / dg)[1]
    e = abs(1 + gam * dd / dg * np.exp(-2j * np.pi * (dg - dd) / LAM)) ** 2
    assert g['gain_db'][2] == pytest.approx(-fspl_db(dd) + 10 * np.log10(e), abs=1e-6)
    assert g['ground_factor_db'][2] == pytest.approx(10 * np.log10(e), abs=1e-6)


def test_wall_blocks_the_direct_path():
    wall = Scene().add(*box([40, -50, 0], [40.2, 50, 20]), CONCRETE)
    r = rays(wall, ground_reflection=False, wall_reflections=False)
    g = r.gain([0, 0, 2.0], [[100.0, 0, 2.0], [-100.0, 0, 2.0]])
    # behind the box: its two faces, each one slab of the configured thickness at 868 MHz (ITU-R P.2040)
    slab = float(r.mt.penetration_db(CONCRETE, 1.0))
    assert slab > 3 and g['obstruction_db'][0] == pytest.approx(2 * slab, rel=1e-6)
    assert g['gain_db'][0] == pytest.approx(-fspl_db(100.0) - 2 * slab, abs=1e-6)
    assert not g['los'][0] and g['los'][1] and g['gain_db'][1] == pytest.approx(-fspl_db(100.0), abs=1e-6)
    # an opaque (metal) wall leaves nothing
    metal = Scene().add(*box([40, -50, 0], [40.2, 50, 20]), METAL)
    assert rays(metal, ground_reflection=False, wall_reflections=False).gain([0, 0, 2], [[100.0, 0, 2]])['gain_db'][0] \
        == -np.inf


def test_wall_reflection_reaches_behind_an_obstacle():
    # base and rover on the same side of a long reflecting wall (y = 30), a metal screen between them
    sc = Scene().add(*box([-200, 30, 0], [200, 30.3, 30]), CONCRETE)
    sc.add(*box([49, -10, 0], [51, 10, 30]), METAL)
    tx, rx = np.array([0, 0, 5.0]), np.array([[100.0, 0, 5.0]])
    no_w = rays(sc, ground_reflection=False, wall_reflections=False).gain(tx, rx)
    with_w = rays(sc, ground_reflection=False, wall_reflections=True)
    g = with_w.gain(tx, rx)
    assert no_w['gain_db'][0] == -np.inf                       # the direct path crosses the metal screen
    assert g['n_walls'][0] == 1
    # image method: unfolded length sqrt(100^2 + 60^2), incidence cos = 60 / L, TE Fresnel coefficient of concrete
    L = np.hypot(100.0, 60.0)
    from gnss_sim_core.materials import complex_permittivity, fresnel
    gam = abs(fresnel(complex_permittivity('concrete', F * 1e6), 60.0 / L)[0])
    assert g['gain_db'][0] == pytest.approx(-fspl_db(L) + 20 * np.log10(gam), abs=1e-6)
    assert 0.2 < gam < 0.9
    # without the screen the wall path adds power to the direct one
    free = Scene().add(*box([-200, 30, 0], [200, 30.3, 30]), CONCRETE)
    gf = rays(free, ground_reflection=False).gain(tx, rx)
    assert gf['gain_db'][0] == pytest.approx(10 * np.log10(10 ** (-fspl_db(100.0) / 10) +
                                                         10 ** ((-fspl_db(L) + 20 * np.log10(gam)) / 10)), abs=1e-6)
    # a rover on the other side of the wall gets no reflection from it
    assert rays(free, ground_reflection=False).gain(tx, [[100.0, 60.0, 5.0]])['n_walls'][0] == 0
    # the reflection point must be on the real wall: a rover whose specular point falls off its end has none
    assert rays(free, ground_reflection=False).gain(tx, [[900.0, 0.0, 5.0]])['n_walls'][0] == 0


def test_radio_link_models():
    sc = Scene().add(*box([40, -50, 0], [60, 50, 20]), CONCRETE).add(*GROUND_QUAD, GROUND)
    be = NumpyBackend(sc)
    base = np.array([0, 0, 2.0])
    old = RadioLink(base, backend=be, materials=CFG['materials'], shadowing_db=0.0)
    new = RadioLink(base, backend=be, materials=CFG['materials'], shadowing_db=0.0, model='rays')
    assert old.model == 'log_distance' and new.model == 'rays'
    # the default is the model of phase 4, unchanged: FSPL(1 m) + 10 n log10 d
    assert old.power(np.array([-100.0, 0, 1.0]))[0] == \
        pytest.approx(27 + 2 + 2 - fspl_db(1.0) - 27 * np.log10(np.hypot(100.0, 1.0)), abs=1e-9)
    # no scene: the ray model cannot be built and the old one is used
    assert RadioLink(base, model='rays').model == 'log_distance'
    with pytest.raises(ValueError):
        RadioLink(base, model='magic')
    p_clear, d, o1, _ = new.power(np.array([-100.0, 0, 1.0]))
    p_blocked, _, o2, _ = new.power(np.array([100.0, 0, 1.0]))
    assert o1 == 0 and o2 > 5 and p_blocked < p_clear - 5
    ok, delay, info = new.decide(0.0, np.array([-100.0, 0, 1.0]))
    assert ok and 'ground_factor_db' in info and info['power_dbm'] == pytest.approx(p_clear)
    pts = np.array([[-100.0, 0, 1.0], [100.0, 0, 1.0]])
    for lk in (old, new):
        m = lk.power_map(pts)
        assert np.allclose(m['power_dbm'], [lk.power(q)[0] for q in pts])
        assert np.allclose(m['margin_db'], m['power_dbm'] + 110.0)


def test_make_link_from_config():
    from gnss_sim_core.frames import LocalFrame
    from gnss_sim_core.links import InternetLink, PassLink
    sc = Scene().add(*GROUND_QUAD, GROUND)
    be = NumpyBackend(sc)
    cfg = load_config(overrides={'corrections': {'link': 'radio', 'radio': {'freq_mhz': 433.0, 'tx_power_dbm': 20.0},
                                                 'base': {'lat': 40.283644, 'lon': -3.821479, 'h': 729.5}}})
    fr = LocalFrame(cfg['origin']['lat'], cfg['origin']['lon'], cfg['origin']['h'])
    lk = make_link(cfg, fr, be)
    assert isinstance(lk, RadioLink) and lk.model == 'rays' and lk.f == 433.0 and lk.ptx == 20.0
    assert np.allclose(lk.base, [0, 0, 2.0], atol=1e-6)        # the origin + base_antenna_height_m
    assert isinstance(make_link(cfg, fr, be, mode='internet'), InternetLink)
    assert isinstance(make_link(cfg, fr, be, mode='none'), PassLink)
    assert make_link(cfg, fr, None).model == 'log_distance'    # no scene
