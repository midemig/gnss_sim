import numpy as np
import pytest

from gnss_sim_core import dll
from gnss_sim_core.frames import unit_from_az_el
from gnss_sim_core.materials import (attenuation_np_per_m, circular, complex_permittivity, fresnel, slab_loss_db)
from gnss_sim_core.raycast import NumpyBackend
from gnss_sim_core.reflection import extract_planes, specular
from gnss_sim_core.scene import CONCRETE, GROUND, METAL, Scene, box, quad


# ------------------------------------------------------------------ materials
def test_fresnel_normal_incidence_lossless():
    te, tm = fresnel(4.0 + 0j, 1.0)
    assert te == pytest.approx(-1 / 3) and tm == pytest.approx(1 / 3)   # (1-n)/(1+n), opposite TM convention


def test_brewster_angle_tm_vanishes():
    er = 4.0
    th = np.arctan(np.sqrt(er))
    _, tm = fresnel(er + 0j, np.cos(th))
    assert abs(tm) < 1e-9


def test_circular_handedness():
    e = complex_permittivity('concrete')
    co, cr = circular(*fresnel(e, 1.0))           # normal incidence: all cross-polar (RHCP -> LHCP)
    assert abs(co) < 1e-9 and abs(cr) > 0.3
    co, cr = circular(*fresnel(e, np.cos(np.deg2rad(89.9))))   # grazing: co-polar, |Gamma| -> 1
    assert abs(co) > 0.99 and abs(cr) < 0.01


def test_metal_reflects_fully():
    e = complex_permittivity('metal')
    co, cr = circular(*fresnel(e, 1.0))
    assert abs(cr) == pytest.approx(1.0, abs=1e-3)


def test_concrete_penetration_order_of_magnitude():
    """ITU-R P.2040 concrete at 1.575 GHz: ~47 dB/m absorption; a 0.2 m wall ~11 dB."""
    e = complex_permittivity('concrete')
    assert 8.686 * attenuation_np_per_m(e) == pytest.approx(47, abs=2)
    assert slab_loss_db(e, 0.2) == pytest.approx(10.9, abs=0.5)
    assert slab_loss_db(e, 0.2, np.cos(np.deg2rad(60))) > slab_loss_db(e, 0.2)


# ------------------------------------------------------------------ reflection geometry
def wall(h=8.0, height=50.0, mat=CONCRETE):
    """vertical wall x = h (normal along x)."""
    return Scene().add(*quad([h, -500, 0], [h, 500, 0], [h, 500, height], [h, -500, height]), mat)


@pytest.mark.parametrize('az,el', [(250.0, 30.0), (200.0, 15.0), (300.0, 60.0), (269.0, 45.0)])
def test_wall_excess_path_analytic(az, el):
    """satellite west of the wall's normal (behind the receiver): Delta = 2 h cos(el) cos(daz)."""
    h = 8.0
    sc = wall(h)
    be = NumpyBackend(sc)
    pl = extract_planes(sc, min_area=1.0)
    s = unit_from_az_el(np.array([az]), np.array([el]))
    r = specular(be, pl, np.array([0, 0, 1.5]), s)
    assert len(r) == 1
    daz = np.deg2rad(az - 270.0)                  # azimuth relative to the wall normal pointing to the receiver
    assert r.excess[0] == pytest.approx(2 * h * np.cos(np.deg2rad(el)) * np.cos(daz), rel=1e-6)
    assert r.point[0, 0] == pytest.approx(h)
    assert r.cos_inc[0] == pytest.approx(np.cos(np.deg2rad(el)) * abs(np.cos(daz)), rel=1e-6)


def test_no_reflection_when_satellite_behind_wall():
    sc = wall(8.0)
    s = unit_from_az_el(np.array([90.0]), np.array([30.0]))       # east: wall between receiver and satellite
    r = specular(NumpyBackend(sc), extract_planes(sc, min_area=1.0), np.array([0, 0, 1.5]), s)
    assert len(r) == 0


def test_reflection_point_must_be_on_the_surface():
    """a low wall: the mirror point of a high satellite is above its top -> no reflection."""
    sc = wall(8.0, height=3.0)
    s = unit_from_az_el(np.array([270.0]), np.array([60.0]))      # P at z = 1.5 + 8 tan 60 = 15.4 m > 3 m
    assert len(specular(NumpyBackend(sc), extract_planes(sc, min_area=1.0), np.array([0, 0, 1.5]), s)) == 0
    s = unit_from_az_el(np.array([270.0]), np.array([5.0]))       # z = 2.2 m < 3 m
    assert len(specular(NumpyBackend(sc), extract_planes(sc, min_area=1.0), np.array([0, 0, 1.5]), s)) == 1


def test_reflected_path_to_satellite_must_be_free():
    sc = wall(8.0)
    sc.add(*box([-30, -50, 0], [-20, 50, 60]), CONCRETE)          # tall block west of the receiver
    s = unit_from_az_el(np.array([270.0]), np.array([20.0]))
    r = specular(NumpyBackend(sc), extract_planes(sc, min_area=1.0), np.array([0, 0, 1.5]), s)
    # the echo on the east wall would travel back west over the receiver into the block: not a valid path
    assert len(r) == 0


def test_ground_reflection():
    sc = Scene().add(*quad([-50, -50, 0], [50, -50, 0], [50, 50, 0], [-50, 50, 0]), GROUND)
    s = unit_from_az_el(np.array([10.0]), np.array([30.0]))
    r = specular(NumpyBackend(sc), extract_planes(sc), np.array([0, 0, 0.4]), s, ground_z=0.0)
    assert len(r) == 1 and r.plane[0] == -1
    assert r.excess[0] == pytest.approx(2 * 0.4 * np.sin(np.deg2rad(30)), rel=1e-6)


def test_plane_extraction_merges_coplanar_triangles():
    sc = Scene()
    for y0 in range(0, 40, 4):                                    # a facade made of 10 quads
        sc.add(*quad([5, y0, 0], [5, y0 + 4, 0], [5, y0 + 4, 10], [5, y0, 10]), METAL)
    pl = extract_planes(sc, min_area=1.0)
    assert len(pl.offset) == 1 and pl.area[0] == pytest.approx(400) and pl.material[0] == METAL


# ------------------------------------------------------------------ DLL
def test_correlators_closed_forms_match_numeric():
    tau = np.linspace(-1.5, 1.5, 61)
    bpsk = dll.r_numeric(lambda t: np.ones_like(t))
    boc = dll.r_numeric(lambda t: np.sign(np.sin(2 * np.pi * t)))
    assert np.allclose(dll.r_bpsk(tau), bpsk(tau), atol=2e-3)
    assert np.allclose(dll.r_boc11(tau), boc(tau), atol=2e-3)


@pytest.mark.parametrize('d', [1.0, 0.1])
def test_no_multipath_no_error(d):
    assert dll.track([1.0], [0.0], [0.0], d)[0] == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('d', [1.0, 0.5, 0.1])
def test_classic_envelope_bpsk(d):
    """in-phase reflection, infinite bandwidth: error = a D/(1+a) for D < (1+a) d/2, plateau a d/2,
    zero beyond 1 + d/2 chips; out-of-phase: -a D/(1-a) while D < (1-a) d/2."""
    a = 0.5
    small = np.array([0.2, 0.4]) * d
    ip, op = dll.envelope(a, small, d)
    assert np.allclose(ip, a * small / (1 + a), atol=1e-4)
    assert op[0] == pytest.approx(-a * small[0] / (1 - a), abs=1e-4)
    mid = np.array([0.5]) if d < 1 else np.array([])
    if len(mid):
        ip, _ = dll.envelope(a, mid, d)
        assert ip[0] == pytest.approx(a * d / 2, abs=1e-4)
    far = np.array([1 + d / 2 + 0.05])
    ip, op = dll.envelope(a, far, d)
    assert abs(ip[0]) < 1e-6 and abs(op[0]) < 1e-6


def test_narrow_correlator_reduces_envelope():
    D = np.linspace(0.05, 1.5, 30)
    wide = np.max(np.abs(dll.envelope(0.5, D, 1.0)[0]))
    narrow = np.max(np.abs(dll.envelope(0.5, D, 0.1)[0]))
    assert narrow < wide / 5


def test_nlos_only_bias_equals_delay():
    tau, mag = dll.track([0.0, 0.3], [0.0, 0.25], [0.0, 1.0], 1.0)
    assert tau == pytest.approx(0.25, abs=1e-4) and mag == pytest.approx(0.3)


def test_boc_envelope_zero_beyond_range():
    ip, _ = dll.envelope(0.5, np.array([1.2]), 0.1, corr=dll.r_boc11)
    assert abs(ip[0]) < 1e-6


def test_thermal_noise_formula():
    s = dll.thermal_sigma_chips(45.0, 1.0, 1.0, 0.02)
    c = 10 ** 4.5
    assert s == pytest.approx(np.sqrt(1 / (2 * c) * (1 + 2 / (0.02 * c))), rel=1e-9)   # 1.17 m at 45 dB-Hz
    assert dll.thermal_sigma_chips(45.0, 0.1) == pytest.approx(s * np.sqrt(0.1), rel=0.01)
    assert dll.thermal_sigma_chips(25.0) > 5 * s
