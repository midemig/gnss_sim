import numpy as np
import pytest

from gnss_sim_core.frames import az_el, unit_from_az_el
from gnss_sim_core.raycast import NumpyBackend, Open3DBackend
from gnss_sim_core.scene import CONCRETE, VEGETATION, Scene, ellipsoid, quad
from gnss_sim_core.visibility import ATTENUATED, BELOW_MASK, BLOCKED, LOS, RayCache, classify

BACKENDS = [NumpyBackend]
try:
    import open3d  # noqa: F401
    BACKENDS.append(Open3DBackend)
except ImportError:
    pass


def sky_grid():
    az, el = np.meshgrid(np.arange(0.5, 360, 7.0), np.arange(1.0, 90, 4.0))
    return az.ravel(), el.ravel()


def wall_scene(d=5.0, height=None, half=1e5):
    top = half if height is None else height
    return Scene().add(*quad([d, -half, -half], [d, half, -half], [d, half, top], [d, -half, top]), CONCRETE)


@pytest.mark.parametrize('B', BACKENDS)
def test_infinite_wall_blocks_exact_half_space(B):
    """a vertical wall x = 5 (infinite): blocked iff the direction has an east component > 0."""
    az, el = sky_grid()
    u = unit_from_az_el(az, el)
    st, _, _, t = classify(B(wall_scene()), np.zeros((len(u), 3)), u, el, mask_deg=0.0)
    expect = np.where(u[:, 0] > 0, BLOCKED, LOS)
    assert np.array_equal(st, expect)
    hit = st == BLOCKED
    assert np.allclose(t[hit], 5.0 / u[hit, 0], rtol=1e-4)


@pytest.mark.parametrize('B', BACKENDS)
def test_finite_wall_height(B):
    """wall of height H at distance d: blocked iff east component > 0 and d * tan(el) / sin(az) < H."""
    d, H = 5.0, 10.0
    az, el = sky_grid()
    u = unit_from_az_el(az, el)
    st, _, _, _ = classify(B(wall_scene(d, H)), np.zeros((len(u), 3)), u, el, mask_deg=0.0)
    with np.errstate(divide='ignore'):
        zwall = d * np.tan(np.deg2rad(el)) / np.sin(np.deg2rad(az))
    expect = np.where((u[:, 0] > 0) & (zwall < H), BLOCKED, LOS)
    margin = np.abs(zwall - H) > 0.01        # not exactly at the top edge
    assert np.array_equal(st[margin], expect[margin])


def test_mask():
    u = unit_from_az_el(np.array([0.0, 0.0]), np.array([3.0, 30.0]))
    st, _, _, _ = classify(NumpyBackend(Scene()), np.zeros((2, 3)), u, [3.0, 30.0], mask_deg=5.0)
    assert list(st) == [BELOW_MASK, LOS]


@pytest.mark.parametrize('B', BACKENDS)
def test_foliage_length_sphere(B):
    r = 3.0
    v, f = ellipsoid([10.0, 0, 0], [r, r, r], n_lat=24, n_lon=48)
    sc = Scene().add(v, f, VEGETATION)
    be = B(sc)
    st, fol, _, _ = classify(be, np.zeros((1, 3)), np.array([[1.0, 0, 0]]), [0.0], mask_deg=-1)
    assert st[0] == ATTENUATED
    assert fol[0] == pytest.approx(2 * r, rel=0.01)
    # receiver inside the crown: only the exit distance
    st, fol, _, _ = classify(be, np.array([[10.0, 0, 0]]), np.array([[0, 0, 1.0]]), [90.0], mask_deg=0)
    assert st[0] == ATTENUATED and fol[0] == pytest.approx(r, rel=0.01)
    # chord off-centre at distance b from the centre: 2 sqrt(r^2 - b^2)
    b = 2.0
    st, fol, _, _ = classify(be, np.array([[0, b, 0.0]]), np.array([[1.0, 0, 0]]), [0.0], mask_deg=-1)
    assert fol[0] == pytest.approx(2 * np.sqrt(r * r - b * b), rel=0.03)


@pytest.mark.parametrize('B', BACKENDS)
def test_solid_behind_tree_is_blocked(B):
    v, f = ellipsoid([10.0, 0, 0], [2, 2, 2])
    sc = Scene().add(v, f, VEGETATION).merge(wall_scene(20.0))
    st, _, face, _ = classify(B(sc), np.zeros((1, 3)), np.array([[1.0, 0, 0]]), [0.0], mask_deg=-1)
    assert st[0] == BLOCKED and sc.materials[face[0]] == CONCRETE


def test_backends_agree():
    pytest.importorskip('open3d')
    rng = np.random.default_rng(0)
    sc = wall_scene(5.0, 8.0)
    v, f = ellipsoid([-6.0, 3, 4], [2, 2, 3])
    sc.add(v, f, VEGETATION)
    az, el = sky_grid()
    u = unit_from_az_el(az, el)
    rx = rng.uniform(-2, 2, (len(u), 3))
    a = classify(NumpyBackend(sc), rx, u, el, 0.0)
    b = classify(Open3DBackend(sc), rx, u, el, 0.0)
    assert np.mean(a[0] == b[0]) > 0.995
    assert np.allclose(a[1], b[1], atol=1e-3)


def test_cache_returns_same():
    sc = wall_scene()
    az, el = sky_grid()
    u = unit_from_az_el(az, el)
    rx = np.zeros((len(u), 3))
    prns = ['G%02d' % (i % 32) for i in range(len(u))]
    c = RayCache()
    be = NumpyBackend(sc)
    s1 = c.classify(be, rx, u, prns, az, el, 0.0)[0]
    s2 = c.classify(be, rx, u, prns, az, el, 0.0)[0]
    assert np.array_equal(s1, s2) and c.hits == len(u)


def test_az_el_roundtrip():
    az, el = sky_grid()
    a, e = az_el(unit_from_az_el(az, el))
    assert np.allclose(a, az) and np.allclose(e, el)
