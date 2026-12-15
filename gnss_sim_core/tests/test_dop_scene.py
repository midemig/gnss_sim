import numpy as np
import pytest

from gnss_sim_core.dop import dop
from gnss_sim_core.frames import unit_from_az_el
from gnss_sim_core.mesh_io import read_ply, write_ply
from gnss_sim_core.pointcloud import HeightRoughnessSegmenter, ManualLabels, cloud_to_scene, voxel_mesh
from gnss_sim_core.raycast import NumpyBackend
from gnss_sim_core.scene import CONCRETE, VEGETATION, box
from gnss_sim_core.visibility import ATTENUATED, classify


def test_dop_reference_geometry():
    """zenith + 3 at elevation 0 spaced 120 deg: closed form with a single clock."""
    u = unit_from_az_el(np.array([0, 0, 120, 240.0]), np.array([90, 0, 0, 0.0]))
    G = np.c_[-u, np.ones(4)]
    Q = np.linalg.inv(G.T @ G)
    d = dop(u, clock_per_system=False)
    assert d['hdop'] == pytest.approx(np.sqrt(Q[0, 0] + Q[1, 1]))
    assert d['hdop'] == pytest.approx(np.sqrt(4 / 3), rel=1e-9)   # each horizontal axis: 3/2 * (cos^2) sum
    assert d['vdop'] == pytest.approx(np.sqrt(Q[2, 2]))


def test_dop_needs_enough_satellites():
    u = unit_from_az_el(np.array([0, 90, 180.0]), np.array([45, 45, 45.0]))
    assert np.isnan(dop(u)['pdop'])
    u5 = unit_from_az_el(np.array([0, 90, 180, 270, 0.0]), np.array([30, 30, 30, 30, 90.0]))
    assert not np.isnan(dop(u5, ['G', 'G', 'G', 'R', 'R'])['pdop'])


def test_voxel_mesh_closed_and_outward():
    vm = voxel_mesh(np.array([[0, 0, 0]]), np.array([CONCRETE]), 1.0)
    assert len(vm) == 12
    c = vm.triangles().mean(1)
    assert np.all(np.einsum('ij,ij->i', vm.normals(), c - 0.5) > 0)
    v, f = box([0, 0, 0], [1, 1, 1])
    assert len(f) == 12


def test_cloud_to_scene_vegetation_length():
    # a 3x3x3 block of "leaves" 0.5 m voxels: crossing it along x gives 1.5 m of foliage
    g = np.stack(np.meshgrid(*[np.arange(3) * 0.5 + 0.25] * 3), -1).reshape(-1, 3) + [10, 0, 5]
    lab = ManualLabels([(VEGETATION, ('box', [9, -1, 4], [12, 2, 7]))])
    sc = cloud_to_scene(g, 0.5, lab)
    assert np.all(sc.materials == VEGETATION)
    st, fol, _, _ = classify(NumpyBackend(sc), np.array([[0, 0.7, 5.7]]), np.array([[1.0, 0, 0]]), [0], -1)
    assert st[0] == ATTENUATED and fol[0] == pytest.approx(1.5)


def test_height_roughness_segmenter():
    pytest.importorskip('scipy')
    rng = np.random.default_rng(1)
    ground = np.c_[rng.uniform(0, 10, (4000, 2)), rng.normal(0, 0.01, 4000)]
    wall = np.c_[np.full(3000, 5.0), rng.uniform(0, 10, 3000), rng.uniform(0, 6, 3000)]
    crown = rng.normal([2, 2, 5], 0.8, (3000, 3))
    seg = HeightRoughnessSegmenter(min_height=2.0, min_scatter=0.08, radius=0.6)
    lab = seg(np.r_[ground, wall, crown])
    assert np.mean(lab[-3000:][crown[:, 2] > 3] == VEGETATION) > 0.8
    assert np.mean(lab[4000:7000][wall[:, 2] > 3] == VEGETATION) < 0.05


def test_ply_roundtrip(tmp_path):
    v, f = box([0, 0, 0], [1, 2, 3])
    write_ply(tmp_path / 'b.ply', v, f, np.arange(12))
    v2, f2 = read_ply(tmp_path / 'b.ply')
    assert np.allclose(v, v2) and np.array_equal(f, f2)
