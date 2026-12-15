"""Point cloud (e.g. a LiDAR map) -> voxel surface mesh with materials, and vegetation segmentation.

The cloud is voxelised; each occupied voxel gets a class (solid / vegetation, optionally ground) from a
segmenter; the mesh has a face wherever a voxel of one class borders a voxel that is not of its class, so
every class (in particular every canopy) is a closed surface and the foliage length along a ray can be measured
as the distance between entry and exit faces.

Segmenters (documented limitations):
- ManualLabels: boxes / xy polygons with a z range labelled by hand. Exact where labelled, nothing elsewhere.
- HeightRoughnessSegmenter: heuristic. A voxel is vegetation when it is high above the local ground
  (> min_height) and its neighbourhood is not planar (PCA: smallest eigenvalue / largest > min_scatter).
  Limitations: misses canopies that are dense and smooth at the voxel scale (hedges trimmed flat), flags as
  vegetation clutter on roofs and rough or very sparsely scanned facades, and cannot tell the trunk (solid)
  from the crown; the LiDAR only sees what was in its line of sight (crowns seen from below are shells).
"""
import numpy as np

from .scene import CONCRETE, GROUND, VEGETATION, Scene


def voxelize(points, voxel):
    """-> (unique integer voxel coordinates (n, 3), inverse index of each point)."""
    ijk = np.floor(np.asarray(points, float) / voxel).astype(np.int64)
    u, inv = np.unique(ijk, axis=0, return_inverse=True)
    return u, inv.ravel()


class ManualLabels:
    """[(material, ('box', lo(3), hi(3))) or (material, ('polygon', [[x, y], ...], zmin, zmax))]"""

    def __init__(self, regions):
        self.regions = regions

    def __call__(self, centers, default=CONCRETE):
        lab = np.full(len(centers), default, np.int32)
        for mat, reg in self.regions:
            if reg[0] == 'box':
                lo, hi = np.asarray(reg[1]), np.asarray(reg[2])
                m = np.all((centers >= lo) & (centers <= hi), axis=1)
            else:
                poly = np.asarray(reg[1], float)
                m = point_in_polygon(centers[:, :2], poly) & (centers[:, 2] >= reg[2]) & (centers[:, 2] <= reg[3])
            lab[m] = mat
        return lab


def point_in_polygon(xy, poly):
    x, y = xy[:, 0], xy[:, 1]
    inside = np.zeros(len(xy), bool)
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        c = ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / ((y1 - y0) + 1e-300) + x0)
        inside ^= c
    return inside


class HeightRoughnessSegmenter:
    def __init__(self, min_height=2.0, min_scatter=0.08, radius=0.6, ground_cell=2.0, ground_tol=0.3):
        self.min_height, self.min_scatter, self.radius = min_height, min_scatter, radius
        self.ground_cell, self.ground_tol = ground_cell, ground_tol

    def __call__(self, centers, default=CONCRETE):
        from scipy.spatial import cKDTree     # optional dependency, only for this heuristic
        c = np.asarray(centers, float)
        g = np.floor(c[:, :2] / self.ground_cell).astype(np.int64)
        _, inv = np.unique(g, axis=0, return_inverse=True)
        inv = inv.ravel()
        zmin = np.full(inv.max() + 1, np.inf)
        np.minimum.at(zmin, inv, c[:, 2])
        hag = c[:, 2] - zmin[inv]
        lab = np.full(len(c), default, np.int32)
        lab[hag < self.ground_tol] = GROUND
        tree = cKDTree(c)
        cand = np.flatnonzero(hag > self.min_height)
        for i in cand:
            nb = tree.query_ball_point(c[i], self.radius)
            if len(nb) < 5:
                continue
            ev = np.linalg.eigvalsh(np.cov(c[nb].T))
            if ev[0] / max(ev[2], 1e-12) > self.min_scatter:
                lab[i] = VEGETATION
        return lab


_NB = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])


def _face_quad(ijk, d, voxel):
    """corners of the face of voxel ijk towards direction d (outward, counter-clockwise)."""
    lo = ijk * voxel
    axis = int(np.flatnonzero(d)[0])
    pos = d[axis] > 0
    u, v = [a for a in range(3) if a != axis]
    base = lo.copy()
    base[:, axis] += voxel if pos else 0.0
    p0 = base.copy()
    p1 = base.copy()
    p1[:, u] += voxel
    p2 = p1.copy()
    p2[:, v] += voxel
    p3 = base.copy()
    p3[:, v] += voxel
    q = np.stack([p0, p1, p2, p3], 1)
    # orientation: (p1-p0)x(p3-p0) is +axis for (u, v) cyclic after axis
    if ((u - axis) % 3 == 1) != pos:
        q = q[:, ::-1]
    return q


def voxel_mesh(ijk, labels, voxel):
    """closed surface per class: faces between a voxel and any neighbour that is not of the same class."""
    key = {tuple(k): l for k, l in zip(ijk.tolist(), np.asarray(labels).tolist())}
    V, F, M = [], [], []
    nv = 0
    for d in _NB:
        nb = ijk + d
        same = np.array([key.get(tuple(n)) == l for n, l in zip(nb.tolist(), labels)], bool)
        sel = ~same
        if not sel.any():
            continue
        q = _face_quad(ijk[sel], d, voxel).reshape(-1, 3)
        k = sel.sum()
        idx = nv + 4 * np.arange(k)[:, None]
        F.append(np.r_[np.c_[idx, idx + 1, idx + 2], np.c_[idx, idx + 2, idx + 3]])
        M.append(np.r_[labels[sel], labels[sel]])
        V.append(q)
        nv += 4 * k
    if not V:
        return Scene()
    return Scene(np.concatenate(V), np.concatenate(F), np.concatenate(M))


def cloud_to_scene(points, voxel=0.2, segmenter=None, default=CONCRETE):
    ijk, _ = voxelize(points, voxel)
    centers = (ijk + 0.5) * voxel
    labels = segmenter(centers, default) if segmenter is not None else np.full(len(ijk), default, np.int32)
    return voxel_mesh(ijk, np.asarray(labels, np.int32), voxel)
