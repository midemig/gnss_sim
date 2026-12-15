"""Scene: a triangle mesh in the local ENU frame with a material per triangle.

Materials are small integers; their physical properties (reflection, foliage attenuation) come from the
configuration (config.py). Vegetation triangles are not opaque: rays cross them and accumulate the length of
foliage between entry and exit (the canopies must be closed surfaces for that length to be meaningful).
"""
import numpy as np

CONCRETE, GLASS, METAL, VEGETATION, GROUND, FACADE = 0, 1, 2, 3, 4, 5
MATERIAL_NAMES = {CONCRETE: 'concrete', GLASS: 'glass', METAL: 'metal', VEGETATION: 'vegetation', GROUND: 'ground',
                  FACADE: 'facade'}
MATERIAL_IDS = {v: k for k, v in MATERIAL_NAMES.items()}


class Scene:
    def __init__(self, vertices=None, faces=None, materials=None):
        self.vertices = np.zeros((0, 3)) if vertices is None else np.asarray(vertices, float)
        self.faces = np.zeros((0, 3), np.int64) if faces is None else np.asarray(faces, np.int64)
        if materials is None:
            materials = np.full(len(self.faces), CONCRETE)
        self.materials = np.asarray(materials, np.int32)
        assert len(self.materials) == len(self.faces)

    def __len__(self):
        return len(self.faces)

    def add(self, vertices, faces, material):
        vertices = np.asarray(vertices, float)
        faces = np.asarray(faces, np.int64)
        mat = np.broadcast_to(np.asarray(material, np.int32), (len(faces),))
        self.faces = np.r_[self.faces, faces + len(self.vertices)]
        self.vertices = np.r_[self.vertices, vertices]
        self.materials = np.r_[self.materials, mat]
        return self

    def merge(self, other):
        return self.add(other.vertices, other.faces, other.materials)

    def transformed(self, T):
        """copy with vertices transformed by a 4x4 matrix."""
        T = np.asarray(T, float)
        v = self.vertices @ T[:3, :3].T + T[:3, 3]
        return Scene(v, self.faces.copy(), self.materials.copy())

    def subset(self, mask):
        f = self.faces[mask]
        used, inv = np.unique(f, return_inverse=True)
        return Scene(self.vertices[used], inv.reshape(-1, 3), self.materials[mask])

    def triangles(self):
        return self.vertices[self.faces]

    def normals(self):
        t = self.triangles()
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-300)

    def bounds(self):
        return self.vertices.min(0), self.vertices.max(0)

    def save_npz(self, path, **meta):
        np.savez_compressed(path, vertices=self.vertices.astype(np.float32), faces=self.faces.astype(np.int32),
                            materials=self.materials.astype(np.uint8), **meta)

    @classmethod
    def load_npz(cls, path):
        d = np.load(path)
        return cls(d["vertices"].astype(float), d["faces"], d["materials"].astype(np.int32))


# ---------------------------------------------------------------- primitives (synthetic scenes, tests)
def box(lo, hi):
    """closed axis-aligned box: (vertices, faces) with outward normals."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    v = np.array([[lo[0], lo[1], lo[2]], [hi[0], lo[1], lo[2]], [hi[0], hi[1], lo[2]], [lo[0], hi[1], lo[2]],
                  [lo[0], lo[1], hi[2]], [hi[0], lo[1], hi[2]], [hi[0], hi[1], hi[2]], [lo[0], hi[1], hi[2]]])
    f = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                  [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    return v, f


def quad(p0, p1, p2, p3):
    """two triangles of the planar quad p0-p1-p2-p3."""
    return np.array([p0, p1, p2, p3], float), np.array([[0, 1, 2], [0, 2, 3]])


def ellipsoid(center, radii, n_lat=8, n_lon=12):
    """closed UV ellipsoid (a tree canopy)."""
    c, r = np.asarray(center, float), np.asarray(radii, float)
    verts = [c + [0, 0, r[2]]]
    for i in range(1, n_lat):
        th = np.pi * i / n_lat
        for j in range(n_lon):
            ph = 2 * np.pi * j / n_lon
            verts.append(c + r * [np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])
    verts.append(c - [0, 0, r[2]])
    faces = []
    for j in range(n_lon):
        faces.append([0, 1 + j, 1 + (j + 1) % n_lon])
    for i in range(n_lat - 2):
        for j in range(n_lon):
            a = 1 + i * n_lon + j
            b = 1 + i * n_lon + (j + 1) % n_lon
            faces += [[a, a + n_lon, b + n_lon], [a, b + n_lon, b]]
    last = len(verts) - 1
    base = 1 + (n_lat - 2) * n_lon
    for j in range(n_lon):
        faces.append([base + j, last, base + (j + 1) % n_lon])
    return np.array(verts), np.array(faces)


# ---------------------------------------------------------------- footprints (Catastro / OSM extrusion)
def _area2(poly):
    x, y = poly[:, 0], poly[:, 1]
    return np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)


def triangulate_polygon(poly):
    """ear clipping of a simple polygon (n, 2) -> faces (m, 3) into its vertices, counter-clockwise."""
    P = np.asarray(poly, float)
    if np.allclose(P[0], P[-1]):
        P = P[:-1]
    idx = list(range(len(P)))
    if _area2(P) < 0:
        idx = idx[::-1]
    tris = []

    def inside(p, a, b, c):
        d1 = (p[0] - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (p[1] - b[1])
        d2 = (p[0] - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (p[1] - c[1])
        d3 = (p[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (p[1] - a[1])
        return not ((d1 < 0 or d2 < 0 or d3 < 0) and (d1 > 0 or d2 > 0 or d3 > 0))

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        n = len(idx)
        for k in range(n):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % n]
            a, b, c = P[i0], P[i1], P[i2]
            if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) <= 1e-12:
                continue                                   # reflex or degenerate vertex
            if any(inside(P[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append([i0, i1, i2])
            idx.pop(k)
            break
        else:
            break                                          # not simple: give up on the rest
    if len(idx) == 3:
        tris.append(idx)
    return np.array(tris, np.int64).reshape(-1, 3)


def extrude_footprint(poly, z0, z1, slabs=(), material=CONCRETE, wall_material=None):
    """closed prism of a footprint from z0 to z1 (walls, roof, floor) plus horizontal slabs at the given heights:
    each face is one physical surface (a wall, roof or slab) for the penetration model."""
    P = np.asarray(poly, float)
    if np.allclose(P[0], P[-1]):
        P = P[:-1]
    n = len(P)
    tri = triangulate_polygon(P)
    sc = Scene()
    for z in [z0, z1] + list(slabs):
        sc.add(np.c_[P, np.full(n, z)], tri, material)
    for k in range(n):
        a, b = P[k], P[(k + 1) % n]
        sc.add(*quad([a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]),
               material if wall_material is None else wall_material)
    return sc
