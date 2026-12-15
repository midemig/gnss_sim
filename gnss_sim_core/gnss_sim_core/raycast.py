"""Ray casting backends behind one interface.

Default backend: open3d.t.geometry.RaycastingScene (Intel Embree BVH on the CPU, wheels for CPython 3.8-3.14,
returns the hit primitive -> the material, and lists every intersection along a ray -> foliage length).
trimesh + embreex was the alternative; embreex has no wheel for the Python of the target machine (3.14) and its
multi-hit query is a loop of first-hit queries. NumpyBackend (brute-force Moeller-Trumbore) has no dependency:
for tests, tiny scenes and hosts without open3d (Rhino/Grasshopper could plug Rhino's ray intersection in the
same way).

Interface (all arrays in the scene's ENU frame):
  first_opaque(origins (n,3), dirs (n,3)) -> (t (n,) inf when no hit, face (n,) -1 when no hit)
  foliage(origins, dirs, tmax (n,)) -> length of vegetation crossed before tmax (n,)
Vegetation faces never stop a ray; the foliage length is the sum of inside intervals, the inside/outside state at
the origin given by the parity of the vegetation hits along the whole ray (closed canopies).
"""
import numpy as np

from .scene import VEGETATION


class RayBackend:
    def __init__(self, scene):
        self.scene = scene
        veg = scene.materials == VEGETATION
        self.opaque_ids = np.flatnonzero(~veg)
        self.veg_ids = np.flatnonzero(veg)

    def first_opaque(self, origins, dirs):
        raise NotImplementedError

    def foliage(self, origins, dirs, tmax):
        raise NotImplementedError

    def opaque_hits(self, origins, dirs):
        """every opaque surface crossed along each ray: list of (t (k,), face (k,)) sorted by t."""
        raise NotImplementedError


def dedup_hits(t_sorted, tol=1e-4):
    """a ray through an edge or vertex shared by several triangles hits each of them: keep one."""
    if len(t_sorted) < 2:
        return t_sorted
    return t_sorted[np.r_[True, np.diff(t_sorted) > tol]]


def _intervals_length(t_sorted, start_inside, tmax):
    """sum of inside intervals in [0, tmax] for hit distances t_sorted (toggles)."""
    inside = start_inside
    last = 0.0
    total = 0.0
    for t in t_sorted:
        if t > tmax:
            break
        if inside:
            total += t - last
        inside = not inside
        last = t
    if inside:
        total += tmax - last if np.isfinite(tmax) else 0.0
    return total


class NumpyBackend(RayBackend):
    def __init__(self, scene, chunk=200000):
        super().__init__(scene)
        self.tri_opaque = scene.triangles()[self.opaque_ids]
        self.tri_veg = scene.triangles()[self.veg_ids]
        self.chunk = chunk

    @staticmethod
    def _hits(tri, o, d):
        """t (n_rays, n_tris) with inf when no hit (t > 1e-6)."""
        if len(tri) == 0:
            return np.full((len(o), 0), np.inf)
        v0, e1, e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        p = np.cross(d[:, None, :], e2[None])
        det = np.einsum('rtk,tk->rt', p, e1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = o[:, None, :] - v0[None]
        u = np.einsum('rtk,rtk->rt', s, p) * inv
        q = np.cross(s, e1[None])
        v = np.einsum('rk,rtk->rt', d, q) * inv
        t = np.einsum('tk,rtk->rt', e2, q) * inv
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
        return np.where(hit, t, np.inf)

    def _batches(self, n, ntri):
        step = max(1, self.chunk // max(ntri, 1))
        return range(0, n, step), step

    def first_opaque(self, origins, dirs):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        t_out = np.full(len(o), np.inf)
        f_out = np.full(len(o), -1)
        rng, step = self._batches(len(o), len(self.tri_opaque))
        for a in rng:
            T = self._hits(self.tri_opaque, o[a:a + step], d[a:a + step])
            if T.shape[1] == 0:
                continue
            j = np.argmin(T, axis=1)
            t = T[np.arange(len(j)), j]
            t_out[a:a + step] = t
            f_out[a:a + step] = np.where(np.isfinite(t), self.opaque_ids[j], -1)
        return t_out, f_out

    def opaque_hits(self, origins, dirs):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        out = []
        rng, step = self._batches(len(o), len(self.tri_opaque))
        for a in rng:
            T = self._hits(self.tri_opaque, o[a:a + step], d[a:a + step])
            for i in range(len(T)):
                j = np.flatnonzero(np.isfinite(T[i]))
                j = j[np.argsort(T[i][j])]
                t = T[i][j]
                k = np.r_[True, np.diff(t) > 1e-4] if len(t) else np.zeros(0, bool)
                out.append((t[k], self.opaque_ids[j[k]]))
        return out

    def foliage(self, origins, dirs, tmax):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        tmax = np.broadcast_to(np.asarray(tmax, float), (len(o),))
        out = np.zeros(len(o))
        if len(self.tri_veg) == 0:
            return out
        rng, step = self._batches(len(o), len(self.tri_veg))
        for a in rng:
            T = self._hits(self.tri_veg, o[a:a + step], d[a:a + step])
            for i in range(len(T)):
                t = dedup_hits(np.sort(T[i][np.isfinite(T[i])]))
                if len(t):
                    out[a + i] = _intervals_length(t, len(t) % 2 == 1, tmax[a + i])
        return out


class Open3DBackend(RayBackend):
    def __init__(self, scene):
        super().__init__(scene)
        import open3d as o3d
        self.o3d = o3d
        self._opaque = self._build(self.opaque_ids)
        self._veg = self._build(self.veg_ids)

    def _build(self, ids):
        if len(ids) == 0:
            return None
        o3d = self.o3d
        sub = self.scene.subset(np.isin(np.arange(len(self.scene)), ids))
        rs = o3d.t.geometry.RaycastingScene()
        rs.add_triangles(o3d.core.Tensor(sub.vertices.astype(np.float32)),
                         o3d.core.Tensor(sub.faces.astype(np.uint32)))
        return rs

    def _rays(self, o, d):
        return self.o3d.core.Tensor(np.c_[o, d].astype(np.float32))

    def first_opaque(self, origins, dirs):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        if self._opaque is None or len(o) == 0:
            return np.full(len(o), np.inf), np.full(len(o), -1)
        ans = self._opaque.cast_rays(self._rays(o, d))
        t = ans['t_hit'].numpy().astype(float)
        prim = ans['primitive_ids'].numpy().astype(np.int64)
        hit = np.isfinite(t)
        face = np.where(hit, self.opaque_ids[np.where(hit, prim, 0)], -1)
        return np.where(hit, t, np.inf), face

    def opaque_hits(self, origins, dirs):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        if self._opaque is None or len(o) == 0:
            return [(np.zeros(0), np.zeros(0, int)) for _ in range(len(o))]
        ans = self._opaque.list_intersections(self._rays(o, d))
        splits = ans['ray_splits'].numpy()
        th = ans['t_hit'].numpy().astype(float)
        pr = ans['primitive_ids'].numpy().astype(np.int64)
        out = []
        for i in range(len(o)):
            t, f = th[splits[i]:splits[i + 1]], pr[splits[i]:splits[i + 1]]
            j = np.argsort(t)
            t, f = t[j], f[j]
            k = np.r_[True, np.diff(t) > 1e-4] if len(t) else np.zeros(0, bool)
            out.append((t[k], self.opaque_ids[f[k]]))
        return out

    def foliage(self, origins, dirs, tmax):
        o, d = np.asarray(origins, float), np.asarray(dirs, float)
        tmax = np.broadcast_to(np.asarray(tmax, float), (len(o),))
        out = np.zeros(len(o))
        if self._veg is None or len(o) == 0:
            return out
        ans = self._veg.list_intersections(self._rays(o, d))
        splits = ans['ray_splits'].numpy()
        th = ans['t_hit'].numpy().astype(float)
        for i in np.flatnonzero(np.diff(splits) > 0):
            t = dedup_hits(np.sort(th[splits[i]:splits[i + 1]]))
            out[i] = _intervals_length(t, len(t) % 2 == 1, tmax[i])
        return out


def make_backend(scene, name='open3d'):
    if name == 'open3d':
        try:
            return Open3DBackend(scene)
        except ImportError:
            return NumpyBackend(scene)
    if name == 'numpy':
        return NumpyBackend(scene)
    raise ValueError('unknown ray backend %s' % name)
