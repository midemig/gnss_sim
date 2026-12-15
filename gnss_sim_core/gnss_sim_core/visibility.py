"""Line-of-sight classification of satellites from receiver positions.

States: LOS (nothing in between), BLOCKED (an opaque triangle in between), ATTENUATED (only vegetation in between;
foliage length reported), BELOW_MASK (under the elevation mask, not ray cast).

The satellite is at infinity for the ray: the ray is the half-line from the receiver along the unit direction.
"""
import numpy as np

LOS, BLOCKED, ATTENUATED, BELOW_MASK = 0, 1, 2, 3
STATE_NAMES = {LOS: 'LOS', BLOCKED: 'blocked', ATTENUATED: 'attenuated', BELOW_MASK: 'below_mask'}


def classify(backend, rx, dirs, el_deg, mask_deg=5.0, origin_offset=0.0):
    """rx (n, 3) receiver positions, dirs (n, 3) unit directions, el_deg (n,).
    -> state (n,), foliage length [m] (n,), blocking face (n,) (-1 if none), opaque hit distance (n,)."""
    rx = np.asarray(rx, float)
    dirs = np.asarray(dirs, float)
    n = len(rx)
    state = np.full(n, BELOW_MASK, np.int8)
    fol = np.zeros(n)
    face = np.full(n, -1)
    thit = np.full(n, np.inf)
    up = np.asarray(el_deg) >= mask_deg
    if up.any():
        o = rx[up] + origin_offset * dirs[up]
        t, f = backend.first_opaque(o, dirs[up])
        blocked = np.isfinite(t)
        fl = np.zeros(len(o))
        free = ~blocked
        if free.any():
            fl[free] = backend.foliage(o[free], dirs[up][free], np.full(free.sum(), np.inf))
        st = np.where(blocked, BLOCKED, np.where(fl > 0, ATTENUATED, LOS)).astype(np.int8)
        state[up], fol[up], face[up], thit[up] = st, fl, f, t
    return state, fol, face, thit


class RayCache:
    """Memoises classify() per (receiver cell, satellite, direction bin). With pos_res 5 cm and 0.05 deg bins the
    cached answer is the one of a ray displaced < 4 cm at 20 m: below the resolution of any mesh used here."""

    def __init__(self, pos_res=0.05, ang_res_deg=0.05, max_size=2_000_000):
        self.pos_res, self.ang_res = pos_res, ang_res_deg
        self.max_size = max_size
        self.d = {}
        self.hits = self.misses = 0

    def keys(self, rx, prns, az, el):
        c = np.round(np.asarray(rx) / self.pos_res).astype(np.int64)
        a = np.round(np.asarray(az) / self.ang_res).astype(np.int64)
        e = np.round(np.asarray(el) / self.ang_res).astype(np.int64)
        return [(int(x), int(y), int(z), p, int(i), int(j)) for (x, y, z), p, i, j in zip(c, prns, a, e)]

    def classify(self, backend, rx, dirs, prns, az, el, mask_deg, origin_offset=0.0):
        keys = self.keys(rx, prns, az, el)
        n = len(keys)
        out_s = np.empty(n, np.int8)
        out_f = np.empty(n)
        out_face = np.empty(n, np.int64)
        out_t = np.empty(n)
        todo = []
        for i, k in enumerate(keys):
            v = self.d.get(k)
            if v is None:
                todo.append(i)
            else:
                out_s[i], out_f[i], out_face[i], out_t[i] = v
        self.hits += n - len(todo)
        self.misses += len(todo)
        if todo:
            idx = np.array(todo)
            s, f, fa, t = classify(backend, np.asarray(rx)[idx], np.asarray(dirs)[idx], np.asarray(el)[idx],
                                   mask_deg, origin_offset)
            out_s[idx], out_f[idx], out_face[idx], out_t[idx] = s, f, fa, t
            if len(self.d) + len(idx) > self.max_size:
                self.d.clear()
            for j, i in enumerate(todo):
                self.d[keys[i]] = (s[j], f[j], fa[j], t[j])
        return out_s, out_f, out_face, out_t
