"""Single-bounce specular reflections of a plane wave (satellite at infinity, unit direction s from the receiver).

Dominant planes are extracted once from the opaque triangles (normal and offset binned, area threshold) so that a
reflection is only searched on facades, not on every triangle. For receiver R, satellite direction s and plane
(n, d) with R and the satellite on the same side:

  arrival direction  u = s - 2 (s.n) n                   (the receiver sees the echo coming from u)
  reflection point   P = R + t u,  t = (d - n.R) / (n.u) > 0
  checks             a ray from R along u first hits a triangle of that plane at ~t (P is on the real surface and
                     R->P is free) and a ray from P along s is free (P->satellite)
  excess path        Delta = |R - P| - (P - R).s = t (1 - u.s)

For a vertical wall at distance h: Delta = 2 h cos(el) cos(daz) (test).
Ground (material GROUND) is not a facade candidate; a flat ground reflection under the receiver is optional.
"""
from dataclasses import dataclass

import numpy as np

from .scene import GROUND, VEGETATION


@dataclass
class Planes:
    normal: np.ndarray        # (P, 3) unit
    offset: np.ndarray        # (P,)  n.x = d
    area: np.ndarray          # (P,)
    material: np.ndarray      # (P,) dominant material
    centroid: np.ndarray      # (P, 3)
    radius: np.ndarray        # (P,) distance from the centroid to the farthest vertex
    face_plane: np.ndarray    # (F,) plane index of every scene face, -1 if none


def extract_planes(scene, angle_bin_deg=3.0, offset_bin=0.3, min_area=4.0):
    """bin the opaque, non-ground triangles by (normal direction, plane offset); keep bins of area >= min_area."""
    tri = scene.triangles()
    cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(cr, axis=1)
    ok = (area > 1e-6) & (scene.materials != VEGETATION) & (scene.materials != GROUND)
    n = np.zeros_like(cr)
    n[ok] = cr[ok] / (2 * area[ok, None])
    # canonical orientation (planes reflect on both sides)
    flip = (n[:, 2] < -1e-9) | ((np.abs(n[:, 2]) <= 1e-9) & ((n[:, 1] < -1e-9) | ((np.abs(n[:, 1]) <= 1e-9) &
                                                                                 (n[:, 0] < 0))))
    n[flip] *= -1
    c = tri.mean(1)
    d = np.einsum('ij,ij->i', n, c)
    th = np.round(np.degrees(np.arccos(np.clip(n[:, 2], -1, 1))) / angle_bin_deg)
    ph = np.round(np.degrees(np.arctan2(n[:, 1], n[:, 0])) % 360 / angle_bin_deg) % round(360 / angle_bin_deg)
    ph = np.where(th == 0, 0, ph)
    key = np.c_[th, ph, np.round(d / offset_bin)].astype(np.int64)
    key[~ok] = np.iinfo(np.int64).min
    u, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    A = np.bincount(inv, weights=area * ok, minlength=len(u))
    keep = A >= min_area
    keep[np.all(u == np.iinfo(np.int64).min, axis=1)] = False
    idx = -np.ones(len(u), int)
    idx[keep] = np.arange(keep.sum())
    fp = np.where(ok, idx[inv], -1)
    P = keep.sum()
    if P == 0:
        z = np.zeros(0)
        return Planes(np.zeros((0, 3)), z, z, np.zeros(0, int), np.zeros((0, 3)), z, np.full(len(tri), -1))
    nn = np.zeros((P, 3))
    cc = np.zeros((P, 3))
    np.add.at(nn, fp[fp >= 0], n[fp >= 0] * area[fp >= 0, None])
    np.add.at(cc, fp[fp >= 0], c[fp >= 0] * area[fp >= 0, None])
    Ak = A[keep]
    nn /= np.linalg.norm(nn, axis=1, keepdims=True)
    cc /= Ak[:, None]
    dd = np.einsum('ij,ij->i', nn, cc)
    mat = np.zeros(P, int)
    for p in range(P):
        f = fp == p
        mat[p] = np.bincount(scene.materials[f], weights=area[f]).argmax()
    rad = np.zeros(P)
    vmax = np.linalg.norm(tri - c[:, None], axis=2).max(1)
    dist = np.linalg.norm(c - np.where(fp[:, None] >= 0, cc[np.maximum(fp, 0)], c), axis=1) + vmax
    np.maximum.at(rad, fp[fp >= 0], dist[fp >= 0])
    return Planes(nn, dd, Ak, mat, cc, rad, fp)


@dataclass
class Reflections:
    sat: np.ndarray           # index into the satellite list
    plane: np.ndarray         # plane index (-1: ground)
    material: np.ndarray
    point: np.ndarray         # (K, 3) reflection point
    excess: np.ndarray        # (K,) excess path [m]
    cos_inc: np.ndarray       # (K,) cosine of the incidence angle (from the normal)
    arrival: np.ndarray       # (K, 3) unit direction the echo arrives from
    foliage_m: np.ndarray     # (K,) foliage crossed on R->P->satellite

    def __len__(self):
        return len(self.sat)


def _empty():
    z = np.zeros(0)
    return Reflections(np.zeros(0, int), np.zeros(0, int), np.zeros(0, int), np.zeros((0, 3)), z, z, np.zeros((0, 3)),
                       z)


def specular(backend, planes, rx, s_dirs, max_dist=150.0, tol=0.6, eps=0.01, ground_z=None, min_el_arrival=-90.0):
    """single-bounce reflections from receiver rx (3,) for satellite directions s_dirs (S, 3)."""
    rx = np.asarray(rx, float)
    s = np.asarray(s_dirs, float)
    S = len(s)
    if len(planes.offset) == 0 and ground_z is None:
        return _empty()
    hd = planes.normal @ rx - planes.offset                           # signed distance of R to every plane
    near = (np.abs(hd) <= max_dist) & (np.linalg.norm(planes.centroid - rx, axis=1) - planes.radius <= max_dist)
    pidx = np.flatnonzero(near)
    n = planes.normal[pidx]
    side = np.sign(hd[pidx])
    sn = s @ n.T                                                       # (S, P)
    same = np.sign(sn) == side[None, :]
    si, pj = np.nonzero(same & (np.abs(sn) > 1e-6))
    if ground_z is not None:
        gi = np.flatnonzero(s[:, 2] > 0)
    else:
        gi = np.zeros(0, int)
    nrm = np.r_[n[pj], np.tile([0, 0, 1.0], (len(gi), 1))]
    d = np.r_[planes.offset[pidx][pj], np.full(len(gi), ground_z if ground_z is not None else 0.0)]
    sv = np.r_[s[si], s[gi]]
    sat = np.r_[si, gi]
    plane = np.r_[pidx[pj], np.full(len(gi), -1)]
    sdn = np.einsum('ij,ij->i', sv, nrm)
    u = sv - 2 * sdn[:, None] * nrm
    un = np.einsum('ij,ij->i', u, nrm)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (d - nrm @ rx) / un
    ok = np.isfinite(t) & (t > eps) & (t <= 3 * max_dist)
    ok &= np.degrees(np.arcsin(np.clip(u[:, 2], -1, 1))) >= min_el_arrival
    if not ok.any():
        return _empty()
    sat, plane, sv, u, t, nrm = sat[ok], plane[ok], sv[ok], u[ok], t[ok], nrm[ok]
    R = np.repeat(rx[None], len(t), 0)
    th, fh = backend.first_opaque(R, u)
    scene_mat = backend.scene.materials
    is_ground = plane < 0
    hit_ok = np.isfinite(th) & (np.abs(th - t) <= tol)
    fpl = np.where(fh >= 0, planes.face_plane[np.maximum(fh, 0)], -2)
    hit_ok &= np.where(is_ground, scene_mat[np.maximum(fh, 0)] == GROUND, fpl == plane)
    if not hit_ok.any():
        return _empty()
    keep = np.flatnonzero(hit_ok)
    P = rx + th[keep, None] * u[keep]
    sv2 = sv[keep]
    t2, _ = backend.first_opaque(P + eps * sv2 + eps * np.sign(np.einsum('ij,ij->i', sv2, nrm[keep]))[:, None] *
                                 nrm[keep], sv2)
    free = ~np.isfinite(t2)
    keep, P = keep[free], P[free]
    if len(keep) == 0:
        return _empty()
    tt = th[keep]
    uu = u[keep]
    sv3 = sv[keep]
    excess = tt * (1 - np.einsum('ij,ij->i', uu, sv3))
    cos_i = np.abs(np.einsum('ij,ij->i', sv3, nrm[keep]))
    fol = backend.foliage(np.repeat(rx[None], len(keep), 0), uu, tt) + \
        backend.foliage(P + eps * sv3, sv3, np.full(len(keep), np.inf))
    pm = planes.material if len(planes.material) else np.array([GROUND])
    mat = np.where(plane[keep] >= 0, pm[np.maximum(plane[keep], 0)], GROUND)
    return Reflections(sat[keep], plane[keep], mat, P, excess, cos_i, uu, fol)
