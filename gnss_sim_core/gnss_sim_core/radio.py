"""Radio link budget through the scene with rays: the UHF/ISM modem that carries the RTK corrections from a base
inside the scene to the rover (links.RadioLink, model 'rays'). Same scene, materials and ray caster as the satellites.

Paths between the base antenna T and the rover antenna R (all in the scene's ENU frame):

  direct      the straight segment T-R. Every opaque surface it crosses adds its ITU-R P.2040 slab loss at the radio
              frequency (materials.penetration_db, the thickness of the material in the configuration) and every
              metre of foliage 0.45 f[GHz]^0.284 dB (Weissberger). Terrain (material ground) is not an obstacle:
              diffraction over terrain is not modelled.
  ground      the reflection on the ground between both antennas (two-ray model). h_t and h_r are the heights of
              the antennas over the first surface below each of them (ray cast downwards); the ground between them
              is the plane through both points. Path difference D = sqrt(d_h^2 + (h_t + h_r)^2) -
              sqrt(d_h^2 + (h_t - h_r)^2), Fresnel coefficient of the ground material (ITU-R P.2040) at the grazing
              angle for the antenna polarisation. It is added COHERENTLY to the direct path: beyond the breakpoint
              4 h_t h_r / lambda both cancel and the power falls with d^4, the dominant effect for low antennas.
              The two legs of the reflected path are ray cast like the direct one (walls in between attenuate it).
  walls       single-bounce specular reflections on the vertical planes of the scene (reflection.extract_planes:
              facades of at least min_plane_area_m2), by the image method: T' = mirror image of T in the plane, the
              reflection point P is where the segment T'-R crosses it. P must be on a real wall and seen from the
              rover without obstacles (the first surface hit from R towards P is that wall); the leg P-T is ray cast
              like the direct path (losses of what it crosses). Amplitude: Fresnel coefficient of the wall material
              at the incidence angle (TE for vertical polarisation on a vertical wall) and free-space spreading over
              the unfolded length |T'-R|. Each wall path carries its own ground reflection (the wall + ground double
              bounce has the same unfolded geometry), applied as the two-ray factor of its length.

Received power = P_tx + G_tx + G_rx + 10 log10( g_direct + sum g_wall ), g = (lambda / (4 pi d))^2 x losses x
two-ray factor: the direct path and its ground reflection add as fields (coherent), the wall paths add as POWERS.

ASSUMPTIONS and limits (none of this is calibrated: there is no recording of the radio link):
  - free-space spreading (exponent 2) on every ray: the empirical exponent of the log-distance model is not used;
  - wall paths are added in power: the scene is accurate to decimetres, the wavelength is 0.35 m at 868 MHz, so
    their phase is unknown; the result is the mean power, not the fast fading (links.RadioLink keeps shadowing_db
    as a random term for that and for everything not modelled);
  - smooth, homogeneous, infinite surfaces (Fresnel half-space): no scattering by roughness, windows or balconies
    (roughness_loss_db adds a fixed loss per wall reflection), no finite-size (Fresnel zone) effects;
  - NO diffraction (roof tops, building corners): behind a building only the paths through it (penetration) and
    the reflections remain; real coverage around corners is better than modelled, and worse through deep buildings
    where each wall is taken with a single nominal thickness;
  - one bounce on walls (plus the ground): no street canyon wave guiding by multiple bounces;
  - the ground is the first surface below each antenna and flat between them; isotropic antennas of constant gain
    (no elevation pattern), same polarisation at both ends; vegetation only attenuates (no scattering);
  - without a surface below the rover, default_rover_height_m; below the base, tx_height_m.
"""
import numpy as np

from .constants import C
from .materials import MaterialTable, complex_permittivity, fresnel
from .reflection import extract_planes
from .scene import GROUND

WALL_MAX_NZ = 0.3          # planes with |n_z| below this are walls


def segment_loss(backend, mt, veg_db_per_m, normals, a, b):
    """penetration [dB] and foliage [dB] of the segments a (M, 3) -> b (M, 3): every opaque surface crossed with
    its slab loss (mt: MaterialTable at the radio frequency) at the incidence angle; terrain is not an obstacle."""
    a, b = np.atleast_2d(np.asarray(a, float)), np.atleast_2d(np.asarray(b, float))
    v = b - a
    d = np.linalg.norm(v, axis=1)
    obst = np.zeros(len(a))
    ok = d > 1e-6
    if not ok.any():
        return obst, obst.copy()
    idx = np.flatnonzero(ok)
    u = v[ok] / d[ok, None]
    hits = backend.opaque_hits(a[ok], u)
    cnt = np.array([len(h[0]) for h in hits], int)
    if cnt.sum():
        ray = np.repeat(np.arange(len(hits)), cnt)
        t = np.concatenate([h[0] for h in hits])
        f = np.concatenate([h[1] for h in hits]).astype(int)
        mats = backend.scene.materials[f]
        keep = (t < d[idx][ray]) & (mats != GROUND)
        ray, f, mats = ray[keep], f[keep], mats[keep]
        cosi = np.abs(np.einsum('ij,ij->i', normals[f], u[ray]))
        loss = np.zeros(len(ray))
        for m in np.unique(mats):
            k = mats == m
            loss[k] = mt.penetration_db(m, cosi[k])
        np.add.at(obst, idx[ray], loss)
    fol = np.zeros(len(a))
    fol[ok] = veg_db_per_m * backend.foliage(a[ok], u, d[ok])
    return obst, fol


class RadioRays:
    def __init__(self, backend, materials, freq_mhz=868.0, ground_reflection=True, wall_reflections=True,
                 polarization='vertical', max_reflection_path_m=600.0, min_plane_area_m2=4.0, roughness_loss_db=0.0,
                 default_rover_height_m=1.0, tx_height_m=2.0, planes=None):
        self.backend = backend
        self.scene = backend.scene
        self.freq = freq_mhz * 1e6
        self.lam = C / self.freq
        self.mt = MaterialTable(materials, freq=self.freq)
        self.veg = 0.45 * (freq_mhz / 1e3) ** 0.284            # Weissberger [dB/m]
        self.ground, self.walls = bool(ground_reflection), bool(wall_reflections)
        self.vertical = polarization != 'horizontal'
        self.max_path = float(max_reflection_path_m)
        self.rough = float(roughness_loss_db)
        self.h_rx0, self.h_tx0 = float(default_rover_height_m), float(tx_height_m)
        self._nrm = self.scene.normals()
        self.planes = None
        if self.walls:
            pl = planes if planes is not None else extract_planes(self.scene, min_area=min_plane_area_m2)
            self.planes = pl
            self.wall_ids = np.flatnonzero(np.abs(pl.normal[:, 2]) < WALL_MAX_NZ) if len(pl.offset) else np.zeros(0, int)
        self._eps_ground = complex_permittivity('ground', self.freq)

    # ------------------------------------------------------------------ pieces
    def segment_loss(self, a, b):
        return segment_loss(self.backend, self.mt, self.veg, self._nrm, a, b)

    def _below(self, p, default):
        """height over the first surface below each point and that surface's material (-1: none)."""
        p = np.atleast_2d(p)
        t, f = self.backend.first_opaque(p, np.tile([0.0, 0.0, -1.0], (len(p), 1)))
        hit = np.isfinite(t)
        return np.where(hit, np.maximum(t, 0.05), default), np.where(hit, self.scene.materials[np.maximum(f, 0)], -1)

    def _gamma(self, eps, cos_i, wall):
        """linear polarisation: vertical E is TM on the (horizontal) ground and TE on a vertical wall."""
        te, tm = fresnel(eps, cos_i)
        return (te if wall else tm) if self.vertical else (tm if wall else te)

    def _eps(self, mats):
        """complex permittivity per material id (ground when the material has none: -1, vegetation)."""
        out = np.full(len(mats), self._eps_ground, complex)
        for m in np.unique(mats):
            e = self.mt.eps(m) if m >= 0 else None
            if e is not None:
                out[mats == m] = e
        return out

    def _two_ray(self, d_h, dz, h_t, h_r, eps_g, a_direct=1.0, a_ground=1.0):
        """|a_direct + Gamma (d / d_g) a_ground exp(-j k D)|^2 for horizontal distance d_h, height difference dz."""
        d = np.sqrt(d_h ** 2 + dz ** 2)
        if not self.ground:
            return np.asarray(a_direct, float) ** 2 * np.ones_like(d)
        d_g = np.sqrt(d_h ** 2 + (h_t + h_r) ** 2)
        d_d = np.sqrt(d_h ** 2 + (h_t - h_r) ** 2)
        gam = self._gamma(eps_g, np.clip((h_t + h_r) / np.maximum(d_g, 1e-6), 0, 1), wall=False)
        ph = np.exp(-2j * np.pi * (d_g - d_d) / self.lam)
        return np.abs(a_direct + gam * (d / np.maximum(d_g, 1e-6)) * a_ground * ph) ** 2

    # ------------------------------------------------------------------ link budget
    def gain(self, tx, rx):
        """path gain of every rover position rx (N, 3) for the base antenna tx (3,).
        -> dict of (N,) arrays: gain_db (all paths, to add to P_tx + G_tx + G_rx), direct_db (direct + ground),
        walls_db (the wall paths alone, -inf if none), n_walls, obstruction_db / foliage_db (direct path),
        ground_factor_db (two-ray factor of the direct path), distance_m, los (direct path free)."""
        tx = np.asarray(tx, float)
        rx = np.atleast_2d(np.asarray(rx, float))
        n = len(rx)
        v = rx - tx
        d = np.maximum(np.linalg.norm(v, axis=1), 1.0)
        d_h = np.hypot(v[:, 0], v[:, 1])
        obst, fol = self.segment_loss(np.repeat(tx[None], n, 0), rx)
        a_d = 10 ** (-(obst + fol) / 20)
        h_t = float(self._below(tx, self.h_tx0)[0][0])
        h_r, m_r = self._below(rx, self.h_rx0)
        eps_g = self._eps(np.where(m_r == GROUND, -1, m_r))
        a_g = np.zeros(n)
        if self.ground:
            # specular point on the plane through the ground points below both antennas
            f = h_t / (h_t + h_r)
            g = tx + f[:, None] * v
            g[:, 2] = (tx[2] - h_t) + f * ((rx[:, 2] - h_r) - (tx[2] - h_t)) + 0.02
            o1, f1 = self.segment_loss(np.repeat(tx[None], n, 0), g)
            o2, f2 = self.segment_loss(g, rx)
            a_g = 10 ** (-(o1 + f1 + o2 + f2) / 20)
        fs = (self.lam / (4 * np.pi * d)) ** 2
        tr = self._two_ray(d_h, v[:, 2], h_t, h_r, eps_g, a_d, a_g)
        g_direct = fs * tr
        g_walls, n_walls = self._wall_paths(tx, rx, h_t, h_r, eps_g)
        with np.errstate(divide='ignore'):
            out = dict(gain_db=10 * np.log10(g_direct + g_walls), direct_db=10 * np.log10(g_direct),
                       walls_db=10 * np.log10(g_walls), ground_factor_db=10 * np.log10(tr / np.maximum(a_d ** 2, 1e-300)))
        out.update(n_walls=n_walls, obstruction_db=obst, foliage_db=fol, distance_m=d, los=(obst + fol) == 0,
                   h_tx_m=np.full(n, h_t), h_rx_m=h_r)
        return out

    def _wall_paths(self, tx, rx, h_t, h_r, eps_g, tol=0.5, eps=0.02, chunk=4_000_000):
        n = len(rx)
        g = np.zeros(n)
        cnt = np.zeros(n, int)
        if not self.walls or len(self.wall_ids) == 0:
            return g, cnt
        pl = self.planes
        ids = self.wall_ids
        nrm, off = pl.normal[ids], pl.offset[ids]
        s_t = nrm @ tx - off                                         # (P,) signed distance of the base
        img = tx[None] - 2 * s_t[:, None] * nrm                      # (P, 3) images of the base
        step = max(1, chunk // max(len(ids), 1))
        ci, cp = [], []
        for a in range(0, n, step):
            R = rx[a:a + step]
            s_r = R @ nrm.T - off[None]                              # (n, P)
            same = (s_r * s_t[None] > 0) & (np.abs(s_t)[None] > eps) & (np.abs(s_r) > eps)
            i, p = np.nonzero(same)
            if len(i) == 0:
                continue
            L = np.linalg.norm(img[p] - R[i], axis=1)
            w = s_r[i, p] / (s_r[i, p] + s_t[p])
            P = R[i] + w[:, None] * (img[p] - R[i])
            k = (L <= self.max_path) & (np.linalg.norm(P - pl.centroid[ids[p]], axis=1) <= pl.radius[ids[p]])
            ci.append(i[k] + a)
            cp.append(p[k])
        if not ci:
            return g, cnt
        i, p = np.concatenate(ci), np.concatenate(cp)
        if len(i) == 0:
            return g, cnt
        R = rx[i]
        to = img[p] - R
        L = np.linalg.norm(to, axis=1)
        u = to / L[:, None]
        s_r = np.einsum('ij,ij->i', nrm[p], R) - off[p]
        t_p = L * s_r / (s_r + s_t[p])                               # distance from the rover to the reflection point
        th, fh = self.backend.first_opaque(R, u)
        ok = np.isfinite(th) & (np.abs(th - t_p) <= tol)
        ok &= pl.face_plane[np.maximum(fh, 0)] == ids[p]
        if not ok.any():
            return g, cnt
        i, p, R, u, L, t_p = i[ok], p[ok], R[ok], u[ok], L[ok], t_p[ok]
        P = R + t_p[:, None] * u
        side = np.sign(s_t[p])[:, None] * nrm[p]                     # normal towards the base and the rover
        obst, fol = self.segment_loss(P + eps * side, np.repeat(tx[None], len(P), 0))
        fol = fol + self.veg * self.backend.foliage(R, u, t_p)
        cos_i = np.abs(np.einsum('ij,ij->i', nrm[p], u))
        gam = np.abs(self._gamma(self._eps(pl.material[ids[p]]), cos_i, wall=True))
        dz = tx[2] - R[:, 2]
        l_h = np.sqrt(np.maximum(L ** 2 - dz ** 2, 0.0))
        tr = self._two_ray(l_h, dz, h_t, h_r[i], eps_g[i])
        gw = (self.lam / (4 * np.pi * np.maximum(L, 1.0))) ** 2 * gam ** 2 * 10 ** (-(obst + fol + self.rough) / 10) * tr
        np.add.at(g, i, gw)
        np.add.at(cnt, i, (gw > 0).astype(int))
        return g, cnt
