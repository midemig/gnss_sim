"""Correction links (base -> rover): whether each RTCM message arrives, and when.

InternetLink: NTRIP over a mobile network. latency_mean_s + |N(0, latency_jitter_s)|, random loss, no coverage in
outage polygons (scene frame) or, with indoor_outage, under a roof of the scene.
RadioLink: UHF/ISM modem. P_rx = P_tx + G_tx + G_rx - [FSPL(1 m) + 10 n log10 d] - obstruction - foliage, with the
straight base->rover path ray cast in the scene (ITU-R P.2040 slab losses at the radio frequency of the buildings;
terrain surfaces are ignored; foliage by Weissberger at that frequency); delivered when P_rx + N(0, shadowing_db) >= sensitivity_dbm. No diffraction: an
obstructed path counts its penetration losses (pessimistic behind large buildings at long range, optimistic
around corners that diffraction would serve).
Both: outage_windows [(t1, t2), ...] seconds since the first message (scripted cuts).
"""
import numpy as np

from .materials import MaterialTable
from .pointcloud import point_in_polygon
from .scene import GROUND


class Link:
    def __init__(self, outage_windows=(), seed=0):
        self.windows = list(outage_windows)
        self.rng = np.random.default_rng([int(seed), 13])
        self.t0 = None

    def decide(self, t, rover_enu):
        """-> (delivered, delay_s, info)"""
        if self.t0 is None:
            self.t0 = t
        if any(a <= t - self.t0 <= b for a, b in self.windows):
            return False, 0.0, dict(cause='outage window')
        return self._decide(t, rover_enu)


class PassLink(Link):
    def _decide(self, t, rover_enu):
        return True, 0.0, {}


class InternetLink(Link):
    def __init__(self, latency_mean_s=0.3, latency_jitter_s=0.1, loss_probability=0.01, outage_polygons=(),
                 indoor_outage=True, backend=None, **kw):
        super().__init__(**kw)
        self.lat, self.jit, self.loss = latency_mean_s, latency_jitter_s, loss_probability
        self.polys = [np.asarray(p, float).reshape(-1, 2) for p in outage_polygons]
        self.indoor = indoor_outage
        self.backend = backend

    def _decide(self, t, rx):
        if rx is not None:
            if any(point_in_polygon(np.asarray(rx)[None, :2], z)[0] for z in self.polys):
                return False, 0.0, dict(cause='no coverage (zone)')
            if self.indoor and self.backend is not None and \
                    np.isfinite(self.backend.first_opaque(np.asarray(rx)[None], np.array([[0, 0, 1.0]]))[0][0]):
                return False, 0.0, dict(cause='no coverage (indoor)')
        if self.rng.random() < self.loss:
            return False, 0.0, dict(cause='random loss')
        return True, self.lat + abs(self.rng.normal(0, self.jit)), {}


class RadioLink(Link):
    def __init__(self, base_enu, freq_mhz=868.0, tx_power_dbm=27.0, tx_gain_dbi=2.0, rx_gain_dbi=2.0,
                 path_loss_exponent=2.7, sensitivity_dbm=-110.0, shadowing_db=4.0, latency_s=0.05, backend=None,
                 materials=None, **kw):
        super().__init__(**kw)
        self.base = np.asarray(base_enu, float)
        self.f = freq_mhz
        self.ptx, self.gt, self.gr = tx_power_dbm, tx_gain_dbi, rx_gain_dbi
        self.n, self.sens, self.shadow, self.latency = path_loss_exponent, sensitivity_dbm, shadowing_db, latency_s
        self.backend = backend
        self.mt = MaterialTable(materials, freq=freq_mhz * 1e6) if materials is not None else None
        self.veg = 0.45 * (freq_mhz / 1e3) ** 0.284

    def power(self, rx):
        d = max(1.0, float(np.linalg.norm(rx - self.base)))
        lam = 299792458.0 / (self.f * 1e6)
        loss = 20 * np.log10(4 * np.pi / lam) + 10 * self.n * np.log10(d)
        obst = fol = 0.0
        if self.backend is not None and self.mt is not None:
            u = (rx - self.base) / d
            t, f = self.backend.opaque_hits(self.base[None], u[None])[0]
            nrm = self.backend.scene.normals()
            mats = self.backend.scene.materials
            for ti, fi in zip(t, f):
                if ti >= d:
                    break
                if mats[fi] == GROUND:        # grazing terrain hits: diffraction over terrain is not modelled
                    continue
                obst += float(self.mt.penetration_db(mats[fi], abs(nrm[fi] @ u)))
            fol = self.veg * float(self.backend.foliage(self.base[None], u[None], np.array([d]))[0])
        return self.ptx + self.gt + self.gr - loss - obst - fol, d, obst, fol

    def _decide(self, t, rx):
        if rx is None:
            return False, 0.0, dict(cause='no rover pose')
        p, d, obst, fol = self.power(np.asarray(rx, float))
        margin = p - self.sens + self.rng.normal(0, self.shadow)
        info = dict(power_dbm=p, distance_m=d, obstruction_db=obst, foliage_db=fol, margin_db=margin)
        if margin < 0:
            info['cause'] = 'radio below sensitivity'
            return False, 0.0, info
        return True, self.latency, info
