"""Phase 1 simulator: satellite geometry, visibility, atmosphere, nominal C/N0 and DOP per epoch."""
from dataclasses import dataclass, field

import numpy as np

from . import atmosphere as atm
from .config import load_config
from .constants import carrier_frequency
from .dop import dop
from .ephemeris import Ephemerides
from .frames import LocalFrame, az_el
from .raycast import make_backend
from .rinex import NavData
from .timeconv import day_of_year, gps_to_week_tow, unix_to_gps
from .visibility import ATTENUATED, BELOW_MASK, LOS, RayCache, classify


@dataclass
class EpochResult:
    t_unix: float
    t_gps: float
    rx_enu: np.ndarray
    prn: np.ndarray                 # 'G05', ...
    az: np.ndarray                  # deg
    el: np.ndarray                  # deg
    state: np.ndarray               # visibility.LOS / BLOCKED / ATTENUATED / BELOW_MASK
    foliage_m: np.ndarray
    block_material: np.ndarray      # material id of the blocking triangle, -1 if none
    cn0_nominal: np.ndarray         # dB-Hz, unobstructed
    iono_m: np.ndarray              # modelled slant delays (full)
    tropo_m: np.ndarray
    iono_residual_m: np.ndarray     # left after the receiver's own model correction
    tropo_residual_m: np.ndarray
    usable: np.ndarray              # bool
    dop: dict = field(default_factory=dict)

    @property
    def n_usable(self):
        return int(self.usable.sum())

    def table(self):
        """list of dicts, one per satellite above the horizon."""
        rows = []
        for i in np.flatnonzero(self.el > 0):
            rows.append(dict(prn=str(self.prn[i]), az=float(self.az[i]), el=float(self.el[i]),
                             state=int(self.state[i]), foliage_m=float(self.foliage_m[i]),
                             cn0_nominal=float(self.cn0_nominal[i]), usable=bool(self.usable[i])))
        return rows


class GnssSimulator:
    def __init__(self, cfg=None, scene=None, nav=None, backend=None):
        self.cfg = cfg if isinstance(cfg, dict) else load_config(cfg)
        c = self.cfg
        self.frame = LocalFrame(c['origin']['lat'], c['origin']['lon'], c['origin']['h'])
        self.nav = nav if nav is not None else NavData.from_files(c['ephemeris']['rinex'])
        self.eph = Ephemerides(self.nav, systems=c['constellations'], max_age=c['ephemeris'].get('max_age_s'))
        self.prns = np.array(self.eph.satellites)
        self.systems = np.array([p[0] for p in self.prns])
        glo = self.nav.glonass_channels()
        self.freq = np.array([carrier_frequency(p[0], glo.get(p, 0)) for p in self.prns])
        self.klob = self.nav.klobuchar()
        self.scene = scene
        if backend is None and scene is not None and len(scene):
            backend = make_backend(scene, c['visibility']['ray_backend'])
        self.backend = backend
        vc = c['visibility']['cache']
        self.cache = RayCache(vc['position_resolution_m'], vc['direction_resolution_deg']) if vc['enabled'] else None
        tab = c['receiver']['cn0_nominal']
        self._cn0_el = np.asarray(tab['elevation_deg'], float)
        self._cn0_val = np.asarray(tab['cn0_dbhz'], float)
        self.leap = c['time']['leap_seconds']
        self._sky_t = None

    # ------------------------------------------------------------------ geometry
    def sky(self, t_gps):
        """satellite ECEF positions (S, 3) and clocks at reception time t_gps, light time from the frame origin.
        Memoised for the last epoch (grid maps evaluate one epoch at many positions)."""
        if self._sky_t != t_gps:
            self._sky = self.eph.at_reception(t_gps, self.frame.origin_ecef, list(self.prns))
            self._sky_t = t_gps
        return self._sky

    def cn0_nominal(self, el):
        return np.interp(el, self._cn0_el, self._cn0_val)

    def directions(self, rx_enu, sat_ecef):
        return self.frame.directions(rx_enu, sat_ecef)

    # ------------------------------------------------------------------ one epoch
    def epoch(self, t_unix, rx_enu, compute_atmosphere=True):
        c = self.cfg
        t_gps = float(unix_to_gps(t_unix, self.leap))
        rx = np.asarray(rx_enu, float)
        sat, _ = self.sky(t_gps)
        ok = np.all(np.isfinite(sat), axis=1)
        prns, sys, freq = self.prns[ok], self.systems[ok], self.freq[ok]
        u = self.directions(rx, sat[ok])
        az, el = az_el(u)
        mask = c['visibility']['min_elevation_deg']
        n = len(prns)
        if self.backend is not None:
            rxs = np.repeat(rx[None], n, 0)
            off = c['visibility']['ray_origin_offset_m']
            if self.cache is not None:
                st, fol, face, _ = self.cache.classify(self.backend, rxs, u, prns, az, el, mask, off)
            else:
                st, fol, face, _ = classify(self.backend, rxs, u, el, mask, off)
        else:
            st = np.where(el >= mask, LOS, BELOW_MASK).astype(np.int8)
            fol = np.zeros(n)
            face = np.full(n, -1)
        bmat = np.where(face >= 0, self.scene.materials[np.maximum(face, 0)], -1) if self.scene is not None \
            else np.full(n, -1)
        usable = ((st == LOS) | ((st == ATTENUATED) & c['visibility']['attenuated_usable'])) & \
            (el >= c['elevation_mask_deg'])
        iono = np.zeros(n)
        tropo = np.zeros(n)
        if compute_atmosphere:
            lat, lon, h = self.frame.enu2geodetic(rx)
            if self.klob is not None:
                _, tow = gps_to_week_tow(t_gps)
                iono = atm.klobuchar(lat, lon, az, np.maximum(el, 0), tow, self.klob[0], self.klob[1], freq)
            ra = c['receiver']['atmosphere']
            tropo = atm.tropo_slant(np.maximum(el, 0.5), lat, h, day_of_year(t_gps), ra['rel_humidity'])
        ra = c['receiver']['atmosphere']
        d = dop(u[usable], sys[usable], c['receiver']['clock_per_system'])
        return EpochResult(float(t_unix), t_gps, rx, prns, az, el, st, fol, bmat, self.cn0_nominal(el), iono, tropo,
                           iono * ra['iono_residual_fraction'], tropo * ra['tropo_residual_fraction'], usable, d)

    def run(self, t_unix, rx_enu, **kw):
        return [self.epoch(t, p, **kw) for t, p in zip(np.atleast_1d(t_unix), np.atleast_2d(rx_enu))]

    # ------------------------------------------------------------------ maps
    def grid(self, t_unix, xs, ys, z_of_xy, systems_dop=True):
        """visible satellites and HDOP on a grid at one time. z_of_xy: scalar height or f(x, y) -> z (ENU).
        -> (n_usable (ny, nx), hdop (ny, nx))."""
        c = self.cfg
        t_gps = float(unix_to_gps(t_unix, self.leap))
        sat, _ = self.sky(t_gps)
        ok = np.all(np.isfinite(sat), axis=1)
        prns, sys = self.prns[ok], self.systems[ok]
        X, Y = np.meshgrid(xs, ys)
        Z = z_of_xy(X, Y) if callable(z_of_xy) else np.full_like(X, float(z_of_xy))
        P = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
        # one direction set for the whole grid (the satellites are ~2e7 m away: < 1e-3 deg over a campus)
        u = self.directions(P.mean(0), sat[ok])
        az, el = az_el(u)
        S = len(u)
        rx = np.repeat(P, S, 0)
        dirs = np.tile(u, (len(P), 1))
        els = np.tile(el, len(P))
        valid = np.isfinite(P[:, 2])
        if self.backend is not None:
            st, _, _, _ = classify(self.backend, np.nan_to_num(rx), dirs, els, c['elevation_mask_deg'],
                                   c['visibility']['ray_origin_offset_m'])
        else:
            st = np.where(els >= c['elevation_mask_deg'], LOS, BELOW_MASK)
        st = st.reshape(len(P), S)
        use = ((st == LOS) | ((st == ATTENUATED) & c['visibility']['attenuated_usable']))
        nvis = use.sum(1).astype(float)
        hd = np.full(len(P), np.nan)
        for i in range(len(P)):
            if valid[i] and use[i].sum() >= 4:
                hd[i] = dop(u[use[i]], sys[use[i]] if systems_dop else None, c['receiver']['clock_per_system'])['hdop']
        nvis[~valid] = np.nan
        return nvis.reshape(X.shape), hd.reshape(X.shape)
