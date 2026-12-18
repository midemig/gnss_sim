"""Correction links (base -> rover): whether each RTCM message arrives, and when.

InternetLink: NTRIP over a mobile network. latency_mean_s + |N(0, latency_jitter_s)|, random loss, no coverage in
outage polygons (scene frame) or, with indoor_outage, under a roof of the scene.
RadioLink: UHF/ISM modem. P_rx = P_tx + G_tx + G_rx - [FSPL(1 m) + 10 n log10 d] - obstruction - foliage, with the
straight base->rover path ray cast in the scene (ITU-R P.2040 slab losses at the radio frequency of the buildings;
terrain surfaces are ignored; foliage by Weissberger at that frequency); delivered when P_rx + N(0, shadowing_db) >= sensitivity_dbm. No diffraction: an
obstructed path counts its penetration losses (pessimistic behind large buildings at long range, optimistic
around corners that diffraction would serve).
RadioLink(model='rays') replaces that budget by rays through the scene (radio.py): direct path with the same
penetration losses, ground reflection (two-ray) and single-bounce reflections on walls, free-space spreading. It
needs a scene: without one (no backend / materials) the log-distance model above is used.
Both: outage_windows [(t1, t2), ...] seconds since the first message (scripted cuts).
make_link(cfg, ...) builds the link described by the configuration (corrections.*) for the tools and the ROS node.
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
                 materials=None, model='log_distance', rays=None, base_antenna_height_m=2.0, **kw):
        super().__init__(**kw)
        self.model = 'log_distance'
        self.rays = None
        if model == 'rays' and backend is not None and materials is not None:
            from .radio import RadioRays
            self.rays = RadioRays(backend, materials, freq_mhz, tx_height_m=base_antenna_height_m, **(rays or {}))
            self.model = 'rays'
        elif model not in ('rays', 'log_distance'):
            raise ValueError('unknown radio model %s' % model)
        self.last = {}
        self.base = np.asarray(base_enu, float)
        self.f = freq_mhz
        self.ptx, self.gt, self.gr = tx_power_dbm, tx_gain_dbi, rx_gain_dbi
        self.n, self.sens, self.shadow, self.latency = path_loss_exponent, sensitivity_dbm, shadowing_db, latency_s
        self.backend = backend
        self.mt = MaterialTable(materials, freq=freq_mhz * 1e6) if materials is not None else None
        self.veg = 0.45 * (freq_mhz / 1e3) ** 0.284

    def power(self, rx):
        """-> (received power [dBm] without shadowing, distance, obstruction [dB], foliage [dB]) at one position."""
        if self.rays is not None:
            r = self.rays.gain(self.base, np.asarray(rx, float)[None])
            self.last = dict(direct_db=float(r['direct_db'][0]), walls_db=float(r['walls_db'][0]),
                             n_wall_reflections=int(r['n_walls'][0]), ground_factor_db=float(r['ground_factor_db'][0]))
            return (self.ptx + self.gt + self.gr + float(r['gain_db'][0]), float(r['distance_m'][0]),
                    float(r['obstruction_db'][0]), float(r['foliage_db'][0]))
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

    def power_map(self, points):
        """received power [dBm] without shadowing at many positions (N, 3) -> dict of (N,) arrays: power_dbm,
        margin_db (over the sensitivity), distance_m, obstruction_db, foliage_db, and for the model rays direct_db,
        walls_db, n_walls, ground_factor_db, los."""
        pts = np.atleast_2d(np.asarray(points, float))
        if self.rays is not None:
            out = dict(self.rays.gain(self.base, pts))
            out['power_dbm'] = self.ptx + self.gt + self.gr + out.pop('gain_db')
        else:                                   # power() of every point, vectorised
            d = np.maximum(1.0, np.linalg.norm(pts - self.base, axis=1))
            lam = 299792458.0 / (self.f * 1e6)
            obst = fol = np.zeros(len(pts))
            if self.backend is not None and self.mt is not None:
                from .radio import segment_loss
                if not hasattr(self, '_nrm'):
                    self._nrm = self.backend.scene.normals()
                obst, fol = segment_loss(self.backend, self.mt, self.veg, self._nrm,
                                         np.repeat(self.base[None], len(pts), 0), pts)
            p = self.ptx + self.gt + self.gr - 20 * np.log10(4 * np.pi / lam) - 10 * self.n * np.log10(d) - obst - fol
            out = dict(power_dbm=p, distance_m=d, obstruction_db=obst, foliage_db=fol, los=(obst + fol) == 0)
        out['margin_db'] = out['power_dbm'] - self.sens
        return out

    def _decide(self, t, rx):
        if rx is None:
            return False, 0.0, dict(cause='no rover pose')
        p, d, obst, fol = self.power(np.asarray(rx, float))
        margin = p - self.sens + self.rng.normal(0, self.shadow)
        info = dict(power_dbm=p, distance_m=d, obstruction_db=obst, foliage_db=fol, margin_db=margin)
        if self.rays is not None:
            info.update(self.last)
        if margin < 0:
            info['cause'] = 'radio below sensitivity'
            return False, 0.0, info
        return True, self.latency, info


def base_antenna_enu(cfg, frame):
    """the radio antenna of the base in the scene frame: corrections.base (lat, lon, h: the foot of the mast) plus
    corrections.radio.base_antenna_height_m."""
    c = cfg['corrections']
    b = c['base']
    return frame.geodetic2enu(b['lat'], b['lon'], b['h']) + np.array([0.0, 0.0, c['radio']['base_antenna_height_m']])


def make_link(cfg, frame=None, backend=None, mode=None, seed=None, **overrides):
    """the correction link of the configuration (corrections.link, or mode): internet | radio | none.
    overrides: keyword arguments of the link class that replace the configured ones."""
    c = cfg['corrections']
    mode = mode or c['link']
    seed = cfg['seed'] if seed is None else seed
    win = [tuple(w) for w in c.get('outage_windows') or []]
    if mode == 'internet':
        i = c['internet']
        kw = dict(latency_mean_s=i['latency_mean_s'], latency_jitter_s=i['latency_jitter_s'],
                  loss_probability=i['loss_probability'], outage_polygons=i.get('outage_polygons') or (),
                  indoor_outage=i['indoor_outage'], backend=backend, outage_windows=win, seed=seed)
        kw.update(overrides)
        return InternetLink(**kw)
    if mode == 'radio':
        if frame is None:
            from .frames import LocalFrame
            frame = LocalFrame(cfg['origin']['lat'], cfg['origin']['lon'], cfg['origin']['h'])
        r = c['radio']
        kw = dict(base_enu=base_antenna_enu(cfg, frame), freq_mhz=r['freq_mhz'], tx_power_dbm=r['tx_power_dbm'],
                  tx_gain_dbi=r['tx_gain_dbi'], rx_gain_dbi=r['rx_gain_dbi'], path_loss_exponent=r['path_loss_exponent'],
                  sensitivity_dbm=r['sensitivity_dbm'], shadowing_db=r['shadowing_db'], latency_s=r['latency_s'],
                  backend=backend, materials=cfg['materials'], model=r.get('model', 'log_distance'),
                  rays=dict(r.get('rays') or {}), base_antenna_height_m=r['base_antenna_height_m'],
                  outage_windows=win, seed=seed)
        kw.update(overrides)
        return RadioLink(**kw)
    if mode in ('none', 'off'):
        return PassLink(outage_windows=win, seed=seed)
    raise ValueError('unknown correction link %s' % mode)
