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
        rin = c['ephemeris'].get('rinex')
        self.auto_eph = None
        if nav is None and (not rin or rin == 'auto'):
            # default: the broadcast ephemerides of the simulated date, downloaded on the first epoch
            from .ephemeris_provider import AutoEphemeris
            self.auto_eph = AutoEphemeris(c['ephemeris'].get('cache_dir'), c['ephemeris'].get('refresh_s', 300.0),
                                          extrapolate_future=c['ephemeris'].get('extrapolate_future', True))
            self._set_nav(NavData())
        else:
            self._set_nav(nav if nav is not None else NavData.from_files(rin))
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
        self.atmos = None             # AtmosphereModel of the session (lazy)
        self._precise = {}            # day -> PreciseOrbitClock or None (ephemeris.truth: precise)

    def _set_nav(self, nav):
        c = self.cfg
        self.nav = nav
        self.eph = Ephemerides(nav, systems=c['constellations'], max_age=c['ephemeris'].get('max_age_s'),
                               time_shift=self.auto_eph.shift if self.auto_eph is not None else None)
        self.prns = np.array(self.eph.satellites, dtype='U3')
        self.systems = np.array([p[0] for p in self.prns], dtype='U1')
        glo = nav.glonass_channels()
        self.freq = np.array([carrier_frequency(p[0], glo.get(p, 0)) for p in self.prns], dtype=float)
        self.klob = nav.klobuchar()
        self._sky_t = None

    def ensure_ephemeris(self, t_gps):
        """automatic mode: load / refresh the broadcast ephemerides covering t_gps."""
        if self.auto_eph is None:
            return
        glo = [r['toe_gps'] for p, rs in self.nav.records.items() if p[0] == 'R' for r in rs]
        nav, _ = self.auto_eph.load(t_gps, max(glo) if glo else None)
        if nav is not None:
            self._set_nav(nav)

    # ------------------------------------------------------------------ geometry
    def sky(self, t_gps):
        """satellite ECEF positions (S, 3) and clocks at reception time t_gps, light time from the frame origin.
        Memoised for the last epoch (grid maps evaluate one epoch at many positions)."""
        if self.auto_eph is not None and self._sky_t != t_gps:
            self.ensure_ephemeris(t_gps)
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
        ra = c['receiver']['atmosphere']
        iono_res = np.zeros(n)
        tropo_res = np.zeros(n)
        if compute_atmosphere:
            lat, lon, h = self.frame.enu2geodetic(rx)
            _, tow = gps_to_week_tow(t_gps)
            doy = day_of_year(t_gps)
            if ra.get('model', 'physical') == 'fraction':          # legacy: residual = fraction of the model
                if self.klob is not None:
                    iono = atm.klobuchar(lat, lon, az, np.maximum(el, 0), tow, self.klob[0], self.klob[1], freq)
                tropo = atm.tropo_slant(np.maximum(el, 0.5), lat, h, doy, ra['rel_humidity'])
                iono_res, tropo_res = iono * ra['iono_residual_fraction'], tropo * ra['tropo_residual_fraction']
            else:                                                  # session atmosphere (truth) - receiver model
                if self.atmos is None:
                    from .atmosphere_state import AtmosphereModel
                    self.atmos = AtmosphereModel(c, self.frame)
                iono, im = self.atmos.iono(t_unix, tow, lat, lon, az, el, freq, self.klob, ra)
                tropo, tm = self.atmos.tropo(t_unix, np.maximum(el, 0.5), lat, h, doy, ra)
                iono_res, tropo_res = iono - im, tropo - tm
        d = dop(u[usable], sys[usable], c['receiver']['clock_per_system'])
        return EpochResult(float(t_unix), t_gps, rx, prns, az, el, st, fol, bmat, self.cn0_nominal(el), iono, tropo,
                           iono_res, tropo_res, usable, d)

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


# ============================================================================ phase 2
@dataclass
class Measurement:
    epoch: EpochResult
    path: np.ndarray                # receiver.PATH_NAMES code per satellite
    direct_loss_db: np.ndarray
    n_reflections: np.ndarray
    cn0: np.ndarray                 # simulated C/N0 [dB-Hz] (nan if lost)
    tracked: np.ndarray
    used: np.ndarray
    code_error_m: np.ndarray        # DLL lock point (multipath / NLOS) [m]
    noise_m: np.ndarray
    atmosphere_m: np.ndarray        # residual iono + tropo
    sisre_m: np.ndarray
    sigma_m: np.ndarray             # thermal sigma at the simulated C/N0
    pseudorange: np.ndarray
    solution: object = None
    arrival: np.ndarray = None      # (S, 3) ENU direction the tracked signal arrives from (echo for NLOS)

    @property
    def total_error_m(self):
        return self.code_error_m + self.noise_m + self.atmosphere_m + self.sisre_m


def _measure(self, t_unix, rx_enu, ground_z=None, x0_enu=None):
    from . import dll as _dll
    from . import receiver as rcv
    from .materials import MaterialTable
    from .reflection import extract_planes, specular
    c = self.cfg
    rc = c['receiver']
    if not hasattr(self, '_mt'):
        self._mt = MaterialTable(c['materials'])
        rr = rc['reflections']
        self._planes = extract_planes(self.scene, min_area=rr['min_plane_area_m2']) \
            if (self.scene is not None and len(self.scene) and rr['enabled']) else None
        rng = np.random.default_rng(c['seed'])
        self._sisre = {}                    # per satellite, drawn on first use (prns can change in automatic mode)
        self._sisre_rng = rng
    ep = self.epoch(t_unix, rx_enu)
    rx = ep.rx_enu
    n = len(ep.prn)
    sat, _ = self.sky(ep.t_gps)
    ok = np.all(np.isfinite(sat), axis=1)
    sat = sat[ok]
    freq = self.freq[ok]
    systems = np.array([p[0] for p in ep.prn])
    u = self.directions(rx, sat)
    up = ep.el > 0
    # direct path losses
    loss = np.zeros(n)
    loss += self._mt.foliage_db_per_m() * ep.foliage_m
    blk = np.flatnonzero((ep.state == BLOCKED) & up)
    if len(blk) and self.backend is not None:
        hits = self.backend.opaque_hits(np.repeat(rx[None], len(blk), 0), u[blk])
        nrm = self.scene.normals()
        for i, (t, f) in zip(blk, hits):
            ci = np.abs(nrm[f] @ u[i])
            loss[i] += float(np.sum([self._mt.penetration_db(self.scene.materials[ff], cc) for ff, cc in zip(f, ci)]))
            if len(f):
                fol = self.backend.foliage(rx[None], u[i][None], np.array([np.inf]))[0]
                loss[i] += self._mt.foliage_db_per_m() * (fol - ep.foliage_m[i])
    # reflections
    refl = None
    if self._planes is not None and self.backend is not None and np.any(up):
        gz = ground_z if (rc['reflections']['ground'] and ground_z is not None) else None
        refl = specular(self.backend, self._planes, rx, u[up], rc['reflections']['max_distance_m'], ground_z=gz)
        refl_sat = np.flatnonzero(up)[refl.sat] if len(refl) else np.zeros(0, int)
    rng = np.random.default_rng([int(c['seed']), int(round(ep.t_gps * 1000)) % (2 ** 32)])
    out = {k: np.full(n, np.nan) for k in ('cn0', 'code', 'noise', 'sigma')}
    path = np.full(n, 4)
    arrival = u.copy()
    nref = np.zeros(n, int)
    tracked = np.zeros(n, bool)
    lam = C_LIGHT / freq
    corr_map = rc['dll']['correlator']
    for i in np.flatnonzero(up):
        sysi = systems[i]
        chip = C_LIGHT / rcv.CHIP_RATE[sysi]
        a0 = 0.0 if not np.isfinite(loss[i]) else 10 ** (-loss[i] / 20)
        if refl is not None and len(refl):
            k = np.flatnonzero(refl_sat == i)
            rd = dict(excess=refl.excess[k], arrival=refl.arrival[k], material=refl.material[k],
                      cos_inc=refl.cos_inc[k], foliage_m=refl.foliage_m[k])
            ak, dk, pk = rcv.path_amplitudes(self._mt, rc['antenna'], ep.el[i], rd, lam[i])
        else:
            ak = dk = pk = np.zeros(0)
        nref[i] = len(ak)
        amps = np.r_[a0, ak]
        delays = np.r_[0.0, dk / chip]
        phases = np.r_[0.0, pk]
        corr = _dll.CORRELATORS[corr_map.get(sysi, 'BPSK')]
        tau, mag = _dll.track(amps, delays, phases, rc['dll']['spacing_chips'], corr)
        if mag <= 0 or not np.isfinite(tau):
            continue
        cn0 = ep.cn0_nominal[i] + 20 * np.log10(mag)
        if cn0 < rc['tracking_threshold_dbhz']:
            continue
        tracked[i] = True
        out['cn0'][i] = cn0
        out['code'][i] = tau * chip
        sg = rcv.thermal_sigma_m(rc, cn0, sysi)
        out['sigma'][i] = sg
        out['noise'][i] = rng.normal(0, sg) if rc['thermal_noise'] else 0.0
        strongest_refl = len(ak) and ak.max() > a0
        if strongest_refl:
            path[i] = 2                                   # NLOS (or an echo stronger than the attenuated direct)
            arrival[i] = refl.arrival[k[int(np.argmax(ak))]]
        elif ep.state[i] != BLOCKED:
            path[i] = 1 if len(ak) else 0                 # LOS (possibly through foliage), with or without echoes
        else:
            path[i] = 3                                   # direct through walls/roofs
    atm = ep.iono_residual_m + ep.tropo_residual_m
    truth_mode = c['ephemeris'].get('truth', 'random')
    ure = {}
    if truth_mode == 'precise':
        day = int((ep.t_gps + 315964800 - 18) // 86400)
        if day not in self._precise:
            from .precise import PreciseOrbitClock
            self._precise[day] = PreciseOrbitClock.for_day(ep.t_gps, c['ephemeris'].get('precise_cache_dir'))
        pc = self._precise[day]
        if pc is not None:
            rx_e = self.frame.enu2ecef(rx)
            t_tx = ep.t_gps - 0.075
            for p in ep.prn:
                if p[0] != 'G':
                    continue
                sb, _ = self.eph.pos_clk(p, t_tx)
                v = pc.ure(p, t_tx, sb[0], self.eph.clock_poly(p, t_tx), rx_e) if np.all(np.isfinite(sb)) else None
                if v is not None:
                    ure[p] = v
    for p in ep.prn:
        if p not in self._sisre:
            self._sisre[p] = np.random.default_rng([int(c['seed']), sum(ord(ch) * 131 ** k for k, ch in
                                                                       enumerate(p))]).normal(0, rc['sisre_m'])
    sis = np.array([ure.get(p, self._sisre[p]) for p in ep.prn])
    used = tracked & (ep.el >= c['elevation_mask_deg']) & (np.nan_to_num(out['cn0']) >= rc['navigation_threshold_dbhz'])
    rx_ecef = self.frame.enu2ecef(rx)
    rho = np.linalg.norm(sat - rx_ecef, axis=1) + np.nan_to_num(out['code']) + np.nan_to_num(out['noise']) + atm + sis
    m = Measurement(ep, path, loss, nref, out['cn0'], tracked, used, out['code'], out['noise'], atm, sis,
                    out['sigma'], rho, arrival=arrival)
    m.solution = _solve(self, m, sat, rx, x0_enu)
    return m


def _solve(self, m, sat, rx_true, x0_enu=None):
    from . import receiver as rcv
    c = self.cfg
    rc = c['receiver']
    idx = np.flatnonzero(m.used)
    systems = np.array([p[0] for p in m.epoch.prn])[idx]
    nunk = 3 + (len(set(systems)) if rc['clock_per_system'] else 1)
    if len(idx) < nunk:
        return rcv.Solution(False, n_used=len(idx))
    s2 = rcv.weights(rc, m.epoch.el[idx], m.cn0[idx], m.sigma_m[idx])
    x0 = self.frame.enu2ecef(np.zeros(3) if x0_enu is None else x0_enu)
    x, clocks, v, G, W, it = rcv.wls(sat[idx], m.pseudorange[idx], systems, s2, x0, rc['clock_per_system'])
    N = G.T @ (G * W[:, None])
    Ninv = np.linalg.inv(N)
    dof = len(idx) - G.shape[1]
    vf = float(v @ (W * v) / dof) if dof > 0 else np.nan
    R = self.frame.R
    if rc['covariance'] == 'residuals':
        Pr = Ninv[:3, :3] * (vf if np.isfinite(vf) else 1.0)
    elif rc['covariance'] == 'uere':
        Pr = np.linalg.inv(G.T @ G)[:3, :3] * rc['uere_m'] ** 2
    else:
        Pr = None
    H = Ninv @ (G * W[:, None]).T
    e = m.total_error_m[idx]
    mse = e ** 2 + np.nan_to_num(m.sigma_m[idx]) ** 2 - np.nan_to_num(m.noise_m[idx]) ** 2 * 0
    Ph = (H * mse) @ H.T
    Ph = R @ Ph[:3, :3] @ R.T
    Pr = Ph if Pr is None else R @ Pr @ R.T
    enu = self.frame.ecef2enu(x)
    return rcv.Solution(True, enu, enu - rx_true, Pr, Ph, clocks, len(idx), vf, it)


GnssSimulator.measure = _measure
from .constants import C as C_LIGHT  # noqa: E402
from .visibility import BLOCKED  # noqa: E402,F811
