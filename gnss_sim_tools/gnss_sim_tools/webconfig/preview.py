"""Previews of a session computed by the simulator itself (no ROS, no Gazebo): sky plot and fix quality at a rover
point, time series over the session, radio coverage of the scene, NTRIP baseline and a static-rover run of the whole
RTK chain. Everything slow is cached (scenes, ray casters, top views, simulators, results per configuration).
"""
import base64
import calendar
import collections
import io
import json
import os
import threading
import time
import warnings

import numpy as np

from gnss_sim_core.dop import dop
from gnss_sim_core.frames import LocalFrame, unit_from_az_el
from gnss_sim_core.links import base_antenna_enu, make_link
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.receiver import PATH_NAMES
from gnss_sim_core.rtk import FIXED, FLOAT, STATE_NAMES, RtkModel
from gnss_sim_core.scene import CONCRETE, FACADE, GLASS, GROUND, METAL, VEGETATION, Scene
from gnss_sim_core.simulator import GnssSimulator
from gnss_sim_core.visibility import ATTENUATED, BELOW_MASK, BLOCKED, LOS

from . import stations as st

STATE_KEYS = {LOS: 'los', BLOCKED: 'blocked', ATTENUATED: 'foliage', BELOW_MASK: 'below'}
TOP_COLORS = {CONCRETE: (176, 168, 158), FACADE: (176, 168, 158), GLASS: (140, 178, 216), METAL: (115, 120, 128),
              GROUND: (232, 230, 222), VEGETATION: (84, 150, 96)}


COVERAGE_COLORS = [(196, 72, 22), (236, 234, 228), (28, 92, 176)]       # -20 dB, 0 dB, +40 dB of link margin


def parse_utc(s):
    """'YYYY-MM-DDTHH:MM[:SS][Z]' -> POSIX seconds (None -> now, rounded to the minute)."""
    if not s:
        return float(int(time.time() // 60) * 60)
    s = str(s).strip().rstrip('Z').replace(' ', 'T')
    for fmt in ('%Y-%m-%dT%H:%M:%S', '%Y-%m-%dT%H:%M'):
        try:
            return float(calendar.timegm(time.strptime(s, fmt)))
        except ValueError:
            continue
    raise ValueError('Fecha no válida: %s (use AAAA-MM-DDTHH:MM:SSZ)' % s)


def format_utc(t):
    return time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(t))


class LRU(collections.OrderedDict):
    def __init__(self, size):
        super().__init__()
        self.size = size

    def cached(self, key, make):
        if key in self:
            self.move_to_end(key)
            return self[key]
        v = self[key] = make()
        while len(self) > self.size:
            self.popitem(last=False)
        return v


def _key(*parts):
    return json.dumps(parts, sort_keys=True, default=str)


class Engine:
    def __init__(self, station_file=None):
        self.lock = threading.RLock()            # one computation at a time (shared machine)
        self._scenes = LRU(3)
        self._top = LRU(3)
        self._sims = LRU(3)
        self._links = LRU(4)
        self._results = LRU(64)
        self.stations = st.load(station_file)

    # ------------------------------------------------------------------ scene
    def scene(self, path):
        def make():
            sc = Scene.load_npz(path)
            be = make_backend(sc)
            lo, hi = sc.bounds()
            g = sc.materials == GROUND
            if g.any():
                v = sc.vertices[np.unique(sc.faces[g])]
                glo, ghi = v.min(0), v.max(0)
            else:
                glo, ghi = lo, hi
            return dict(scene=sc, backend=be, lo=lo, hi=hi, ground_lo=glo, ground_hi=ghi, path=path)
        return self._scenes.cached(os.path.abspath(path), make)

    def ground_z(self, s, xy):
        """height of the lowest surface at xy (n, 2): the terrain, or the ground floor where the scene has no
        terrain; 0 where there is nothing."""
        xy = np.atleast_2d(np.asarray(xy, float))
        z0 = float(s['lo'][2]) - 1.0
        t, _ = s['backend'].first_opaque(np.c_[xy, np.full(len(xy), z0)], np.tile([0.0, 0.0, 1.0], (len(xy), 1)))
        return np.where(np.isfinite(t), z0 + t, 0.0)

    def topview(self, path, max_px=1500, pad=8.0):
        """(PNG bytes, meta): the scene seen from above, north up; meta.extent = [x0, x1, y0, y1] of the image."""
        def make():
            from PIL import Image
            s = self.scene(path)
            sc, be = s['scene'], s['backend']
            x0, y0 = s['lo'][:2] - pad
            x1, y1 = s['hi'][:2] + pad
            res = max(0.25, max(x1 - x0, y1 - y0) / max_px)
            nx, ny = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
            xs = x0 + (np.arange(nx) + 0.5) * res
            ys = y1 - (np.arange(ny) + 0.5) * res
            X, Y = np.meshgrid(xs, ys)
            ztop = float(s['hi'][2]) + 1.0
            o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, ztop)]
            d = np.tile([0.0, 0.0, -1.0], (len(o), 1))
            t, f = be.first_opaque(o, d)
            hit = np.isfinite(t)
            img = np.tile(np.array([246, 247, 249], float), (len(o), 1))
            mats = sc.materials[np.maximum(f, 0)]
            col = np.array([TOP_COLORS.get(int(m), (180, 180, 180)) for m in range(int(sc.materials.max()) + 1)], float)
            z = ztop - t
            c = col[mats[hit]]
            bld = np.isin(mats[hit], [CONCRETE, FACADE, GLASS, METAL])
            zr = np.clip((z[hit] - s['lo'][2]) / max(1.0, s['hi'][2] - s['lo'][2]), 0, 1)
            c[bld] = c[bld] * (0.62 + 0.38 * zr[bld, None])               # taller buildings lighter
            nz = np.abs(sc.normals()[np.maximum(f[hit], 0)][:, 2])
            c *= (0.75 + 0.25 * nz)[:, None]
            img[hit] = c
            fol = be.foliage(o, d, np.where(hit, t, ztop - float(s['lo'][2]) + 1.0))
            a = (1 - np.exp(-fol / 3.0))[:, None] * 0.8
            img = img * (1 - a) + np.array(TOP_COLORS[VEGETATION], float) * a
            buf = io.BytesIO()
            Image.fromarray(img.reshape(ny, nx, 3).astype(np.uint8)).save(buf, 'PNG', optimize=True)
            meta = dict(extent=[float(x0), float(x0 + nx * res), float(y1 - ny * res), float(y1)], width=nx, height=ny,
                        resolution_m=float(res), triangles=len(sc), path=s['path'],
                        ground_extent=[float(s['ground_lo'][0]), float(s['ground_hi'][0]), float(s['ground_lo'][1]),
                                       float(s['ground_hi'][1])])
            return buf.getvalue(), meta
        with self.lock:
            return self._top.cached(os.path.abspath(path), make)

    # ------------------------------------------------------------------ base station
    def resolve_base(self, cfg):
        """fill corrections.base lat/lon/h from its placement (schema.build_config hook)."""
        b = cfg['corrections']['base']
        o = cfg['origin']
        place = b.get('placement') or 'custom'
        if place in ('ign_station', 'cercana3'):
            if place == 'cercana3':
                s, _ = st.nearest(self.stations['stations'], o['lat'], o['lon'])
            else:
                s = next((x for x in self.stations['stations'] if x['mountpoint'] == b.get('station')), None)
            if s is None:
                raise ValueError('No hay lista de estaciones del IGN (%s) o la estación no existe: use coordenadas '
                                 'manuales.' % (self.stations.get('note') or 'data/ign'))
            # the sourcetable has no height: the scene origin's height is used (irrelevant for the model, which
            # only uses the baseline length)
            b.update(station=s['mountpoint'], lat=float(s['lat']), lon=float(s['lon']), h=float(o['h']),
                     datum='ETRS89')            # the IGN / ERGNSS stations broadcast ETRS89
        elif place == 'world':
            xy = b.get('world_xy')
            scene = cfg['session'].get('scene')
            if not xy:
                raise ValueError('Marque la posición de la base sobre la vista de la escena.')
            z = float(self.ground_z(self.scene(scene), [xy])[0]) if scene else 0.0
            lat, lon, h = LocalFrame.from_origin(o).enu2geodetic(np.array([xy[0], xy[1], z]))
            b.update(station=None, lat=float(lat), lon=float(lon), h=float(h), world_xy=[float(xy[0]), float(xy[1])],
                     datum='ITRF')              # a base of the simulation, in the scene's frame
        else:
            for k in ('lat', 'lon', 'h'):
                if b.get(k) is None or not np.isfinite(float(b[k])):
                    raise ValueError('Coordenadas de la base incompletas.')
            if not (-90 <= b['lat'] <= 90 and -180 <= b['lon'] <= 180):
                raise ValueError('Coordenadas de la base fuera de rango.')
            b.update(station=None, lat=float(b['lat']), lon=float(b['lon']), h=float(b['h']))

    # ------------------------------------------------------------------ simulator
    def sim(self, cfg):
        phys = {k: v for k, v in cfg.items() if k not in ('session', 'corrections')}
        scene = cfg['session'].get('scene')

        def make():
            s = self.scene(scene) if scene else None
            c = json.loads(json.dumps(phys))
            if c['atmosphere']['troposphere'].get('on_error', 'raise') == 'raise':
                c['atmosphere']['troposphere']['on_error'] = 'random'      # previews never fail for the weather
            return GnssSimulator(c, scene=s['scene'] if s else None, backend=s['backend'] if s else None)
        return self._sims.cached(_key(phys, scene), make)

    def default_rover_xy(self, path):
        """an open-sky point of the scene near the centre of its terrain (the first preview should not be indoors)."""
        s = self.scene(path)
        c = 0.5 * (s['ground_lo'][:2] + s['ground_hi'][:2])
        g = np.arange(-60.0, 60.1, 6.0)
        X, Y = np.meshgrid(c[0] + g, c[1] + g)
        xy = np.c_[X.ravel(), Y.ravel()]
        xy = xy[np.argsort(np.linalg.norm(xy - c, axis=1))]
        P = np.c_[xy, self.ground_z(s, xy) + 1.0]
        sky = np.array([unit_from_az_el(a, 35.0) for a in range(0, 360, 45)] + [[0, 0, 1.0]])
        for p, q in zip(P, xy):
            if not np.isfinite(s['backend'].first_opaque(np.repeat(p[None], len(sky), 0), sky)[0]).any():
                return [float(round(q[0], 1)), float(round(q[1], 1))]
        return [float(round(c[0], 1)), float(round(c[1], 1))]

    def rover(self, cfg):
        """(ENU position of the rover antenna, ground z): session.rover_xy (default: the scene origin)."""
        scene = cfg['session'].get('scene')
        xy = cfg['session'].get('rover_xy') or [0.0, 0.0]
        z = float(self.ground_z(self.scene(scene), [xy])[0]) if scene else 0.0
        return np.array([xy[0], xy[1], z + float(cfg['session'].get('rover_antenna_height_m') or 0.0)]), z

    def notes(self, cfg, t, sim=None):
        """warnings for the user (Spanish) about the date and the data behind it."""
        out = []
        now = time.time()
        if t > now:
            days = (t - now) / 86400.0
            out.append(dict(level='warn', text='La fecha está en el futuro (%.1f días): no existen efemérides; se '
                            'repiten las órbitas del último día disponible desplazadas un número entero de periodos '
                            'de repetición de la traza (geometría del cielo a ~1°, no es una predicción de órbita).'
                            % days))
            if cfg['atmosphere']['troposphere']['source'] == 'open_meteo':
                out.append(dict(level='warn', text='Meteorología: para fechas futuras Open-Meteo solo da predicción '
                                '(hasta ~16 días); más allá no hay datos y se usa el sorteo aleatorio.'))
            if cfg['ephemeris'].get('truth') == 'precise':
                out.append(dict(level='info', text='Errores reales de órbita y reloj (IGS): no existen para fechas '
                                'futuras; se usa el sorteo aleatorio.'))
        if sim is not None and sim.auto_eph is not None and sim.auto_eph.shift:
            sh = sim.auto_eph.shift
            out.append(dict(level='info', text='Órbitas tomadas de %s días antes (GPS), %s (GLONASS), %s (Galileo).' % (
                '%.0f' % (sh['G'] / 86400), '%.0f' % (sh['R'] / 86400), '%.0f' % (sh['E'] / 86400))))
        return out

    def _measure(self, sim, t, rx, zg):
        with warnings.catch_warnings(record=True) as w:
            warnings.simplefilter('always')
            m = sim.measure(t, rx, ground_z=zg)
        return m, [str(x.message) for x in w if 'Open-Meteo' in str(x.message)]

    @staticmethod
    def _fix_stats(sim, m):
        used = np.flatnonzero(m.used)
        sysv = np.array([p[0] for p in m.epoch.prn])
        dd = dop(unit_from_az_el(m.epoch.az[used], m.epoch.el[used]), sysv[used],
                 sim.cfg['receiver']['clock_per_system']) if len(used) >= 4 else {}
        s = m.solution
        out = dict(n_above=int((m.epoch.el > 0).sum()), n_blocked=int(((m.epoch.state == BLOCKED) & (m.epoch.el > 0)).sum()),
                   n_tracked=int(m.tracked.sum()), n_used=int(m.used.sum()), fix=bool(s.ok),
                   hdop=_num(dd.get('hdop')), pdop=_num(dd.get('pdop')), vdop=_num(dd.get('vdop')))
        if s.ok:
            ph, pr = np.asarray(s.cov_honest), np.asarray(s.cov_reported)
            out.update(sigma_h_m=_num(np.sqrt(ph[0, 0] + ph[1, 1])), sigma_v_m=_num(np.sqrt(ph[2, 2])),
                       reported_h_m=_num(np.sqrt(pr[0, 0] + pr[1, 1])), error_h_m=_num(np.hypot(*s.error_enu[:2])),
                       error_v_m=_num(abs(s.error_enu[2])))
        return out

    # ------------------------------------------------------------------ previews
    def sky(self, cfg):
        def make():
            t = parse_utc(cfg['session'].get('start_utc'))
            sim = self.sim(cfg)
            rx, zg = self.rover(cfg)
            m, wn = self._measure(sim, t, rx, zg)
            ep = m.epoch
            sats = []
            for i in np.flatnonzero(ep.el > 0):
                sats.append(dict(prn=str(ep.prn[i]), az=round(float(ep.az[i]), 2), el=round(float(ep.el[i]), 2),
                                 state=STATE_KEYS[int(ep.state[i])], path=PATH_NAMES[int(m.path[i])],
                                 cn0=_num(m.cn0[i], 1), tracked=bool(m.tracked[i]), used=bool(m.used[i])))
            lat, lon, h = sim.frame.enu2geodetic(rx)
            roofed = False
            if sim.backend is not None:
                roofed = bool(np.isfinite(sim.backend.first_opaque(rx[None], np.array([[0, 0, 1.0]]))[0][0]))
            met = None
            if sim.atmos is not None:
                mm = sim.atmos.met(t, h - sim.atmos.N)
                if mm is not None:
                    met = dict(pressure_hpa=round(mm[0], 1), temperature_c=round(mm[1] - 273.15, 1),
                               rel_humidity=round(mm[2], 2))
            notes = self.notes(cfg, t, sim) + [dict(level='warn', text='Sin meteorología de Open-Meteo para esa fecha: '
                                                    'se usa el sorteo aleatorio (%s).' % x) for x in wn[:1]]
            return dict(time_utc=format_utc(t), sats=sats, stats=self._fix_stats(sim, m),
                        mask_deg=float(cfg['elevation_mask_deg']), notes=notes, met=met,
                        met_source=cfg['atmosphere']['troposphere']['source'],
                        rover=dict(enu=[round(float(v), 2) for v in rx], ground_z=round(zg, 2), lat=float(lat),
                                   lon=float(lon), h=float(h), roofed=roofed))
        with self.lock:
            return self._results.cached(_key('sky', _sim_part(cfg), cfg['session']), make)

    def series(self, cfg, max_points=41):
        def make():
            t0 = parse_utc(cfg['session'].get('start_utc'))
            dur = max(1.0, float(cfg['session'].get('duration_s') or 600.0))
            sim = self.sim(cfg)
            rx, zg = self.rover(cfg)
            ts = np.linspace(t0, t0 + dur, int(min(max_points, max(2, dur // 5 + 1))))
            rows = []
            for t in ts:
                m, _ = self._measure(sim, float(t), rx, zg)
                rows.append(dict(t=round(float(t - t0), 1), **self._fix_stats(sim, m)))
            return dict(t0_utc=format_utc(t0), duration_s=dur, rows=rows)
        with self.lock:
            return self._results.cached(_key('series', _sim_part(cfg), cfg['session'], max_points), make)

    def link(self, cfg):
        """the radio link of the configuration on its scene (cached per radio parameters and base position)."""
        s = self.scene(cfg['session']['scene']) if cfg['session'].get('scene') else None
        fr = LocalFrame.from_origin(cfg['origin'])
        c = cfg['corrections']
        key = _key(c['radio'], c['base'], cfg['origin'], cfg['materials'], cfg['session'].get('scene'))
        return self._links.cached(key, lambda: make_link(cfg, fr, s['backend'] if s else None, mode='radio')), s

    def coverage(self, cfg, resolution_m=3.0, max_cells=30000):
        """link margin [dB] of the radio link over the scene at the rover antenna height (no shadowing)."""
        def make():
            from PIL import Image
            lk, s = self.link(cfg)
            if s is None:
                raise ValueError('El mapa de cobertura necesita una escena.')
            hgt = float(cfg['session'].get('rover_antenna_height_m') or 0.0)
            x0, y0 = np.minimum(s['ground_lo'][:2], lk.base[:2] - 20) - 5
            x1, y1 = np.maximum(s['ground_hi'][:2], lk.base[:2] + 20) + 5
            res = max(float(resolution_m), float(np.sqrt((x1 - x0) * (y1 - y0) / max_cells)))
            nx, ny = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
            xs = x0 + (np.arange(nx) + 0.5) * res
            ys = y1 - (np.arange(ny) + 0.5) * res
            X, Y = np.meshgrid(xs, ys)
            xy = np.c_[X.ravel(), Y.ravel()]
            P = np.c_[xy, self.ground_z(s, xy) + hgt]
            r = lk.power_map(P)
            mg = r['margin_db']
            sig = max(float(lk.shadow), 1e-6)
            from math import erf
            p_ok = 0.5 * (1 + np.vectorize(erf)(np.clip(mg, -1e3, 1e3) / (sig * np.sqrt(2))))
            # colour scale: margin from -20 to +40 dB, diverging at 0 with a neutral midpoint (orange: below the
            # sensitivity, blue: above)
            v = np.clip((np.nan_to_num(mg, neginf=-200.0) + 20) / 60.0, 0, 1)
            stops = np.array([0.0, 20 / 60, 1.0])
            cols = np.array(COVERAGE_COLORS, float)
            rgb = np.stack([np.interp(v, stops, cols[:, k]) for k in range(3)], axis=-1)
            rgba = np.c_[rgb, np.full(len(v), 185.0)].reshape(ny, nx, 4).astype(np.uint8)
            buf = io.BytesIO()
            Image.fromarray(rgba, 'RGBA').save(buf, 'PNG')
            fin = np.isfinite(mg)
            return dict(image='data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode(),
                        extent=[float(x0), float(x0 + nx * res), float(y1 - ny * res), float(y1)], nx=nx, ny=ny,
                        resolution_m=round(res, 2), model=lk.model, rover_height_m=hgt,
                        base_enu=[round(float(v), 2) for v in lk.base],
                        stats=dict(covered_fraction=float(np.mean(mg > 0)), delivered_fraction=float(np.mean(p_ok)),
                                   margin_min_db=_num(mg[fin].min() if fin.any() else None, 1),
                                   margin_median_db=_num(np.median(mg[fin]) if fin.any() else None, 1),
                                   los_fraction=float(np.mean(r['los']))),
                        legend=dict(min_db=-20, max_db=40, zero_at=20 / 60,
                                    colors=['#%02x%02x%02x' % tuple(c) for c in COVERAGE_COLORS]))
        with self.lock:
            c = cfg['corrections']
            return self._results.cached(_key('cov', c['radio'], c['base'], cfg['origin'], cfg['materials'],
                                             cfg['session'].get('scene'), cfg['session'].get('rover_antenna_height_m'),
                                             resolution_m), make)

    def link_point(self, cfg):
        """link budget of the radio link at the rover point, with both propagation models."""
        with self.lock:
            lk, s = self.link(cfg)
            rx, _ = self.rover(cfg)
            from math import erf
            out = dict(base_enu=[round(float(v), 2) for v in lk.base], rover_enu=[round(float(v), 2) for v in rx],
                       sensitivity_dbm=lk.sens, shadowing_db=lk.shadow, model=lk.model, models={})
            fr = LocalFrame.from_origin(cfg['origin'])
            for model in ('rays', 'log_distance'):
                l2 = lk if lk.model == model else make_link(cfg, fr, s['backend'] if s else None, mode='radio',
                                                            model=model)
                if l2.model != model:
                    continue
                r = {k: v[0] for k, v in l2.power_map(rx[None]).items()}
                mg = float(r['margin_db'])
                d = dict(power_dbm=_num(r['power_dbm'], 1), margin_db=_num(mg, 1), distance_m=_num(r['distance_m'], 1),
                         obstruction_db=_num(r['obstruction_db'], 1), foliage_db=_num(r['foliage_db'], 1),
                         los=bool(r['los']),
                         p_delivered=float(0.5 * (1 + erf(max(-1e3, mg) / (max(lk.shadow, 1e-6) * np.sqrt(2))))))
                if model == 'rays':
                    d.update(direct_db=_num(r['direct_db'], 1), walls_db=_num(r['walls_db'], 1),
                             n_walls=int(r['n_walls']), ground_factor_db=_num(r['ground_factor_db'], 1),
                             h_tx_m=_num(r['h_tx_m'], 2), h_rx_m=_num(r['h_rx_m'], 2))
                out['models'][model] = d
            return out

    def baseline(self, cfg):
        """the base, the rover area and what the RTK behaviour model does with that baseline."""
        b = cfg['corrections']['base']
        fr = LocalFrame.from_origin(cfg['origin'])
        rx, _ = self.rover(cfg)
        base = fr.geodetic2enu(b['lat'], b['lon'], b['h'])
        km = float(np.linalg.norm(base - rx) / 1e3)
        p = cfg['receiver']['rtk']
        rm = RtkModel(p)
        rm.float_since = -1e9
        sf, sl = rm.sigma(FIXED, km, 0.0), rm.sigma(FLOAT, km, 0.0)
        can_fix = km <= p['max_fix_baseline_km']
        near = None
        if cfg['corrections']['base'].get('placement') in ('ign_station', 'cercana3'):
            s = next((x for x in self.stations['stations'] if x['mountpoint'] == b.get('station')), None)
            near = s
        return dict(base=dict(lat=b['lat'], lon=b['lon'], h=b['h'], placement=b.get('placement'), station=near,
                              enu=[round(float(v), 2) for v in base]),
                    origin=cfg['origin'], rover=dict(zip(('lat', 'lon', 'h'), map(float, fr.enu2geodetic(rx)))),
                    baseline_km=km, can_fix=bool(can_fix),
                    time_to_fix_s=float(sum((p['corrections_startup_s'], p['time_to_float_s'],
                                             p['time_to_fix_s'] * (1 + km / p['fix_time_baseline_km'])))),
                    sigma_fixed_h_m=float(sf[0]), sigma_fixed_v_m=float(sf[2]), sigma_float_h_m=float(sl[0]),
                    dgnss_atmosphere_fraction=float(min(1.0, km / p['atmosphere_decorrelation_km'])),
                    dgnss_orbit_fraction=float(min(1.0, km / p['orbit_decorrelation_km'])),
                    max_fix_baseline_km=float(p['max_fix_baseline_km']))

    def weather(self, cfg):
        """Open-Meteo at the origin for the session start (for display) or the reason there is none."""
        from gnss_sim_core import meteo
        t = parse_utc(cfg['session'].get('start_utc'))
        day = time.strftime('%Y-%m-%d', time.gmtime(t))
        o = cfg['origin']
        try:
            met = meteo.fetch_day(o['lat'], o['lon'], day, cfg['atmosphere']['troposphere'].get('cache_dir'))
            p, T, rh = meteo.at(met, t, o['h'] - cfg['atmosphere'].get('geoid_undulation_m', 0.0))
            if not np.isfinite(p + T + rh):
                raise ValueError('sin datos para %s' % day)
            return dict(ok=True, day=day, pressure_hpa=round(p, 1), temperature_c=round(T - 273.15, 1),
                        rel_humidity=round(rh, 2), forecast=bool(t > time.time()))
        except Exception as e:  # noqa: BLE001  (network, date beyond the forecast)
            return dict(ok=False, day=day, reason=str(e))

    # ------------------------------------------------------------------ the whole chain, static rover
    def static_run(self, cfg, step_s=1.0, max_epochs=300):
        """the ZED-F9P emulator, the base station and the correction link of the configuration with the rover
        standing at the preview point for the session (the code of the ROS nodes, as gnss_sim_tools.rtk_scenarios)."""
        from gnss_sim_core.basestation import BaseStation
        from gnss_sim_core.receiver_emulator import SYS_GNSS, ZedF9pEmulator

        def make():
            t0 = parse_utc(cfg['session'].get('start_utc'))
            dur = float(cfg['session'].get('duration_s') or 600.0)
            step = max(float(step_s), np.ceil(dur / max_epochs))
            n = int(max(2, dur // step))
            s = self.scene(cfg['session']['scene']) if cfg['session'].get('scene') else None
            c = json.loads(json.dumps({k: v for k, v in cfg.items()}))
            if c['atmosphere']['troposphere'].get('on_error', 'raise') == 'raise':
                c['atmosphere']['troposphere']['on_error'] = 'random'
            with warnings.catch_warnings():
                warnings.simplefilter('ignore')
                emu = ZedF9pEmulator(c, scene=s['scene'] if s else None, backend=s['backend'] if s else None)
                emu.gnss_enabled.update({g: (k in c['constellations']) for k, g in SYS_GNSS.items()})
                rx, zg = self.rover(cfg)
                cor = c['corrections']
                base = link = None
                if cor['source'] != 'off':
                    bs, b = cor['base_station'], cor['base']
                    base = BaseStation(GnssSimulator(dict(c, constellations=list(bs['constellations']))), b['lat'],
                                       b['lon'], b['h'], bs['station_id'], bs['constellations'], bs['code_sigma_m'],
                                       bs['phase_sigma_m'], bs['position_error_m'], bs['elevation_mask_deg'], c['seed'],
                                       datum=b.get('datum', 'ITRF'))
                    emu.base_offset_enu = base.pos_err @ emu.sim.frame.R.T
                    emu.base_code_sigma_m = base.code_sigma
                    link = make_link(c, emu.sim.frame, s['backend'] if s else None)
                rng = np.random.default_rng([int(c['seed']), 6])
                pending, rows = [], []
                every = max(1, int(round(1.0 / max(cor['base_station']['rate_hz'], 1e-3) / step)))
                for k in range(n):
                    tk = t0 + k * step
                    ok = None
                    if base is not None and k % every == 0 and rng.random() >= cor['base_station']['drop_probability']:
                        frames = base.frames(tk, with_station=(k % (10 * every) == 0))
                        ok, delay, _ = link.decide(tk, rx)
                        if ok:
                            pending.append((tk + delay + cor['base_station']['latency_s'], frames))
                    keep = []
                    for ta, f in pending:
                        if ta <= tk + 0.5 * step:
                            emu.handle_input(f, ta)
                        else:
                            keep.append((ta, f))
                    pending = keep
                    _, inf = emu.epoch(tk, rx, np.zeros(3), tk, ground_z=zg)
                    rows.append((k * step, int(inf['state']), float(np.hypot(*inf['error'][:2])) if inf['ok']
                                 else np.nan, bool(inf['ok']), ok, inf['baseline_km'], inf['n_used']))
            state = np.array([r[1] for r in rows])
            err = np.array([r[2] for r in rows])
            fx = np.flatnonzero(state == FIXED)
            sent = [r[4] for r in rows if r[4] is not None]
            out = dict(epochs=n, step_s=step, t0_utc=format_utc(t0),
                       states={STATE_NAMES[k]: float(np.mean(state == k)) for k in STATE_NAMES},
                       time_to_first_fix_s=float(rows[fx[0]][0]) if len(fx) else None,
                       fix_fraction=float(np.mean([r[3] for r in rows])),
                       herr_median_m=_num(np.nanmedian(err) if np.isfinite(err).any() else None, 3),
                       herr_p95_m=_num(np.nanpercentile(err, 95) if np.isfinite(err).any() else None, 3),
                       herr_fixed_median_m=_num(np.nanmedian(err[fx]) if len(fx) else None, 3),
                       link_delivered=float(np.mean(sent)) if sent else None,
                       baseline_km=float(rows[-1][5]), n_used_median=float(np.median([r[6] for r in rows])),
                       series=dict(t=[r[0] for r in rows], state=state.tolist(), herr=[_num(e, 3) for e in err]))
            return out
        with self.lock:
            return self._results.cached(_key('run', cfg, step_s, max_epochs), make)


def _sim_part(cfg):
    return {k: v for k, v in cfg.items() if k not in ('session', 'corrections')}


def _num(v, nd=3):
    """finite float rounded, or None (JSON has no NaN / inf)."""
    if v is None:
        return None
    v = float(v)
    return round(v, nd) if np.isfinite(v) else None
