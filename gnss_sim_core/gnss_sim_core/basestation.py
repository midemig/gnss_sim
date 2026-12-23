"""Simulated GNSS reference station: observations at a fixed position and their RTCM3 encoding (1005, 1230, MSM4).

Quality parameters: code_sigma_m / phase_sigma_m (observation noise), position_error_m (the broadcast 1005 position
is off by this in a fixed random direction), elevation_mask_deg. The base is assumed in open sky (no scene).
datum: the datum of lat/lon/h, which are the coordinates the base broadcasts. 'ETRS89' (a European network station)
puts the true base at their ITRF position (datum.py), so that the broadcast position is off by the datum difference
and the rover's RTK/DGNSS solution comes out in ETRS89, as a real one does."""
import numpy as np

from . import rtcm
from .atmosphere import klobuchar, tropo_slant
from .constants import C
from .datum import true_position
from .timeconv import day_of_year, gps_to_week_tow, unix_to_gps

F_L2_RATIO = 1227.6 / 1575.42


class BaseStation:
    def __init__(self, sim, lat, lon, h, station_id=1, constellations=('G', 'R'), code_sigma_m=0.3,
                 phase_sigma_m=0.003, position_error_m=0.0, elevation_mask_deg=10.0, seed=0, datum='ITRF',
                 t_unix=None):
        self.sim = sim
        broadcast = sim.frame.enu2ecef(sim.frame.geodetic2enu(lat, lon, h))
        self.ecef = sim.frame.enu2ecef(sim.frame.geodetic2enu(*true_position(lat, lon, h, datum, t_unix)))
        self.enu = sim.frame.ecef2enu(self.ecef)
        self.id = station_id
        self.systems = tuple(constellations)
        self.code_sigma, self.phase_sigma = code_sigma_m, phase_sigma_m
        self.mask = elevation_mask_deg
        self.rng = np.random.default_rng([int(seed), 5])
        d = self.rng.normal(0, 1, 3)
        self.pos_err = d / np.linalg.norm(d) * position_error_m + (broadcast - self.ecef)
        self.amb = {}

    def observations(self, t_unix):
        sim = self.sim
        t_gps = float(unix_to_gps(t_unix))
        sim.ensure_ephemeris(t_gps)
        sat, clk = sim.eph.at_reception(t_gps, self.ecef, list(sim.prns))
        ok = np.all(np.isfinite(sat), axis=1)
        u = sim.frame.directions(self.enu, sat[ok])
        az, el = sim.frame.az_el(u)
        lat, lon, h = sim.frame.enu2geodetic(self.enu)
        _, tow = gps_to_week_tow(t_gps)
        klob = sim.klob
        obs = {}
        for i, (prn, f) in enumerate(zip(sim.prns[ok], sim.freq[ok])):
            if el[i] < self.mask or prn[0] not in self.systems:
                continue
            r = np.linalg.norm(sat[ok][i] - self.ecef)
            iono = klobuchar(lat, lon, az[i], el[i], tow, klob[0], klob[1], f) if klob is not None else 0.0
            trop = tropo_slant(el[i], lat, h, day_of_year(t_gps))
            d = {}
            for band, fb in (('L1', f), ('L2', f * F_L2_RATIO)):
                lam = C / fb
                k = (prn, band)
                if k not in self.amb:
                    self.amb[k] = float(self.rng.integers(-1000, 1000))
                isc = (f / fb) ** 2
                pr = r - C * clk[ok][i] + iono * isc + trop + self.rng.normal(0, self.code_sigma)
                ph = r - C * clk[ok][i] - iono * isc + trop + self.amb[k] * lam + self.rng.normal(0, self.phase_sigma)
                d[band] = (pr, ph, 45.0 + 5 * np.sin(np.deg2rad(el[i])) - (3 if band == 'L2' else 0), 600.0)
            obs.setdefault(prn[0], []).append((int(prn[1:]), d))
        return obs, tow

    def frames(self, t_unix, with_station=True):
        obs, tow = self.observations(t_unix)
        out = b''
        if with_station:
            out += rtcm.encode_1005(self.id, self.ecef + self.pos_err) + rtcm.encode_1230(self.id)
        systems = [s for s in ('G', 'R', 'E', 'C') if s in obs]
        for k, s in enumerate(systems):
            if s == 'R':
                glot = (t_unix + 3 * 3600) % 86400                 # GLONASS time = UTC + 3 h
                dow = int(((t_unix + 3 * 3600) // 86400 + 4) % 7)  # 1970-01-01 was a Thursday (0 = Sunday)
                ep = (dow << 27) | int(round(glot * 1000))
            else:
                ep = int(round(tow * 1000))
            out += rtcm.encode_msm4(s, self.id, ep, obs[s], multiple=k < len(systems) - 1)
        return out
