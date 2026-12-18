"""The atmosphere of a session (the "truth" the signals cross) and the model the receiver corrects with; the
pseudorange keeps truth - model, so the residual changes with the weather and the ionosphere of each session.

Troposphere truth (atmosphere.troposphere.source):
  standard     standard atmosphere (residual = 0 with a standard-atmosphere receiver model)
  values       given surface pressure [hPa], temperature [C], relative humidity [0-1]
  open_meteo   the hourly weather of the date and place (meteo.py: ERA5 reanalysis / forecast), interpolated
  random       one draw per session from a climatology (session_seed): P = P_std(h) + N(0, pressure_sigma_hpa),
               T = temperature_mean_c + N(0, temperature_sigma_c), RH ~ U(rh_min, rh_max)  (ASSUMPTION: generic
               mid-latitude spreads)
Ionosphere truth (atmosphere.ionosphere.source):
  klobuchar_scaled  Klobuchar of the navigation file x a session factor exp(N(log(scale_mean), scale_sigma)):
                    Klobuchar corrects ~50 % rms (IS-GPS-200), i.e. the true delay differs from it by tens of %
  ionex             a global ionosphere map (IONEX, e.g. IGS/CODE GIM of the date: give ionex_file), thin shell
                    at the map's height, slant factor of the single-layer model
Receiver model (receiver.atmosphere): troposphere_model standard (Saastamoinen + standard atmosphere,
rel_humidity) | none; ionosphere_model klobuchar (single frequency) | dual_frequency (residual = truth x
dual_frequency_residual_fraction: higher order terms and inter-frequency biases, ASSUMPTION) | none.
Heights: tropospheric models use the orthometric height = ellipsoidal - geoid_undulation_m.
"""
import time

import numpy as np

from . import atmosphere as atm


class IonexMap:
    """minimal IONEX 1.0 reader: TEC maps (TECU) on a lat/lon grid at epochs, bilinear in space, linear in time."""

    def __init__(self, path):
        import gzip
        opener = gzip.open if str(path).endswith(('.gz', '.Z')) else open
        lines = opener(path, 'rt', errors='replace').read().splitlines()
        self.expo, self.hgt = -1, 450.0
        maps, cur, lat_row = [], None, None
        i = 0
        while i < len(lines):
            ln = lines[i]
            lab = ln[60:].strip()
            if lab == 'EXPONENT':
                self.expo = int(ln[:6])
            elif lab == 'HGT1 / HGT2 / DHGT':
                self.hgt = float(ln[2:8])
            elif lab == 'LAT1 / LAT2 / DLAT':
                self.lat1, self.lat2, self.dlat = (float(ln[2 + 6 * k:8 + 6 * k]) for k in range(3))
            elif lab == 'LON1 / LON2 / DLON':
                self.lon1, self.lon2, self.dlon = (float(ln[2 + 6 * k:8 + 6 * k]) for k in range(3))
            elif lab == 'START OF TEC MAP':
                cur = {'rows': {}}
            elif lab == 'EPOCH OF CURRENT MAP' and cur is not None:
                y, mo, d, h, mi, s = (int(x) for x in ln[:36].split())
                import calendar
                cur['t'] = calendar.timegm((y, mo, d, h, mi, s))
            elif lab == 'LAT/LON1/LON2/DLON/H' and cur is not None:
                lat_row = float(ln[2:8])
                n = int(round((self.lon2 - self.lon1) / self.dlon)) + 1
                vals = []
                while len(vals) < n:
                    i += 1
                    vals += [float(v) for v in lines[i].split()]
                cur['rows'][lat_row] = np.array(vals[:n])
            elif lab == 'END OF TEC MAP' and cur is not None:
                maps.append(cur)
                cur = None
            elif lab == 'START OF RMS MAP':
                break
            i += 1
        self.t = np.array([m['t'] for m in maps], float)
        self.lats = np.array(sorted(maps[0]['rows']), float)
        self.grid = np.array([[m['rows'][la] for la in self.lats] for m in maps]) * 10.0 ** self.expo
        self.lons = self.lon1 + self.dlon * np.arange(self.grid.shape[2])

    def vtec(self, t_unix, lat, lon):
        k = np.clip(np.searchsorted(self.t, t_unix), 1, len(self.t) - 1)
        w = (t_unix - self.t[k - 1]) / (self.t[k] - self.t[k - 1])
        out = []
        for g in (self.grid[k - 1], self.grid[k]):
            gi = np.array([np.interp(lon, self.lons, row) for row in g])
            out.append(np.interp(lat, self.lats, gi) if self.lats[0] < self.lats[-1] else
                       np.interp(lat, self.lats[::-1], gi[::-1]))
        return (1 - w) * out[0] + w * out[1]

    def slant_delay(self, t_unix, lat, lon, az, el, freq):
        """L-band group delay [m] = 40.3 STEC / f^2 with the single-layer pierce point and mapping."""
        re_ = 6371.0
        z = np.deg2rad(90 - el)
        zp = np.arcsin(re_ / (re_ + self.hgt) * np.sin(z))
        psi = z - zp
        la = np.deg2rad(lat)
        lap = np.arcsin(np.sin(la) * np.cos(psi) + np.cos(la) * np.sin(psi) * np.cos(np.deg2rad(az)))
        lop = np.deg2rad(lon) + np.arcsin(np.sin(psi) * np.sin(np.deg2rad(az)) / np.cos(lap))
        v = np.array([self.vtec(t_unix, a, b) for a, b in zip(np.degrees(np.atleast_1d(lap)),
                                                               np.degrees(np.atleast_1d(lop)))])
        return 40.3e16 * v / np.cos(zp) / freq ** 2


class AtmosphereModel:
    def __init__(self, cfg, frame):
        self.cfg = cfg
        a = cfg['atmosphere']
        self.trop = a['troposphere']
        self.iono_cfg = a["ionosphere"]
        self.N = a.get('geoid_undulation_m', 0.0)
        seed = a.get('session_seed')
        self.rng = np.random.default_rng([int(cfg['seed'] if seed is None else seed), 21])
        self.frame = frame
        self._met = {}
        self._random_met = None
        r = self.iono_cfg
        self.iono_factor = float(np.exp(np.log(r.get('scale_mean', 1.0)) + self.rng.normal(0, r.get('scale_sigma', 0.0))))
        self.ionex = IonexMap(r['ionex_file']) if r.get('source') == 'ionex' and r.get('ionex_file') else None

    # ------------------------------------------------------------------ troposphere
    def met(self, t_unix, h_ortho):
        """surface (P hPa, T K, RH) of the truth at the antenna, or None for the standard atmosphere."""
        src = self.trop['source']
        if src == 'standard':
            return None
        if src == 'values':
            v = self.trop['values']
            p, T = v['pressure_hpa'], v['temperature_c'] + 273.15
            return p, T, v['rel_humidity']
        if src == 'random':
            return self._random(h_ortho)
        if src == 'open_meteo':
            from . import meteo
            day = time.strftime('%Y-%m-%d', time.gmtime(t_unix))
            if day not in self._met:
                try:
                    self._met[day] = meteo.fetch_day(self.frame.lat, self.frame.lon, day, self.trop.get('cache_dir'))
                    if not np.all(np.isfinite(self._met[day]['pressure_hpa'])):
                        raise ValueError('no weather data for %s' % day)
                except Exception as e:  # noqa: BLE001  (network, HTTP 400 for dates beyond the forecast, empty data)
                    alt = self.trop.get('on_error', 'raise')
                    if alt not in ('random', 'standard'):
                        raise
                    import warnings
                    warnings.warn('Open-Meteo has no weather for %s (%s): troposphere source %s instead'
                                  % (day, e, alt))
                    self._met[day] = alt
            if isinstance(self._met[day], str):
                return self._random(h_ortho) if self._met[day] == 'random' else None
            return meteo.at(self._met[day], t_unix, h_ortho)
        raise ValueError('unknown troposphere source %s' % src)

    def _random(self, h_ortho):
        if self._random_met is None:
            r = self.trop['random']
            p0, T0, _ = atm.standard_atmosphere(h_ortho, 0.5)
            self._random_met = (p0 + self.rng.normal(0, r['pressure_sigma_hpa']),
                                r['temperature_mean_c'] + 273.15 - 0.0065 * h_ortho +
                                self.rng.normal(0, r['temperature_sigma_c']),
                                self.rng.uniform(r['rh_min'], r['rh_max']))
        return self._random_met

    def tropo(self, t_unix, el, lat, h_ell, doy, receiver_cfg):
        """(true slant delay, receiver model) [m]."""
        h = h_ell - self.N
        truth = atm.tropo_slant(el, lat, h, doy, 0.5, self.met(t_unix, h))
        rm = receiver_cfg.get('troposphere_model', 'standard')
        model = atm.tropo_slant(el, lat, h, doy, receiver_cfg.get('rel_humidity', 0.5)) if rm == 'standard' else \
            np.zeros_like(np.asarray(el, float))
        return truth, model

    # ------------------------------------------------------------------ ionosphere
    def iono(self, t_unix, tow, lat, lon, az, el, freq, klob, receiver_cfg):
        """(true slant delay, receiver model) [m]."""
        el = np.maximum(el, 0.0)
        kl = atm.klobuchar(lat, lon, az, el, tow, klob[0], klob[1], freq) if klob is not None else np.zeros_like(el)
        if self.ionex is not None:
            truth = self.ionex.slant_delay(t_unix, lat, lon, az, el, freq)
        else:
            truth = kl * self.iono_factor
        im = receiver_cfg.get('ionosphere_model', 'klobuchar')
        if im == 'klobuchar':
            model = kl
        elif im == 'dual_frequency':
            model = truth * (1 - receiver_cfg.get('dual_frequency_residual_fraction', 0.02))
        else:
            model = np.zeros_like(truth)
        return truth, model
