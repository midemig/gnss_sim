"""Surface weather at the site: hourly pressure, temperature and relative humidity from the Open-Meteo historical /
forecast API (ERA5-based reanalysis for past dates, model forecast for today; free, no key), cached as JSON.

The values refer to the API grid cell elevation; pressure is moved to the antenna height with the barometric
formula (standard lapse rate); temperature with -6.5 K/km; humidity kept.
"""
import calendar
import json
import os
import time
import urllib.request

import numpy as np

ARCHIVE = 'https://archive-api.open-meteo.com/v1/archive'
FORECAST = 'https://api.open-meteo.com/v1/forecast'
VARS = 'surface_pressure,temperature_2m,relative_humidity_2m,precipitation'


def default_cache():
    return os.path.join(os.environ.get('XDG_CACHE_HOME', os.path.expanduser('~/.cache')), 'gnss_sim', 'meteo')


def fetch_day(lat, lon, date_iso, cache_dir=None, timeout=20):
    """-> dict(time (POSIX), pressure_hpa, temperature_c, rel_humidity (0-1), precipitation_mm, elevation_m)."""
    cache = cache_dir or default_cache()
    os.makedirs(cache, exist_ok=True)
    path = os.path.join(cache, 'meteo_%.3f_%.3f_%s.json' % (lat, lon, date_iso))
    today = time.strftime('%Y-%m-%d', time.gmtime())
    if not os.path.exists(path) or date_iso >= today:
        base = FORECAST if date_iso >= time.strftime('%Y-%m-%d', time.gmtime(time.time() - 5 * 86400)) else ARCHIVE
        url = '%s?latitude=%.5f&longitude=%.5f&start_date=%s&end_date=%s&hourly=%s&timezone=GMT' % (
            base, lat, lon, date_iso, date_iso, VARS)
        with urllib.request.urlopen(url, timeout=timeout) as r:
            data = json.load(r)
        with open(path, 'w') as fh:
            json.dump(data, fh)
    return parse(json.load(open(path)))


def parse(data):
    h = data['hourly']
    t = np.array([calendar.timegm(time.strptime(x, '%Y-%m-%dT%H:%M')) for x in h['time']], float)
    return dict(time=t, pressure_hpa=np.array(h['surface_pressure'], float),
                temperature_c=np.array(h['temperature_2m'], float),
                rel_humidity=np.array(h['relative_humidity_2m'], float) / 100.0,
                precipitation_mm=np.array(h.get('precipitation', [0] * len(t)), float),
                elevation_m=float(data.get('elevation', 0.0)))


def at(met, t_unix, height_m):
    """interpolated surface values moved to height_m (orthometric) -> (P hPa, T K, RH 0-1)."""
    p = np.interp(t_unix, met['time'], met['pressure_hpa'])
    tc = np.interp(t_unix, met['time'], met['temperature_c'])
    rh = np.interp(t_unix, met['time'], met['rel_humidity'])
    dh = height_m - met['elevation_m']
    T0 = tc + 273.15
    T = T0 - 0.0065 * dh
    p = p * (T / T0) ** 5.2559
    return float(p), float(T), float(np.clip(rh, 0, 1))
