"""YAML configuration with defaults. Every physical value that is an assumption is marked so in DEFAULTS and in
config/default.yaml (the documented copy)."""
import copy
import os

import yaml

DEFAULTS = {
    'seed': 0,
    'origin': {'lat': 40.283644, 'lon': -3.821479, 'h': 729.5},     # ENU origin of the scene (WGS-84)
    'constellations': ['G', 'R', 'E'],
    'ephemeris': {'rinex': [], 'max_age_s': {}},
    'time': {'leap_seconds': None},                                   # None: table in timeconv.py
    'elevation_mask_deg': 10.0,     # navigation mask (u-blox M8 default CFG-NAV5 minElev = 10 deg; receiver setting)
    'visibility': {
        'ray_backend': 'open3d',
        'min_elevation_deg': 0.0,        # satellites are ray cast (and reported) from this elevation up
        'ray_origin_offset_m': 0.0,
        'cache': {'enabled': True, 'position_resolution_m': 0.05, 'direction_resolution_deg': 0.05},
        'attenuated_usable': True,       # phase 1: a satellite behind foliage still counts as usable
    },
    'materials': {                       # phase 2 uses the reflection / attenuation values
        'concrete': {'id': 0}, 'glass': {'id': 1}, 'metal': {'id': 2}, 'vegetation': {'id': 3}, 'ground': {'id': 4},
    },
    'receiver': {
        # nominal (unobstructed) C/N0 vs elevation. ASSUMPTION: generic open-sky values of a patch antenna and a
        # mass-market receiver (mid 40s dB-Hz near zenith, low 30s near the horizon); not a datasheet value.
        # Calibrate on open-sky data (gnss_sim_tools fit_cn0, docs).
        'cn0_nominal': {'elevation_deg': [0, 10, 20, 30, 45, 60, 90],
                        'cn0_dbhz': [30.0, 36.0, 40.0, 42.0, 44.0, 45.0, 46.0]},
        'clock_per_system': True,
        'atmosphere': {
            'iono_residual_fraction': 0.5,   # ASSUMPTION: Klobuchar removes ~50 % rms of the delay (IS-GPS-200)
            'tropo_residual_fraction': 0.1,  # ASSUMPTION: a model corrected receiver leaves ~10 %
            'rel_humidity': 0.5,             # ASSUMPTION: standard atmosphere humidity
        },
    },
}


def _merge(a, b):
    out = copy.deepcopy(a)
    for k, v in (b or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config(path=None, overrides=None):
    cfg = copy.deepcopy(DEFAULTS)
    if path is not None:
        with open(path) as fh:
            user = yaml.safe_load(fh) or {}
        base = os.path.dirname(os.path.abspath(path))
        rin = user.get('ephemeris', {}).get('rinex')
        if rin:
            user['ephemeris']['rinex'] = [r if os.path.isabs(r) else os.path.join(base, r)
                                          for r in ([rin] if isinstance(rin, str) else rin)]
        cfg = _merge(cfg, user)
    return _merge(cfg, overrides or {})
