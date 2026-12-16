"""True broadcast orbit + clock errors from precise products (IGS rapid SP3 orbits and CLK clocks, GPS), as seen
by a receiver: the error a satellite adds to the pseudorange when the receiver uses the broadcast ephemeris.

  URE = -(s_brdc - s_true) . u + c (dt_brdc - dt_true)      (u: unit vector receiver -> satellite)

The broadcast GPS orbit refers to the satellite antenna phase centre, the IGS SP3 to the centre of mass: s_true is
moved to the phase centre with the satellite PCO of the IGS ANTEX file (z offset along the nadir; the small x/y
offsets and attitude are neglected). The IGS clocks refer to the IGS time scale: a common offset, absorbed by the
receiver clock. Products: IGS rapid (available ~17 h after the day), downloaded from BKG and cached; satellites or
days without products fall back to the random SISRE draw.
"""
import gzip
import json
import os
import urllib.request

import numpy as np

from .constants import C
from .sp3 import read_sp3
from .timeconv import gps_to_week_tow, gpst_calendar_to_gps

PRODUCTS = 'https://igs.bkg.bund.de/root_ftp/IGS/products/{week}/'
SP3_NAME = 'IGS0OPSRAP_{y}{doy:03d}0000_01D_15M_ORB.SP3.gz'
CLK_NAME = 'IGS0OPSRAP_{y}{doy:03d}0000_01D_05M_CLK.CLK.gz'
ANTEX_URL = 'https://igs.bkg.bund.de/root_ftp/IGS/station/general/igs20.atx'


def read_clk(path):
    """satellite clocks (AS records) -> (times GPS s, {prn: (n,) seconds, NaN when missing})."""
    opener = gzip.open if str(path).endswith('.gz') else open
    tidx, rows = {}, {}
    with opener(path, 'rt') as fh:
        header = True
        for line in fh:
            if header:
                if 'END OF HEADER' in line:
                    header = False
                continue
            if not line.startswith('AS '):
                continue
            f = line.split()
            prn = f[1]
            t = gpst_calendar_to_gps(int(f[2]), int(f[3]), int(f[4]), int(f[5]), int(f[6]), float(f[7]))
            k = tidx.setdefault(t, len(tidx))
            rows.setdefault(prn, {})[k] = float(f[9])
    t = np.array(sorted(tidx, key=tidx.get))
    out = {}
    for prn, d in rows.items():
        a = np.full(len(t), np.nan)
        for k, v in d.items():
            a[k] = v
        out[prn] = a
    return t, out


def satellite_pco(antex_path, cache_json=None):
    """{prn: [(valid_from GPS s, valid_until GPS s or inf, pco_z_m)]} from the satellite blocks of an ANTEX file
    (frequency G01 / R01 / E01 north/east/up line = satellite x, y, z in mm)."""
    if cache_json and os.path.exists(cache_json):
        return {k: [tuple(x) for x in v] for k, v in json.load(open(cache_json)).items()}
    out = {}
    prn = valid_from = valid_until = None
    freq = None
    with open(antex_path, errors='replace') as fh:
        for line in fh:
            lab = line[60:].strip()
            if lab == 'START OF ANTENNA':
                prn, valid_from, valid_until, freq = None, -np.inf, np.inf, None
            elif lab == 'TYPE / SERIAL NO':
                s = line[20:23].strip()
                prn = s if len(s) == 3 and s[0] in 'GREC' and s[1:].isdigit() else None
            elif prn and lab == 'VALID FROM':
                f = line[:43].split()
                valid_from = gpst_calendar_to_gps(*[int(float(x)) for x in f[:5]], float(f[5]))
            elif prn and lab == 'VALID UNTIL':
                f = line[:43].split()
                valid_until = gpst_calendar_to_gps(*[int(float(x)) for x in f[:5]], float(f[5]))
            elif prn and lab == 'START OF FREQUENCY':
                freq = line[3:6].strip()
            elif prn and lab == 'NORTH / EAST / UP' and freq in ('G01', 'R01', 'E01', 'C01', 'C02'):
                z = float(line[20:30]) * 1e-3
                out.setdefault(prn, []).append((valid_from, valid_until, z))
                freq = 'done'
    if cache_json:
        os.makedirs(os.path.dirname(cache_json), exist_ok=True)
        json.dump(out, open(cache_json, 'w'))
    return out


def default_cache():
    return os.path.join(os.environ.get('XDG_CACHE_HOME', os.path.expanduser('~/.cache')), 'gnss_sim', 'precise')


class PreciseOrbitClock:
    def __init__(self, sp3_paths=None, clk_paths=None, pco=None, cache_dir=None):
        self.cache = cache_dir or default_cache()
        self.t_orb, self.orb = None, {}
        self.t_clk, self.clk = None, {}
        if sp3_paths:
            self._load(sp3_paths, clk_paths or [])
        self.pco = pco

    @classmethod
    def for_day(cls, t_gps, cache_dir=None, antex_json=None):
        """download (or reuse) the IGS rapid products of the day of t_gps; None when not available."""
        import time
        self = cls(cache_dir=cache_dir)
        tt = time.gmtime(t_gps + 315964800 - 18)
        y, doy = tt.tm_year, tt.tm_yday
        week, _ = gps_to_week_tow(t_gps)
        paths = []
        os.makedirs(self.cache, exist_ok=True)
        for name in (SP3_NAME, CLK_NAME):
            n = name.format(y=y, doy=doy)
            p = os.path.join(self.cache, n)
            if not os.path.exists(p):
                try:
                    urllib.request.urlretrieve(PRODUCTS.format(week=int(week)) + n, p + '.part')
                    os.replace(p + '.part', p)
                except Exception:  # noqa: BLE001
                    return None
            paths.append(p)
        self._load([paths[0]], [paths[1]])
        self.pco = self.load_pco(antex_json)
        return self

    def load_pco(self, antex_json=None):
        js = antex_json or os.path.join(self.cache, 'igs20_satellite_pco.json')
        if os.path.exists(js):
            return satellite_pco(None, js)
        atx = os.path.join(self.cache, 'igs20.atx')
        try:
            if not os.path.exists(atx):
                urllib.request.urlretrieve(ANTEX_URL, atx + '.part')
                os.replace(atx + '.part', atx)
            return satellite_pco(atx, js)
        except Exception:  # noqa: BLE001
            return None

    def _load(self, sp3_paths, clk_paths):
        for p in sp3_paths:
            t, d = read_sp3(p)
            self.t_orb = t
            self.orb.update(d)
        for p in clk_paths:
            t, d = read_clk(p)
            self.t_clk = t
            self.clk.update(d)

    def _pco_z(self, prn, t):
        if not self.pco or prn not in self.pco:
            return None
        for a, b, z in self.pco[prn]:
            if a <= t < b:
                return z
        return None

    def position(self, prn, t):
        """centre-of-mass position by 9-point Lagrange interpolation of the 15 min SP3 (ECEF, m)."""
        if prn not in self.orb or self.t_orb is None:
            return None
        T, X = self.t_orb, self.orb[prn]
        k = np.searchsorted(T, t)
        lo = int(np.clip(k - 5, 0, len(T) - 9))
        idx = np.arange(lo, lo + 9)
        tt, xx = T[idx], X[idx]
        if not np.all(np.isfinite(xx)) or t < tt[0] - 1 or t > tt[-1] + 1:
            return None
        w = np.ones(9)
        for j in range(9):
            for m in range(9):
                if m != j:
                    w[j] *= (t - tt[m]) / (tt[j] - tt[m])
        return w @ xx

    def clock(self, prn, t):
        if prn not in self.clk or self.t_clk is None:
            return None
        v = np.interp(t, self.t_clk, self.clk[prn], left=np.nan, right=np.nan)
        return None if not np.isfinite(v) else float(v)

    def ure(self, prn, t_tx, s_brdc, dt_brdc, rx_ecef):
        """user range error [m] of prn for the broadcast position (ECEF of t_tx) and broadcast clock polynomial
        (Ephemerides.clock_poly: no relativistic term, no TGD, like the IGS clocks) at transmission time."""
        s = self.position(prn, t_tx)
        dt = self.clock(prn, t_tx)
        if s is None or dt is None:
            return None
        z = self._pco_z(prn, t_tx)
        if z is not None:
            s = s - z * s / np.linalg.norm(s)               # z axis points to the Earth centre
        u = s_brdc - rx_ecef
        u = u / np.linalg.norm(u)
        return float(-(np.asarray(s_brdc) - s) @ u + C * (dt_brdc - dt))
