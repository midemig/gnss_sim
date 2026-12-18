"""Automatic broadcast ephemerides: the multi-GNSS navigation file of the simulated date, downloaded from the IGS data
centre at BKG and cached (default when the configuration lists no RINEX file).

- past days: BRDC00IGS_R (IGS daily merge), falling back to BRDC00WRD_S / _R;
- the current day: BRDC00WRD_S / _R, which BKG updates during the day (~15-30 min behind real time); the file is
  downloaded again when the simulated epoch gets ahead of its latest GLONASS record (GLONASS ephemerides are valid
  +-15 min) and at most every refresh_s;
- epochs in the first hours of a day also load the previous day (ephemerides valid across midnight);
- the current day's file (built by BKG from real-time streams) has no Klobuchar coefficients: they are taken from
  the most recent IGS daily file (the broadcast coefficients change little from day to day).
- epochs later than now (a session planned for a future date; extrapolate_future): there is no ephemeris yet. The
  orbits are taken from the latest complete day, k ground track repeat periods earlier (REPEAT_S per constellation:
  the satellite is then over the same point of the Earth), k the smallest that reaches the available data. This
  reproduces the sky geometry to about 1 degree (the repeat periods are nominal and drift between satellites); it
  is NOT an orbit prediction: clocks and orbit errors are those of the source day. ASSUMPTION.
Standard library only (urllib). Offline with an empty cache: a clear error naming the file to provide.
"""
import os
import time
import urllib.request

import numpy as np

from .rinex import NavData
from .timeconv import gps_to_unix

BASE = 'https://igs.bkg.bund.de/root_ftp/IGS/BRDC/{y}/{doy:03d}/'
NAMES = ('BRDC00IGS_R_{y}{doy:03d}0000_01D_MN.rnx.gz', 'BRDC00WRD_S_{y}{doy:03d}0000_01D_MN.rnx.gz',
         'BRDC00WRD_R_{y}{doy:03d}0000_01D_MN.rnx.gz')


# nominal ground track repeat periods [s]: GPS 2 revolutions (measured mean, Agnew & Larson 2007, GPS Solutions 11:
# 86154 s, 10 s less than a sidereal day), QZSS 1 sidereal day, GLONASS 17 revolutions of 40544 s (8 sidereal days),
# Galileo 17 revolutions of 50682.7 s (10 sidereal days), BeiDou 7 sidereal days (13 MEO revolutions, IGSO/GEO daily)
REPEAT_S = {'G': 86154.0, 'J': 86164.1, 'R': 689248.0, 'E': 861606.0, 'C': 603200.0}


def default_cache():
    return os.path.join(os.environ.get('XDG_CACHE_HOME', os.path.expanduser('~/.cache')), 'gnss_sim', 'rinex')


class AutoEphemeris:
    def __init__(self, cache_dir=None, refresh_s=300.0, timeout_s=20.0, extrapolate_future=True):
        self.cache = cache_dir or default_cache()
        self.extrapolate = extrapolate_future
        self.shift = {}              # system -> seconds (future epochs: evaluation time = t - shift)
        self._limit = None           # latest epoch with ephemerides when the first future epoch was asked
        self.refresh_s = refresh_s
        self.timeout = timeout_s
        self.loaded = {}             # (y, doy) -> (path, download time)
        self.last_try = {}

    def _day(self, t_unix):
        tt = time.gmtime(t_unix)
        return tt.tm_year, tt.tm_yday

    def _fetch(self, y, doy, today):
        os.makedirs(self.cache, exist_ok=True)
        names = NAMES[1:] + NAMES[:1] if today else NAMES
        err = None
        for n in names:
            name = n.format(y=y, doy=doy)
            path = os.path.join(self.cache, name)
            if os.path.exists(path) and not today:
                return path
            try:
                urllib.request.urlretrieve(BASE.format(y=y, doy=doy) + name, path + '.part')
                os.replace(path + '.part', path)
                return path
            except Exception as e:  # noqa: BLE001  (HTTP 404 for a file not published yet, network errors)
                err = e
                if os.path.exists(path):
                    return path                      # offline: use the cached copy
        raise RuntimeError('no broadcast ephemeris for %04d day %03d (%s); download it or set ephemeris.rinex'
                           % (y, doy, err))

    def files_for(self, t_gps, latest_glo_toe=None):
        """paths covering t_gps; refreshes the current day's file when needed. -> (paths, changed)"""
        t_unix = float(gps_to_unix(t_gps))
        now = time.time()
        if self.extrapolate and t_unix > now:
            return self._future(t_unix, now)
        was_future, self.shift = bool(self.shift), {}
        days = [self._day(t_unix)]
        if (t_unix % 86400) < 4 * 3600:
            days.insert(0, self._day(t_unix - 86400))
        changed = False
        for y, doy in days:
            today = (y, doy) == self._day(now)
            have = self.loaded.get((y, doy))
            stale = today and have is not None and latest_glo_toe is not None and t_gps > latest_glo_toe + 900 and \
                now - have[1] > self.refresh_s and now - self.last_try.get((y, doy), 0) > self.refresh_s
            if have is None or stale:
                self.last_try[(y, doy)] = now
                path = self._fetch(y, doy, today)
                self.loaded[(y, doy)] = (path, now)
                changed = True
        return [self.loaded[d][0] for d in days], changed or was_future

    def _future(self, t_unix, now):
        """files and time shifts for an epoch later than now (module docstring)."""
        if self._limit is None:
            self._limit = np.floor(now / 86400.0) * 86400.0 - 1800.0     # the end of yesterday (UTC)
        shift = {s: float(np.ceil((t_unix - self._limit) / T) * T) for s, T in REPEAT_S.items()}
        days = []
        for s in sorted(shift):
            ts = t_unix - shift[s]
            for d in ([self._day(ts - 86400)] if (ts % 86400) < 4 * 3600 else []) + [self._day(ts)]:
                if d not in days:
                    days.append(d)
        changed = shift != self.shift
        for d in days:
            if d not in self.loaded:
                self.loaded[d] = (self._fetch(d[0], d[1], False), now)
                changed = True
        self.shift = shift
        return [self.loaded[d][0] for d in days], changed

    def klobuchar_from_recent(self, t_unix, days_back=5):
        for k in range(1, days_back + 1):
            y, doy = self._day(t_unix - 86400 * k)
            name = NAMES[0].format(y=y, doy=doy)
            path = os.path.join(self.cache, name)
            try:
                if not os.path.exists(path):
                    urllib.request.urlretrieve(BASE.format(y=y, doy=doy) + name, path + '.part')
                    os.replace(path + '.part', path)
                nav = NavData.from_files([path])
                if nav.klobuchar() is not None:
                    return nav.klobuchar()
            except Exception:  # noqa: BLE001
                continue
        return None

    def load(self, t_gps, latest_glo_toe=None):
        paths, changed = self.files_for(t_gps, latest_glo_toe)
        if not changed:
            return None, paths
        nav = NavData.from_files(paths)
        if nav.klobuchar() is None:
            k = self.klobuchar_from_recent(float(gps_to_unix(t_gps)))
            if k is not None:
                nav.iono_gps_alpha, nav.iono_gps_beta = list(k[0]), list(k[1])
        return nav, paths
