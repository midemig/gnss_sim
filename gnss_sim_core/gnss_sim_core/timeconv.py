"""Time scales.

Internal time scale: GPS seconds since the GPS epoch 1980-01-06 00:00:00 ("gps time", float).
ROS stamps and bag times are UTC (POSIX time: leap seconds not counted); GPS time = UTC + (TAI-UTC) - 19 s.

Leap second table: IERS Bulletin C. The last leap second was introduced on 2017-01-01 (TAI-UTC = 37 s,
GPS-UTC = 18 s). Bulletins up to the time of writing announced no new one; if one is announced, append it to
LEAP_SECONDS (or pass ``leap`` explicitly).
"""
import calendar

import numpy as np

GPS_EPOCH_UNIX = 315964800.0        # 1980-01-06T00:00:00Z as POSIX time
SECONDS_PER_WEEK = 604800.0
BDT_MINUS_GPST = -14.0              # BDT = GPST - 14 s (BDS ICD)
BDT_WEEK_OFFSET = 1356              # BDT week 0 = GPS week 1356 (2006-01-01)

# (POSIX time from which it applies, GPS - UTC [s])
LEAP_SECONDS = [
    (calendar.timegm((1981, 7, 1, 0, 0, 0)), 1), (calendar.timegm((1982, 7, 1, 0, 0, 0)), 2),
    (calendar.timegm((1983, 7, 1, 0, 0, 0)), 3), (calendar.timegm((1985, 7, 1, 0, 0, 0)), 4),
    (calendar.timegm((1988, 1, 1, 0, 0, 0)), 5), (calendar.timegm((1990, 1, 1, 0, 0, 0)), 6),
    (calendar.timegm((1991, 1, 1, 0, 0, 0)), 7), (calendar.timegm((1992, 7, 1, 0, 0, 0)), 8),
    (calendar.timegm((1993, 7, 1, 0, 0, 0)), 9), (calendar.timegm((1994, 7, 1, 0, 0, 0)), 10),
    (calendar.timegm((1996, 1, 1, 0, 0, 0)), 11), (calendar.timegm((1997, 7, 1, 0, 0, 0)), 12),
    (calendar.timegm((1999, 1, 1, 0, 0, 0)), 13), (calendar.timegm((2006, 1, 1, 0, 0, 0)), 14),
    (calendar.timegm((2009, 1, 1, 0, 0, 0)), 15), (calendar.timegm((2012, 7, 1, 0, 0, 0)), 16),
    (calendar.timegm((2015, 7, 1, 0, 0, 0)), 17), (calendar.timegm((2017, 1, 1, 0, 0, 0)), 18),
]


def leap_seconds(t_unix):
    """GPS - UTC [s] at POSIX time t_unix (scalar or array)."""
    t = np.asarray(t_unix, float)
    starts = np.array([s for s, _ in LEAP_SECONDS], float)
    vals = np.array([0] + [v for _, v in LEAP_SECONDS], float)
    out = vals[np.searchsorted(starts, t, side='right')]
    return out if out.ndim else float(out)


def unix_to_gps(t_unix, leap=None):
    """POSIX/UTC seconds (ROS stamp) -> GPS seconds since the GPS epoch."""
    t = np.asarray(t_unix, float)
    ls = leap_seconds(t) if leap is None else leap
    return t - GPS_EPOCH_UNIX + ls


def gps_to_unix(t_gps, leap=None):
    t = np.asarray(t_gps, float)
    if leap is None:
        # leap seconds are a step function of UTC; evaluating at t - 18 s is exact except within 18 s of a step
        ls = leap_seconds(t + GPS_EPOCH_UNIX - 18.0)
    else:
        ls = leap
    return t + GPS_EPOCH_UNIX - ls


def gps_to_week_tow(t_gps):
    t = np.asarray(t_gps, float)
    week = np.floor(t / SECONDS_PER_WEEK)
    return week.astype(int), t - week * SECONDS_PER_WEEK


def week_tow_to_gps(week, tow):
    return np.asarray(week, float) * SECONDS_PER_WEEK + np.asarray(tow, float)


def utc_calendar_to_gps(year, month, day, hour=0, minute=0, sec=0.0, leap=None):
    """UTC calendar date -> GPS seconds."""
    s = float(sec)
    t = calendar.timegm((int(year), int(month), int(day), int(hour), int(minute), 0)) + s
    return float(unix_to_gps(t, leap))


def gpst_calendar_to_gps(year, month, day, hour=0, minute=0, sec=0.0):
    """Calendar date read in the GPS time scale (RINEX GPS/Galileo epochs) -> GPS seconds."""
    t = calendar.timegm((int(year), int(month), int(day), int(hour), int(minute), 0)) + float(sec)
    return t - GPS_EPOCH_UNIX


def day_of_year(t_gps):
    import time
    tt = time.gmtime(float(gps_to_unix(t_gps)))
    return tt.tm_yday + (tt.tm_hour * 3600 + tt.tm_min * 60 + tt.tm_sec) / 86400.0
