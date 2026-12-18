"""Satellite positions and clocks from broadcast ephemerides.

- GPS, Galileo, QZSS, BeiDou MEO/IGSO: Keplerian elements + harmonic corrections (IS-GPS-200 Table 20-IV,
  Galileo OS SIS ICD 5.1.1, BDS-SIS-ICD B1I 5.2.4.12; BeiDou GEO with the -5 deg rotation of the same ICD).
- GLONASS: numerical integration (RK4, <= 60 s steps) of the PZ-90 equations of motion with the J2 term and
  the broadcast luni-solar accelerations (ICD GLONASS 5.1, A.3.1.2).
- Clock: polynomial + relativistic term - group delay for the single-frequency L1/E1/B1I/G1 user.

Positions are ECEF (WGS-84 ~ ITRF ~ PZ-90.11 at the cm level, differences neglected). All times in GPS seconds
(see timeconv.py).
"""
import numpy as np

from . import constants as K
from .timeconv import BDT_MINUS_GPST, SECONDS_PER_WEEK

# maximum |t - toe| for which an ephemeris is used [s] (nominal fit intervals; configurable via NavData use)
MAX_AGE = {'G': 4 * 3600.0, 'J': 2 * 3600.0, 'E': 4 * 3600.0, 'C': 2 * 3600.0, 'R': 1800.0}

_BDS_GEO = set(range(1, 6)) | set(range(59, 64))


def _healthy(rec):
    s = rec['sys']
    h = int(rec['health'])
    if s == 'E':
        return (h & 0x7) == 0          # E1-B data validity + signal health bits
    return h == 0


def _gal_e1_preferred(rec):
    # data sources: bit0 I/NAV E1-B, bit9 clock parameters for E5b,E1 (the E1 single frequency user's clock)
    return (int(rec['codes']) & 0x201) == 0x201


class Ephemerides:
    """Per-satellite record selection + vectorised position/clock evaluation."""

    def __init__(self, nav, systems=('G', 'R', 'E'), max_age=None, time_shift=None):
        self.nav = nav
        # per system: seconds subtracted from the evaluation time (ephemeris_provider: epochs later than the
        # available ephemerides are served by the orbit of one or more ground track repeat periods earlier)
        self.time_shift = dict(time_shift or {})
        self.systems = tuple(systems)
        self.max_age = dict(MAX_AGE, **(max_age or {}))
        self.glo_k = nav.glonass_channels()
        self._recs = {}
        for prn, recs in nav.records.items():
            if prn[0] not in self.systems:
                continue
            good = [r for r in recs if _healthy(r)]
            if prn[0] == 'E':
                pref = [r for r in good if _gal_e1_preferred(r)]
                good = pref or good
            if good:
                self._recs[prn] = (good, np.array([r['toe_gps'] for r in good]))

    @property
    def satellites(self):
        return sorted(self._recs)

    def select(self, prn, t):
        """index of the record used at each time (-1: none valid)."""
        recs, toe = self._recs[prn]
        t = np.atleast_1d(np.asarray(t, float))
        j = np.clip(np.searchsorted(toe, t), 1, len(toe)) if len(toe) > 1 else np.zeros(len(t), int)
        if len(toe) > 1:
            j = np.where(np.abs(t - toe[j - 1]) <= np.abs(t - toe[np.minimum(j, len(toe) - 1)]), j - 1,
                         np.minimum(j, len(toe) - 1))
        ok = np.abs(t - toe[j]) <= self.max_age[prn[0]]
        return np.where(ok, j, -1)

    def pos_clk(self, prn, t):
        """ECEF position (n, 3) and clock offset (n,) [s] of prn at GPS times t (n,); NaN where no ephemeris."""
        t = np.atleast_1d(np.asarray(t, float)) - self.time_shift.get(prn[0], 0.0)
        pos = np.full((len(t), 3), np.nan)
        clk = np.full(len(t), np.nan)
        if prn not in self._recs:
            return pos, clk
        recs, _ = self._recs[prn]
        idx = self.select(prn, t)
        for j in np.unique(idx[idx >= 0]):
            m = idx == j
            if prn[0] == 'R':
                pos[m], clk[m] = glonass_pos_clk(recs[j], t[m])
            else:
                pos[m], clk[m] = kepler_pos_clk(recs[j], t[m])
        return pos, clk

    def clock_poly(self, prn, t):
        """broadcast clock polynomial only (no relativistic term, no group delay) [s]: the quantity comparable with
        IGS precise clocks (ionosphere-free, relativistic correction excluded). NaN without ephemeris."""
        if prn not in self._recs:
            return np.nan
        recs, _ = self._recs[prn]
        t = t - self.time_shift.get(prn[0], 0.0)
        j = self.select(prn, t)[0]
        if j < 0:
            return np.nan
        r = recs[j]
        if prn[0] == 'R':
            return float(r['clk_bias'] + r['rel_freq_bias'] * (t - r['toe_gps']))
        dt = _wrap_week(t - r['toc_gps'])
        return float(r['af0'] + r['af1'] * dt + r['af2'] * dt * dt)

    def at_reception(self, t_rx, rx_ecef=None, prns=None, iterations=2):
        """Positions (S, 3) at the transmission time of the signal received at t_rx (scalar GPS time), in the
        ECEF frame of the reception time (Sagnac / Earth rotation during the flight), and clocks (S,).
        Without rx_ecef the light time is taken as 0.075 s (a typical MEO range)."""
        prns = self.satellites if prns is None else prns
        n = len(prns)
        pos = np.full((n, 3), np.nan)
        clk = np.full(n, np.nan)
        for i, p in enumerate(prns):
            tau = 0.075
            for _ in range(iterations + 1):
                x, c = self.pos_clk(p, t_rx - tau)
                x, c = x[0], c[0]
                if not np.isfinite(c):
                    break
                th = K.GPS_OMEGA_E * tau
                ct, st = np.cos(th), np.sin(th)
                x = np.array([ct * x[0] + st * x[1], -st * x[0] + ct * x[1], x[2]])
                if rx_ecef is None:
                    break
                tau = np.linalg.norm(x - rx_ecef) / K.C
            pos[i], clk[i] = x, c
        return pos, clk


def _wrap_week(dt):
    return dt - np.round(dt / SECONDS_PER_WEEK) * SECONDS_PER_WEEK


def kepler_pos_clk(rec, t):
    sys = rec['sys']
    if sys == 'E':
        mu, we = K.GAL_MU, K.GAL_OMEGA_E
    elif sys == 'C':
        mu, we = K.BDS_MU, K.BDS_OMEGA_E
    else:
        mu, we = K.GPS_MU, K.GPS_OMEGA_E
    t = np.asarray(t, float)
    tk = _wrap_week(t - rec['toe_gps'])
    a = rec['sqrt_a'] ** 2
    n = np.sqrt(mu / a ** 3) + rec['delta_n']
    m = rec['m0'] + n * tk
    e = rec['e']
    E = m.copy()
    for _ in range(30):
        dE = (m - E + e * np.sin(E)) / (1 - e * np.cos(E))
        E += dE
        if np.all(np.abs(dE) < 1e-14):
            break
    v = np.arctan2(np.sqrt(1 - e * e) * np.sin(E), np.cos(E) - e)
    phi = v + rec['omega']
    s2, c2 = np.sin(2 * phi), np.cos(2 * phi)
    u = phi + rec['cus'] * s2 + rec['cuc'] * c2
    r = a * (1 - e * np.cos(E)) + rec['crs'] * s2 + rec['crc'] * c2
    inc = rec['i0'] + rec['idot'] * tk + rec['cis'] * s2 + rec['cic'] * c2
    xp, yp = r * np.cos(u), r * np.sin(u)
    toe_tow = rec['toe']
    geo = sys == 'C' and int(rec['prn'][1:]) in _BDS_GEO
    if geo:
        om = rec['omega0'] + rec['omega_dot'] * tk - we * toe_tow
    else:
        om = rec['omega0'] + (rec['omega_dot'] - we) * tk - we * toe_tow
    co, so, ci, si = np.cos(om), np.sin(om), np.cos(inc), np.sin(inc)
    x = xp * co - yp * ci * so
    y = xp * so + yp * ci * co
    z = yp * si
    if geo:
        f = np.deg2rad(-5.0)
        yg = y * np.cos(f) + z * np.sin(f)
        zg = -y * np.sin(f) + z * np.cos(f)
        th = we * tk
        x, y, z = x * np.cos(th) + yg * np.sin(th), -x * np.sin(th) + yg * np.cos(th), zg
    pos = np.stack([x, y, z], axis=-1)
    dtc = _wrap_week(t - rec['toc_gps'])
    clk = rec['af0'] + rec['af1'] * dtc + rec['af2'] * dtc ** 2 + K.GPS_F_REL * e * rec['sqrt_a'] * np.sin(E)
    if sys == 'E':
        clk = clk - rec['tgd2']          # BGD(E1,E5b), I/NAV E1 single frequency
    else:
        clk = clk - rec['tgd']           # GPS/QZSS TGD, BeiDou TGD1 (B1I)
    return pos, clk


def _glo_deriv(s, acc):
    x, y, z, vx, vy, vz = s.T
    r2 = x * x + y * y + z * z
    r = np.sqrt(r2)
    mur3 = K.GLO_MU / (r2 * r)
    j = 1.5 * K.GLO_J2 * K.GLO_MU * K.GLO_AE ** 2 / (r2 * r2 * r)
    zz = 5 * z * z / r2
    w = K.GLO_OMEGA_E
    ax = -mur3 * x - j * x * (1 - zz) + w * w * x + 2 * w * vy + acc[0]
    ay = -mur3 * y - j * y * (1 - zz) + w * w * y - 2 * w * vx + acc[1]
    az = -mur3 * z - j * z * (3 - zz) + acc[2]
    return np.stack([vx, vy, vz, ax, ay, az], axis=-1)


def glonass_pos_clk(rec, t, max_step=60.0):
    t = np.asarray(t, float)
    dt = t - rec['toe_gps']
    nsteps = max(1, int(np.ceil(np.max(np.abs(dt)) / max_step))) if len(dt) else 1
    h = (dt / nsteps)[:, None]
    s = np.tile([rec['x'], rec['y'], rec['z'], rec['vx'], rec['vy'], rec['vz']], (len(t), 1)).astype(float)
    acc = (rec['ax'], rec['ay'], rec['az'])
    for _ in range(nsteps):
        k1 = _glo_deriv(s, acc)
        k2 = _glo_deriv(s + 0.5 * h * k1, acc)
        k3 = _glo_deriv(s + 0.5 * h * k2, acc)
        k4 = _glo_deriv(s + h * k3, acc)
        s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    clk = rec['clk_bias'] + rec['rel_freq_bias'] * dt
    return s[:, :3], clk


__all__ = ['Ephemerides', 'kepler_pos_clk', 'glonass_pos_clk', 'BDT_MINUS_GPST']
