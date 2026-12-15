"""RINEX 3.0x / 4.0x broadcast navigation reader (pure Python + numpy).

Reads the ephemerides of GPS (LNAV), Galileo (I/NAV, F/NAV), BeiDou (D1/D2), QZSS (LNAV) and GLONASS (FDMA), and
the Klobuchar coefficients (RINEX 3 header ``IONOSPHERIC CORR`` GPSA/GPSB, RINEX 4 ``> ION`` LNAV records).
SBAS and the RINEX 4 CNAV/CNV1-3 messages are skipped.

Returned record fields use the RINEX names (lower case); times are converted to GPS seconds (``toe_gps``,
``toc_gps``), see ephemeris.py for their use.
"""
import gzip

import numpy as np

from .timeconv import (BDT_MINUS_GPST, BDT_WEEK_OFFSET, gpst_calendar_to_gps, utc_calendar_to_gps,
                       week_tow_to_gps)

_KEPLER_FIELDS = ['af0', 'af1', 'af2',
                  'iode', 'crs', 'delta_n', 'm0',
                  'cuc', 'e', 'cus', 'sqrt_a',
                  'toe', 'cic', 'omega0', 'cis',
                  'i0', 'crc', 'omega', 'omega_dot',
                  'idot', 'codes', 'week', 'flag',
                  'accuracy', 'health', 'tgd', 'tgd2',
                  'tx_time', 'fit']
_GLO_FIELDS = ['clk_bias', 'rel_freq_bias', 'frame_time',
               'x', 'vx', 'ax', 'health',
               'y', 'vy', 'ay', 'freq_num',
               'z', 'vz', 'az', 'age']


def _f(s):
    s = s.strip()
    if not s:
        return 0.0
    return float(s.replace('D', 'E').replace('d', 'e'))


def _values(line, first=False):
    """The 19-char numeric fields of a navigation line (first line: after the SV and epoch)."""
    start = 23 if first else 4
    out = []
    for k in range(4 if not first else 3):
        a = start + 19 * k
        out.append(_f(line[a:a + 19]) if a < len(line.rstrip('\n')) else 0.0)
    return out


def _epoch(line):
    y, mo, d, h, mi = (int(line[4:8]), int(line[9:11]), int(line[12:14]), int(line[15:17]), int(line[18:20]))
    s = float(line[21:23])
    return y, mo, d, h, mi, s


class NavData:
    """Ephemerides and ionospheric coefficients of one or more RINEX navigation files."""

    def __init__(self):
        self.records = {}                   # 'G05' -> list of dicts
        self.iono_gps_alpha = None
        self.iono_gps_beta = None
        self.leap_seconds = None
        self.version = None

    # ------------------------------------------------------------------ reading
    @classmethod
    def from_files(cls, paths):
        nav = cls()
        for p in ([paths] if isinstance(paths, str) else paths):
            nav.read(p)
        return nav

    def read(self, path):
        opener = gzip.open if str(path).endswith('.gz') else open
        with opener(path, 'rt', errors='replace') as fh:
            lines = fh.read().splitlines()
        i = 0
        while i < len(lines):
            line = lines[i]
            label = line[60:].strip()
            if label == 'RINEX VERSION / TYPE':
                self.version = float(line[:9])
            elif label == 'IONOSPHERIC CORR':
                vals = [_f(line[5 + 12 * k:17 + 12 * k]) for k in range(4)]
                if line[:4] == 'GPSA':
                    self.iono_gps_alpha = vals
                elif line[:4] == 'GPSB':
                    self.iono_gps_beta = vals
            elif label == 'LEAP SECONDS':
                self.leap_seconds = int(line[:6])
            elif label == 'END OF HEADER':
                i += 1
                break
            i += 1
        if self.version is None:
            raise ValueError('%s: not a RINEX file' % path)
        if self.version >= 4.0:
            self._read_v4(lines, i)
        else:
            self._read_v3(lines, i)
        for k in self.records:
            self.records[k].sort(key=lambda r: r['toe_gps'])

    def _n_orbit_lines(self, sys, msg=None):
        if sys == 'R':
            return 4 if (self.version >= 3.05) else 3
        if sys in 'SI':
            return 3 if sys == 'S' else 7
        return 7

    def _read_v3(self, lines, i):
        while i < len(lines):
            line = lines[i]
            if not line.strip():
                i += 1
                continue
            sys = line[0]
            n = self._n_orbit_lines(sys)
            block = lines[i:i + 1 + n]
            i += 1 + n
            self._add(sys, block)

    def _read_v4(self, lines, i):
        while i < len(lines):
            line = lines[i]
            if not line.startswith('>'):
                i += 1
                continue
            parts = line[1:].split()
            j = i + 1
            while j < len(lines) and not lines[j].startswith('>'):
                j += 1
            block = lines[i + 1:j]
            i = j
            if parts[0] == 'EPH' and len(parts) >= 3:
                if parts[2] in ('LNAV', 'INAV', 'FNAV', 'D1', 'D2', 'FDMA'):
                    self._add(parts[1][0], block)
            elif parts[0] == 'ION' and len(parts) >= 3 and parts[1][0] == 'G' and parts[2] == 'LNAV':
                v = _values(block[0], first=True) + _values(block[1]) + _values(block[2])
                self.iono_gps_alpha = v[0:4]
                self.iono_gps_beta = v[4:8]

    def _add(self, sys, block):
        if sys not in 'GRECJ' or not block:
            return
        head = block[0]
        prn = head[:3].replace(' ', '0')
        vals = _values(head, first=True)
        for ln in block[1:]:
            vals += _values(ln)
        ep = _epoch(head)
        if sys == 'R':
            rec = dict(zip(_GLO_FIELDS, vals))
            rec['toe_gps'] = utc_calendar_to_gps(*ep)          # GLONASS epochs are UTC in RINEX
            rec['toc_gps'] = rec['toe_gps']
            for k in ('x', 'vx', 'ax', 'y', 'vy', 'ay', 'z', 'vz', 'az'):
                rec[k] *= 1e3                                    # km -> m
        else:
            rec = dict(zip(_KEPLER_FIELDS, vals))
            if sys == 'C':
                rec['toc_gps'] = gpst_calendar_to_gps(*ep) - BDT_MINUS_GPST
                rec['toe_gps'] = week_tow_to_gps(rec['week'] + BDT_WEEK_OFFSET, rec['toe']) - BDT_MINUS_GPST
            else:
                # Galileo week is aligned with the GPS week in RINEX; QZSS uses GPS time
                rec['toc_gps'] = gpst_calendar_to_gps(*ep)
                rec['toe_gps'] = float(week_tow_to_gps(rec['week'], rec['toe']))
                # guard against week rollover between toc and toe
                d = rec['toe_gps'] - rec['toc_gps']
                if abs(d) > 302400:
                    rec['toe_gps'] -= np.sign(d) * 604800.0
        rec['sys'] = sys
        rec['prn'] = prn
        self.records.setdefault(prn, []).append(rec)

    # ------------------------------------------------------------------ queries
    @property
    def satellites(self):
        return sorted(self.records)

    def klobuchar(self):
        if self.iono_gps_alpha is None or self.iono_gps_beta is None:
            return None
        return np.array(self.iono_gps_alpha), np.array(self.iono_gps_beta)

    def glonass_channels(self):
        """'R05' -> FDMA frequency number k (from the ephemerides)."""
        return {p: int(r[0]['freq_num']) for p, r in self.records.items() if p[0] == 'R'}
