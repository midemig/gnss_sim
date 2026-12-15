"""Minimal SP3-c/d reader (positions only), used to check the broadcast orbits against precise ones."""
import gzip

import numpy as np

from .timeconv import gpst_calendar_to_gps


def read_sp3(path):
    """-> (times (n,) GPS s, {'G01': (n, 3) ECEF m, NaN when missing}); clocks are not read.
    SP3 epochs are in the file's time system (GPS for IGS products)."""
    opener = gzip.open if str(path).endswith('.gz') else open
    times, rows = [], {}
    with opener(path, 'rt') as fh:
        for line in fh:
            if line.startswith('*'):
                f = line[1:].split()
                times.append(gpst_calendar_to_gps(int(f[0]), int(f[1]), int(f[2]), int(f[3]), int(f[4]),
                                                  float(f[5])))
            elif line.startswith('P') and times:
                prn = line[1:4].replace(' ', '0')
                xyz = [float(line[4 + 14 * k:18 + 14 * k]) for k in range(3)]
                v = np.array(xyz) * 1e3
                if np.all(np.array(xyz) == 0.0):
                    v[:] = np.nan
                rows.setdefault(prn, {})[len(times) - 1] = v
    t = np.array(times)
    out = {}
    for prn, d in rows.items():
        a = np.full((len(t), 3), np.nan)
        for i, v in d.items():
            a[i] = v
        out[prn] = a
    return t, out
