"""Datum of a reference station's coordinates: the broadcast orbits (and so the simulator's frames) are ITRF/WGS-84,
but a network base in Europe broadcasts ETRS89 (ETRF2000 in Spain), which is fixed to the Eurasian plate and drifts
from ITRF ~2.5 cm/yr (0.98 m north-east in Madrid at the end of 2026). An RTK/DGNSS rover outputs the base's datum.
Needs pyproj (time-dependent Helmert ETRF2000 -> ITRF2020, no grids)."""
import calendar
import os
import time

import numpy as np


def decimal_year(t_unix):
    t = time.gmtime(float(t_unix))
    y0, y1 = calendar.timegm((t.tm_year, 1, 1, 0, 0, 0)), calendar.timegm((t.tm_year + 1, 1, 1, 0, 0, 0))
    return t.tm_year + (float(t_unix) - y0) / (y1 - y0)


def etrs89_to_itrf(lat, lon, h, epoch):
    """ETRF2000 (ETRS89 of the Spanish networks) -> ITRF2020 geodetic at epoch (decimal year)."""
    if os.path.isdir('/usr/share/proj'):
        os.environ.setdefault('PROJ_DATA', '/usr/share/proj')
    import pyproj
    t = pyproj.Transformer.from_crs('EPSG:7931', 'EPSG:9989', always_xy=True)
    lo, la, hh, _ = t.transform(np.asarray(lon, float), np.asarray(lat, float), np.asarray(h, float),
                                np.full(np.shape(lat), float(epoch)))
    return la, lo, hh


def true_position(lat, lon, h, datum='ITRF', t_unix=None):
    """the ITRF position of a station whose coordinates are given in datum ('ITRF' | 'ETRS89')."""
    if str(datum).upper() in ('ITRF', 'WGS84', 'WGS-84'):
        return float(lat), float(lon), float(h)
    if str(datum).upper() in ('ETRS89', 'ETRF2000'):
        la, lo, hh = etrs89_to_itrf(lat, lon, h, decimal_year(time.time() if t_unix is None else t_unix))
        return float(la), float(lo), float(hh)
    raise ValueError('unknown datum %r' % datum)
