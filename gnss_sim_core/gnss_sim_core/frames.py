"""Local ENU frame around a configurable geodetic origin (pymap3d, WGS-84)."""
import numpy as np
import pymap3d as pm


class LocalFrame:
    def __init__(self, lat, lon, h):
        self.lat, self.lon, self.h = float(lat), float(lon), float(h)
        self.origin_ecef = np.array(pm.geodetic2ecef(self.lat, self.lon, self.h))
        la, lo = np.deg2rad(self.lat), np.deg2rad(self.lon)
        # rows: east, north, up unit vectors in ECEF
        self.R = np.array([[-np.sin(lo), np.cos(lo), 0.0],
                           [-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)],
                           [np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)]])

    def ecef2enu(self, xyz):
        x = np.asarray(xyz, float)
        e, n, u = pm.ecef2enu(x[..., 0], x[..., 1], x[..., 2], self.lat, self.lon, self.h)
        return np.stack([e, n, u], axis=-1)

    def enu2ecef(self, enu):
        p = np.asarray(enu, float)
        x, y, z = pm.enu2ecef(p[..., 0], p[..., 1], p[..., 2], self.lat, self.lon, self.h)
        return np.stack([x, y, z], axis=-1)

    def enu2geodetic(self, enu):
        p = np.asarray(enu, float)
        la, lo, h = pm.enu2geodetic(p[..., 0], p[..., 1], p[..., 2], self.lat, self.lon, self.h)
        return np.stack([la, lo, h], axis=-1)

    def geodetic2enu(self, lat, lon, h):
        e, n, u = pm.geodetic2enu(lat, lon, h, self.lat, self.lon, self.h)
        return np.stack([np.asarray(e), np.asarray(n), np.asarray(u)], axis=-1)

    def directions(self, rx_enu, sat_ecef):
        """Unit line-of-sight vectors (in this frame's ENU axes) from rx_enu (3,) to sat_ecef (S, 3)."""
        d = np.asarray(sat_ecef, float) - self.enu2ecef(np.asarray(rx_enu, float))
        d = d @ self.R.T
        return d / np.linalg.norm(d, axis=-1, keepdims=True)


def az_el(u_enu):
    """Azimuth (from north, clockwise) and elevation [deg] of ENU unit vectors."""
    u = np.asarray(u_enu, float)
    az = np.rad2deg(np.arctan2(u[..., 0], u[..., 1])) % 360.0
    el = np.rad2deg(np.arcsin(np.clip(u[..., 2], -1, 1)))
    return az, el


def unit_from_az_el(az_deg, el_deg):
    a, e = np.deg2rad(az_deg), np.deg2rad(el_deg)
    return np.stack([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)], axis=-1)
