"""Local frame around a configurable geodetic origin (pymap3d, WGS-84): ENU, optionally rotated about the up axis.

rotation_deg: a vector with ENU components (e, n) has frame components (cos r e - sin r n, sin r e + cos r n), i.e.
the coordinates are the ENU ones rotated counter-clockwise by r and the frame's axes point r clockwise of east and
north. A scene frame that is not north-aligned (the URJC world: 1.37 deg, report_phase6.md) is described by it; every
conversion of this class works in the frame's axes, and az_el() of a frame direction plus rotation_deg is the true
azimuth (frame.az_el does both).
"""
import numpy as np
import pymap3d as pm


class LocalFrame:
    def __init__(self, lat, lon, h, rotation_deg=0.0):
        self.lat, self.lon, self.h = float(lat), float(lon), float(h)
        self.rotation_deg = float(rotation_deg or 0.0)
        self.origin_ecef = np.array(pm.geodetic2ecef(self.lat, self.lon, self.h))
        la, lo = np.deg2rad(self.lat), np.deg2rad(self.lon)
        # rows: east, north, up unit vectors in ECEF
        enu = np.array([[-np.sin(lo), np.cos(lo), 0.0],
                        [-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)],
                        [np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)]])
        r = np.deg2rad(self.rotation_deg)
        self.Rz = np.array([[np.cos(r), -np.sin(r), 0.0], [np.sin(r), np.cos(r), 0.0], [0.0, 0.0, 1.0]])
        # rows: the frame's x, y, z unit vectors in ECEF
        self.R = self.Rz @ enu

    @classmethod
    def from_origin(cls, origin):
        """from the configuration's origin: {lat, lon, h, rotation_deg (optional)}."""
        return cls(origin['lat'], origin['lon'], origin['h'], origin.get('rotation_deg', 0.0))

    def _to_frame(self, e, n, u):
        p = np.stack([np.asarray(e, float), np.asarray(n, float), np.asarray(u, float)], axis=-1)
        return p @ self.Rz.T if self.rotation_deg else p

    def _to_enu(self, p):
        p = np.asarray(p, float)
        return p @ self.Rz if self.rotation_deg else p

    def ecef2enu(self, xyz):
        x = np.asarray(xyz, float)
        return self._to_frame(*pm.ecef2enu(x[..., 0], x[..., 1], x[..., 2], self.lat, self.lon, self.h))

    def enu2ecef(self, enu):
        p = self._to_enu(enu)
        x, y, z = pm.enu2ecef(p[..., 0], p[..., 1], p[..., 2], self.lat, self.lon, self.h)
        return np.stack([x, y, z], axis=-1)

    def enu2geodetic(self, enu):
        p = self._to_enu(enu)
        la, lo, h = pm.enu2geodetic(p[..., 0], p[..., 1], p[..., 2], self.lat, self.lon, self.h)
        return np.stack([la, lo, h], axis=-1)

    def geodetic2enu(self, lat, lon, h):
        return self._to_frame(*pm.geodetic2enu(lat, lon, h, self.lat, self.lon, self.h))

    def directions(self, rx_enu, sat_ecef):
        """Unit line-of-sight vectors (in this frame's axes) from rx_enu (3,) to sat_ecef (S, 3)."""
        d = np.asarray(sat_ecef, float) - self.enu2ecef(np.asarray(rx_enu, float))
        d = d @ self.R.T
        return d / np.linalg.norm(d, axis=-1, keepdims=True)

    def az_el(self, u):
        """true azimuth (from north, clockwise) and elevation [deg] of unit vectors in this frame's axes."""
        az, el = az_el(u)
        return (az + self.rotation_deg) % 360.0, el


def az_el(u_enu):
    """Azimuth (from north, clockwise) and elevation [deg] of ENU unit vectors."""
    u = np.asarray(u_enu, float)
    az = np.rad2deg(np.arctan2(u[..., 0], u[..., 1])) % 360.0
    el = np.rad2deg(np.arcsin(np.clip(u[..., 2], -1, 1)))
    return az, el


def unit_from_az_el(az_deg, el_deg):
    a, e = np.deg2rad(az_deg), np.deg2rad(el_deg)
    return np.stack([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)], axis=-1)
