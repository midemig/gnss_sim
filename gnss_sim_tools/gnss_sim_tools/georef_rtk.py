"""Georeference of the URJC world frame from the RTK recordings of 2026-12-22.

    python -m gnss_sim_tools.georef_rtk [--bags /mnt/disco/ClaudeData] [--map <campus Bonxai pcd>] [--out data/urjc/rtk]

The world frame (Gazebo urjc_campus_scan.world, the scene, the routes and ground truths) is the frame of the campus
lidar map (map frame of the 13-11 recordings through old2new and map2world, data/urjc/frames.yaml). Its georeference
came from a pose graph anchored on single-point GNSS. Here every lidar scan of the RTK bags taken in RTK fixed is
localized against that map (ICP, point to plane, seeded at the RTK position) and the antenna pose in the world is
paired with its RTK position. The RTK positions are in the base's datum (MAD1: ETRS89, realization ETRF2000) and are
converted to ITRF2020 at the epoch of the recording (the frame of the broadcast orbits, ~0.98 m north-east in
2026). A rigid 2D transform world = R(rotation) ENU_ITRF(old origin) + t fitted to the pairs gives the new
origin (the geodetic point at world (0, 0)) and origin.rotation_deg (gnss_sim_core.frames.LocalFrame).

Output: <out>/georef.yaml (transform, new origin, residuals) and <out>/georef_pairs.npz. Needs the bags (lidar) and
the campus map; open3d and pyproj.
"""
import argparse
import os

import numpy as np
import pymap3d as pm
import yaml
from gnss_sim_core.datum import decimal_year, etrs89_to_itrf

from . import urjc
from .bagio import read_messages

LEVER = np.array([-0.24, 0.095])           # base_footprint -> gps_link (xy)
LIDAR = np.array([-0.118, 0.0, 0.559])     # base_footprint -> front_laser_link
# the bags with RTK fixed epochs inside the map (123022: the map does not cover the outside of the north facade;
# 123248 never fixes)
BAGS = ('121547', '122155')
MAP = os.path.expanduser('~/inout_ws/src/easynav_inout_localization/easynav_hybrid_localizer/maps/'
                         'urjc_campus_bonxai.pcd')


def read_pcd(path):
    raw = open(path, 'rb').read()
    i = raw.index(b'DATA binary\n') + 12
    return np.frombuffer(raw[i:], dtype='<f4').reshape(-1, 3).astype(float)


def map_in_world(path):
    fr = urjc.frames()
    P = urjc.old2new(read_pcd(path), fr)
    return np.c_[urjc.map2world_xy(P[:, :2], fr), P[:, 2]]


def _cloud(msg):
    f = {x.name: x.offset for x in msg.fields}
    b = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)
    g = lambda n: b[:, f[n]:f[n] + 4].copy().view(np.float32).ravel()  # noqa: E731
    P = np.c_[g('x'), g('y'), g('z')].astype(float)
    P = P[np.isfinite(P).all(1)]
    r = np.linalg.norm(P, axis=1)
    return P[(r > 1.0) & (r < 40)]


def _pose(x, y, z, yaw):
    T = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [x, y, z]
    return T


def _rot(yaw, v):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def localize(bag_dir, d, Mw, origin, seed_offset, every=3.0, min_fitness=0.4):
    """ICP of the scans taken in RTK fixed -> rows (t, ENU_itrf x, y (old origin), world x, y, yaw, fitness, rmse)."""
    import open3d as o3d
    p = d['pvt']
    fixed = ((p[:, 12].astype(int) >> 6) & 3) == 2
    la, lo, hh = etrs89_to_itrf(p[:, 3], p[:, 4], p[:, 5], decimal_year(p[0, 1]))
    e = np.c_[pm.geodetic2enu(la, lo, hh, *origin)]
    utc = p[:, 1]
    rows, last = [], -1e9
    for _, _, m in read_messages(bag_dir, ['/front_laser/points']):
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        k = np.searchsorted(utc, ts)
        if ts - last < every or k < 2 or k >= len(utc) - 2 or not (fixed[k - 1] and fixed[k]):
            continue
        last = ts
        ant = np.array([np.interp(ts, utc, e[:, i]) for i in range(2)])
        guess = ant + seed_offset
        sel = np.hypot(Mw[:, 0] - guess[0], Mw[:, 1] - guess[1]) < 45
        if sel.sum() < 5000:
            continue
        tgt = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(Mw[sel]))
        tgt.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.8, max_nn=30))
        src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(_cloud(m) + LIDAR)).voxel_down_sample(0.2)
        v = e[min(k + 2, len(e) - 1), :2] - e[max(k - 2, 0), :2]
        yaws = [np.arctan2(v[1], v[0])] if np.hypot(*v) > 1.0 else np.radians(np.arange(0, 360, 15))
        near = Mw[sel][np.hypot(Mw[sel, 0] - guess[0], Mw[sel, 1] - guess[1]) < 3, 2]
        z0 = np.percentile(near, 5) if len(near) else 0.0
        best = None
        for y0 in yaws:
            base = guess - _rot(y0, LEVER)
            T = _pose(base[0], base[1], z0, y0)
            for dist in (2.0, 1.0, 0.5, 0.3):
                r = o3d.pipelines.registration.registration_icp(
                    src, tgt, dist, T, o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                    o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
                T = r.transformation
            tie = abs(r.fitness - best[1]) < 0.02 if best is not None else False
            if best is None or r.fitness > best[1] + 0.02 or (tie and r.inlier_rmse < best[2]):
                best = (T, r.fitness, r.inlier_rmse)
        T, fit, rmse = best
        if fit < min_fitness:
            continue
        yaw = np.arctan2(T[1, 0], T[0, 0])
        w = T[:2, 3] + _rot(yaw, LEVER)
        rows.append([ts, ant[0], ant[1], w[0], w[1], yaw, fit, rmse])
    return np.array(rows, float).reshape(-1, 8)


def fit_rigid(A, B):
    """B = R A + t (2D, least squares)."""
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, mb - R @ ma


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--bags', default='/mnt/disco/ClaudeData')
    ap.add_argument('--map', default=MAP)
    ap.add_argument('--out', default=os.path.join(urjc.REPO, 'data', 'urjc', 'rtk'))
    ap.add_argument('--seed-offset', nargs=2, type=float, default=(-0.6, 3.0),
                    help='world - RTK offset to seed the ICP (the old georeference is ~3 m off)')
    a = ap.parse_args(argv)
    fr = urjc.frames()
    origin = (fr['world_latlon_old'][0], fr['world_latlon_old'][1], fr['world_h_old']) \
        if 'world_latlon_old' in fr else (fr['world_latlon'][0], fr['world_latlon'][1], 730.25)
    Mw = map_in_world(a.map)
    pairs = {}
    for b in BAGS:
        d = dict(np.load(os.path.join(urjc.REPO, 'data', 'urjc', 'rtk', 'rtk_%s.npz' % b)))
        pairs[b] = localize(os.path.join(a.bags, 'summit_20261222_%s' % b), d, Mw, origin, np.array(a.seed_offset))
        print(b, len(pairs[b]), 'pairs')
    # one weight per place: the static bag counts once
    A = np.vstack([pairs['121547'][:, 1:3].mean(0, keepdims=True), pairs['122155'][:, 1:3]])
    B = np.vstack([pairs['121547'][:, 3:5].mean(0, keepdims=True), pairs['122155'][:, 3:5]])
    R, t = fit_rigid(A, B)
    res = B - (A @ R.T + t)
    rot = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    e0 = -(R.T @ t)                                         # old-origin ENU (ITRF) of world (0, 0)
    lat0, lon0, _ = pm.enu2geodetic(e0[0], e0[1], 0.0, *origin)
    out = dict(
        description='world (Gazebo urjc_campus_scan, scene) = R(rotation) * ENU_ITRF2020(old origin) + t, from '
                    'lidar scans of the 2026-12-22 RTK recordings localized on the campus map (georef_rtk.py)',
        old_origin=dict(lat=float(origin[0]), lon=float(origin[1]), h=float(origin[2])),
        rotation_deg=round(rot, 4), t_m=[round(float(v), 3) for v in t],
        new_origin=dict(lat=round(float(lat0), 8), lon=round(float(lon0), 8), h=float(origin[2]),
                        rotation_deg=round(rot, 4)),
        places=int(len(A)), residual_rms_m=round(float(np.sqrt(np.mean(np.sum(res ** 2, 1)))), 3),
        residual_max_m=round(float(np.max(np.hypot(*res.T))), 3),
        datum='RTK positions (ETRS89/ETRF2000 of MAD1) converted to ITRF2020 at the epoch of the recording')
    os.makedirs(a.out, exist_ok=True)
    yaml.safe_dump(out, open(os.path.join(a.out, 'georef.yaml'), 'w'), sort_keys=False)
    np.savez_compressed(os.path.join(a.out, 'georef_pairs.npz'), **pairs, A=A, B=B, residual=res)
    print(yaml.safe_dump(out, sort_keys=False))


if __name__ == '__main__':
    main()
