"""URJC scene v2: building envelopes from public data instead of the Gazebo models.

    python -m gnss_sim_tools.catastro_scene [--fetch] [--vegetation gazebo|ndsm] [--out data/urjc/urjc_scene_v2.npz]

Sources (cached in data/urjc/sources/, --fetch downloads them again):
- Building parts with their number of floors above ground: Spanish Cadastre INSPIRE WFS (BU:BuildingPart of
  parcel 0595101VK3509N, ETRS89 / UTM 30N), http://ovc.catastro.meh.es/INSPIRE/wfsBU.aspx
- Heights above ground: IGN normalised digital surface models (MDSn, 2.5 m, integer metres, ETRS89 / UTM 30N),
  WCS https://wcs-mds.idee.es/mds, coverages mdsn_e025 (buildings) and mdsn_v025 (vegetation).
Construction:
- Catastro footprints (ETRS89 / UTM 30N) moved to the world frame with its georeference (inverse UTM, ETRF2000 ->
  ITRF2020, the world's LocalFrame with its rotation: urjc.etrs89_utm_to_world). Until 2026-12-23 they went through
  "UTM minus utm_origin" + map2world, which missed the 1.37 deg rotation and ~3 m offset of the lidar map's
  georeference, and needed a shift of (-0.6, +3.2) m; the residual shift that aligns them with the walls of the
  lidar scan of building 3 is still estimated and applied (now a few decimetres);
- each part extruded from the ground to its height: median of the MDSn building pixels inside it, or floors x the
  storey height when there are fewer than min_pixels (storey height = the median ratio over the parts that have
  both); one horizontal slab per storey (floors - 1), so that a ray from the ground floor crosses every slab;
- ground: the Gazebo world's ground meshes; vegetation: the Gazebo crowns or columns from the MDSn vegetation
  (crown from crown_base_fraction x height to the height, outside buildings).
"""
import argparse
import os
import re

import numpy as np

from gnss_sim_core.pointcloud import point_in_polygon, voxel_mesh, voxelize
from gnss_sim_core.scene import CONCRETE, FACADE, GROUND, VEGETATION, Scene, extrude_footprint

from . import urjc

SRC = os.path.join(urjc.DATA, 'sources')
PARCEL = '0595101VK3509N'
CATASTRO_URL = ('http://ovc.catastro.meh.es/INSPIRE/wfsBU.aspx?service=WFS&version=2.0.0&request=GetFeature'
                '&STOREDQUERIE_ID=GETBUILDINGPARTBYPARCEL&REFCAT=%s&srsname=EPSG::25830')
WCS_URL = ('https://wcs-mds.idee.es/mds?service=WCS&request=GetCoverage&version=2.0.1&CoverageId=%s'
           '&subset=y(4459250,4459850)&subset=x(429900,430550)&format=image/tiff')


def fetch():
    import urllib.request
    os.makedirs(SRC, exist_ok=True)
    urllib.request.urlretrieve(CATASTRO_URL % PARCEL, os.path.join(SRC, 'catastro_buildingparts.gml'))
    for c in ('mdsn_e025', 'mdsn_v025'):
        urllib.request.urlretrieve(WCS_URL % c, os.path.join(SRC, c + '.tif'))


def read_parts(path):
    x = open(path, encoding='latin-1').read()
    out = []
    for p in re.split(r'<bu-ext2d:BuildingPart gml:id=', x)[1:]:
        fl = re.search(r'numberOfFloorsAboveGround>(\d*)', p)
        pid = re.search(r'"([^"]+)"', p).group(1)
        pl = re.search(r'<gml:posList[^>]*>([^<]*)', p).group(1).split()
        out.append(dict(id=pid, floors=int(fl.group(1) or 0) if fl else 0,
                        xy=np.array(pl, float).reshape(-1, 2)))
    return out


def read_raster(path):
    """(values (H, W), easting of the columns' centres, northing of the rows' centres); GeoTIFF without rotation."""
    from PIL import Image
    im = Image.open(path)
    a = np.array(im, float)
    sx, sy, _ = im.tag_v2[33550]
    tp = im.tag_v2[33922]
    e = tp[3] + sx * (np.arange(a.shape[1]) + 0.5)
    n = tp[4] - sy * (np.arange(a.shape[0]) + 0.5)
    return a, e, n


def estimate_shift(parts_xy, wall_pts, search=4.0, step=0.1):
    """2D translation that best aligns footprint outlines with lidar wall points (robust chamfer)."""
    from scipy.spatial import cKDTree
    samp = []
    for P in parts_xy:
        for a, b in zip(P[:-1], P[1:]):
            L = np.linalg.norm(b - a)
            k = max(2, int(L / 0.5))
            samp.append(a + (b - a) * np.linspace(0, 1, k)[:, None])
    samp = np.concatenate(samp)
    tree = cKDTree(wall_pts)
    best = None
    for dx in np.arange(-search, search + 1e-9, step):
        for dy in np.arange(-search, search + 1e-9, step):
            d, _ = tree.query(samp + [dx, dy], distance_upper_bound=1.5)
            d = np.where(np.isfinite(d), d, 1.5)
            c = np.mean(d)
            if best is None or c < best[0]:
                best = (c, dx, dy)
    d0, _ = tree.query(samp, distance_upper_bound=1.5)
    return np.array(best[1:]), float(best[0]), float(np.mean(np.where(np.isfinite(d0), d0, 1.5)))


def build(vegetation="gazebo", storey=None, min_pixels=6, crown_base_fraction=0.4, base_scene=None, overrides=None):
    """overrides: {part id suffix (e.g. 'part31'): {'floors': n, 'height_m': h}} for parts the cadastre gets wrong."""
    overrides = overrides or {}
    fr = urjc.frames()
    parts = read_parts(os.path.join(SRC, 'catastro_buildingparts.gml'))
    v1 = Scene.load_npz(base_scene or os.path.join(urjc.DATA, 'urjc_scene.npz'))
    # lidar walls of building 3 (vertical concrete faces of the v1 scene in its footprint) in the world frame
    nrm = v1.normals()
    c = v1.triangles().mean(1)
    wall = (np.abs(nrm[:, 2]) < 0.2) & (v1.materials == CONCRETE) & (c[:, 2] > 1.0) & (c[:, 2] < 6.0) & \
        (np.abs(c[:, 0]) < 40) & (c[:, 1] > -15) & (c[:, 1] < 80)
    world = [urjc.etrs89_utm_to_world(p['xy'][:, 0], p['xy'][:, 1], fr) for p in parts]
    near = [w for w in world if np.all(np.abs(w[:, 0]) < 60) and np.all((w[:, 1] > -20) & (w[:, 1] < 90))]
    shift, cost, cost0 = estimate_shift(near, c[wall, :2])
    info = dict(shift_world_m=shift.tolist(), chamfer_after_m=cost, chamfer_before_m=cost0)
    e_b, ee, nn = read_raster(os.path.join(SRC, 'mdsn_e025.tif'))
    EE, NN = np.meshgrid(ee, nn)
    pix_w = urjc.etrs89_utm_to_world(EE.ravel(), NN.ravel(), fr) + shift
    hb = e_b.ravel()
    # ground height (world) from the v1 ground meshes
    from gnss_sim_core.raycast import make_backend
    g = v1.subset(v1.materials == GROUND)
    gbe = make_backend(g)

    def ground_at(xy):
        t, _ = gbe.first_opaque(np.c_[xy, np.full(len(xy), 100.0)], np.tile([0, 0, -1.0], (len(xy), 1)))
        z = 100.0 - t
        return np.where(np.isfinite(z), z, 0.0)

    heights = []
    for p, w in zip(parts, world):
        w = w + shift
        inside = point_in_polygon(pix_w, w) & (hb > 0)
        heights.append((float(np.median(hb[inside])) if inside.sum() >= min_pixels else np.nan, int(inside.sum())))
    ratios = [h / p['floors'] for (h, n), p in zip(heights, parts) if np.isfinite(h) and p['floors'] > 0]
    storey = storey or float(np.median(ratios))
    info['storey_height_m'] = storey
    sc = Scene()
    sc.merge(g)
    rows = []
    for p, w, (h, npx) in zip(parts, world, heights):
        ov = next((v for k, v in overrides.items() if p['id'].endswith(k)), None)
        bottom = 0.0
        if ov:
            p = dict(p, floors=ov.get('floors', p['floors']))
            h = ov.get('height_m', p['floors'] * storey)
            bottom = ov.get('bottom_m', 0.0)
        if p['floors'] <= 0:
            continue
        w = w + shift
        H = h if np.isfinite(h) else p['floors'] * storey
        z0 = float(np.min(ground_at(w))) - 0.3
        top = z0 + 0.3 + H
        slabs = [z0 + 0.3 + k * H / p['floors'] for k in range(1, p['floors'])]
        if bottom > 0:                     # elevated walkway: free below, its floor at bottom_m
            z0 = z0 + 0.3 + bottom
            slabs = [s_ for s_ in slabs if s_ > z0]
        sc.merge(extrude_footprint(w, z0, top, slabs, CONCRETE, wall_material=FACADE))
        rows.append((p['id'], p['floors'], H, 'mdsn' if np.isfinite(h) else 'floors', npx, w.mean(0)))
    if vegetation == 'gazebo':
        sc.merge(v1.subset(v1.materials == VEGETATION))
    elif vegetation == 'ndsm':
        e_v, _, _ = read_raster(os.path.join(SRC, 'mdsn_v025.tif'))
        hv = e_v.ravel()
        inb = np.zeros(len(hv), bool)
        for p, w in zip(parts, world):
            if p['floors'] > 0:
                inb |= point_in_polygon(pix_w, w + shift)
        m = (hv >= 2.0) & ~inb
        vox = 1.25
        pts = []
        for (x, y), h in zip(pix_w[m], hv[m]):
            zg = float(ground_at(np.array([[x, y]]))[0])
            zs = np.arange(zg + crown_base_fraction * h, zg + h, vox) + vox / 2
            for ox in (-0.625, 0.625):
                for oy in (-0.625, 0.625):
                    pts += [[x + ox, y + oy, z] for z in zs]
        if pts:
            ijk, _ = voxelize(np.array(pts), vox)
            sc.merge(voxel_mesh(ijk, np.full(len(ijk), VEGETATION, np.int32), vox))
    return sc, info, rows


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--fetch', action='store_true')
    ap.add_argument('--vegetation', default='gazebo', choices=['gazebo', 'ndsm', 'none'])
    ap.add_argument('--out', default=os.path.join(urjc.DATA, 'urjc_scene_v2.npz'))
    ap.add_argument('--override', action='append', default=[],
                    help='PART:FLOORS[:HEIGHT_M[:BOTTOM_M]], e.g. part31:3:13.5 (repeatable)')
    a = ap.parse_args(argv)
    if a.fetch or not os.path.exists(os.path.join(SRC, 'catastro_buildingparts.gml')):
        fetch()
    # known corrections of the cadastre: part30 is the walkway bridge over the street south of building 3 (the robot
    # drives under it in gi1, gi2, gb1 = gps_inout_bridge_1): floors at 4.5 m, open at street level
    ov = {'part30': dict(floors=2, height_m=9.0, bottom_m=4.5)}
    for o in a.override:
        f = o.split(':')
        ov[f[0]] = dict(floors=int(f[1]), **({'height_m': float(f[2])} if len(f) > 2 else {}),
                        **({'bottom_m': float(f[3])} if len(f) > 3 else {}))
    sc, info, rows = build(a.vegetation, overrides=ov)
    print('footprint shift (world) %s m, chamfer %.2f -> %.2f m, storey height %.2f m' % (
        np.round(info['shift_world_m'], 2), info['chamfer_before_m'], info['chamfer_after_m'], info['storey_height_m']))
    for r in rows:
        if np.all(np.abs(r[5]) < 150):
            print('  %-28s floors %d height %5.1f m (%s, %d px) centre %s' % (r[0], r[1], r[2], r[3], r[4],
                                                                         np.round(r[5], 1)))
    lo, hi = sc.bounds()
    print('%d triangles, bounds %s .. %s' % (len(sc), np.round(lo, 1), np.round(hi, 1)))
    sc.save_npz(a.out, **{k: np.asarray(v) for k, v in info.items()})


if __name__ == '__main__':
    main()
