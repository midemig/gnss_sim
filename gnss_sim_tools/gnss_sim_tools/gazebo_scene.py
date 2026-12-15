"""Gazebo SDF world -> gnss_sim_core Scene (world frame, one material per triangle).

    python -m gnss_sim_tools.gazebo_scene <world.sdf> <models dir>[:<models dir>...] <out.npz> [--config scene.yaml]

- Walks the world's models, includes (model://) and links; takes the VISUAL meshes (the collision ones are
  simplified for the robot: e.g. building 3's is a 0.2-1.6 m band) with their poses and scales.
- Material from rules on the visual/mesh name (first match, config ``material_rules``).
- Trees: the species' visual meshes are leaf soups (open triangles), unusable for a foliage length. Each tree is
  replaced by a closed ellipsoid crown fitted to its species' mesh (crown from the leaves' vertices), centred on
  the tree's position. ``tree_anchor``: 'pose' (the include/visual pose, the orthophoto position in
  urjc_campus.world) or 'mesh' (where the species mesh draws it: birch.obj is ~2.9 m off its origin).
- COLLADA (.dae): read with mesh_io.read_dae, the rules see '<visual> <file> <dae material>'.
"""
import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from gnss_sim_core.mesh_io import read_dae, read_obj, read_stl
from gnss_sim_core.scene import MATERIAL_IDS, MATERIAL_NAMES, VEGETATION, Scene, ellipsoid

DEFAULT_RULES = [
    ['birch|poplar|ficus|tree', 'vegetation'],
    ['excavation|terrain|grass|paving|asphalt|floor|ground', 'ground'],
    ['glass|window', 'glass'],
    ['metal|mullion|door|hoarding|lamp|fence', 'metal'],
    ['terrain|grass|paving|asphalt|floor|concrete', 'ground'],
    ['.*', 'concrete'],
]


def pose_matrix(text):
    v = [float(x) for x in (text or '0 0 0 0 0 0').split()] + [0.0] * 6
    x, y, z, r, p, yw = v[:6]
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(yw), np.sin(yw)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


class WorldReader:
    def __init__(self, model_paths):
        self.model_paths = model_paths
        self.visuals = []         # (name, mesh path, 4x4, scale)
        self.skipped = []

    def resolve(self, uri):
        if uri.startswith('model://'):
            rel = uri[len('model://'):]
            for p in self.model_paths:
                f = os.path.join(p, rel)
                if os.path.exists(f):
                    return f
            return None
        return uri if os.path.exists(uri) else None

    def read_world(self, path):
        root = ET.parse(path).getroot()
        world = root.find('world')
        for el in world:
            if el.tag == 'model':
                self._model(el, np.eye(4))
            elif el.tag == 'include':
                self._include(el, np.eye(4))

    def _include(self, el, T):
        uri = el.findtext('uri')
        d = self.resolve(uri)
        if d is None:
            self.skipped.append(uri)
            return
        sdf = os.path.join(d, 'model.sdf')
        m = ET.parse(sdf).getroot().find('model')
        self._model(m, T @ pose_matrix(el.findtext('pose')), override_pose=True)

    def _model(self, m, T, override_pose=False):
        Tm = T if override_pose else T @ pose_matrix(m.findtext('pose'))
        for el in m:
            if el.tag == 'model':
                self._model(el, Tm)
            elif el.tag == 'include':
                self._include(el, Tm)
            elif el.tag == 'link':
                Tl = Tm @ pose_matrix(el.findtext('pose'))
                for v in el.findall('visual'):
                    mesh = v.find('geometry/mesh')
                    if mesh is None:
                        continue
                    uri = mesh.findtext('uri')
                    f = self.resolve(uri)
                    sc = np.array([float(x) for x in (mesh.findtext('scale') or '1 1 1').split()])
                    if f is None or not f.lower().endswith(('.obj', '.stl', '.dae')):
                        self.skipped.append(uri)
                        continue
                    self.visuals.append((v.get('name'), f, Tl @ pose_matrix(v.findtext('pose')), sc))


def crown_proxy(mesh_path, min_radius=0.4):
    """(center offset in the mesh frame, radii) of an ellipsoid crown fitted to a tree mesh."""
    V, _ = read_obj(mesh_path)
    low = V[V[:, 2] < 0.5]
    axis = np.median(low[:, :2], axis=0) if len(low) else np.zeros(2)       # trunk base
    r = np.linalg.norm(V[:, :2] - axis, axis=1)
    leaves = V[r > min_radius]
    zb, zt = np.percentile(leaves[:, 2], 5), V[:, 2].max()
    rr = np.percentile(np.linalg.norm(leaves[:, :2] - axis, axis=1), 90)
    return np.r_[axis, (zb + zt) / 2], np.array([rr, rr, (zt - zb) / 2])


def build(world, model_paths, cfg=None):
    cfg = cfg or {}
    rules = [(re.compile(p, re.I), MATERIAL_IDS[m]) for p, m in cfg.get('material_rules', DEFAULT_RULES)]
    anchor = cfg.get('tree_anchor', 'pose')
    exclude = [re.compile(p, re.I) for p in cfg.get('exclude', [])]
    wr = WorldReader(model_paths)
    wr.read_world(world)
    sc = Scene()
    cache = {}
    crowns = {}
    report = {}
    for name, f, T, s in wr.visuals:
        key = '%s %s' % (name, os.path.basename(f))
        if any(e.search(key) for e in exclude):
            continue
        if f.lower().endswith('.dae'):
            if f not in cache:
                cache[f] = read_dae(f)
            for dmat, (v, fc) in cache[f].items():
                k2 = key + ' ' + dmat
                mat = next(mid for rx, mid in rules if rx.search(k2))
                sc.add((v * s) @ T[:3, :3].T + T[:3, 3], fc, mat)
                r = report.setdefault('%s:%s' % (os.path.basename(f), MATERIAL_NAMES[mat]), [0, mat])
                r[0] += len(fc)
            continue
        mat = next(mid for rx, mid in rules if rx.search(key))
        if mat == VEGETATION:
            if f not in crowns:
                crowns[f] = crown_proxy(f)
            c, r = crowns[f]
            if anchor == 'pose':
                c = np.r_[0.0, 0.0, c[2]]
            v, fc = ellipsoid(c, r * s, n_lat=6, n_lon=10)
        else:
            if f not in cache:
                cache[f] = read_obj(f) if f.lower().endswith('.obj') else read_stl(f)
            v, fc = cache[f]
            v = v * s
        v = v @ T[:3, :3].T + T[:3, 3]
        sc.add(v, fc, mat)
        k = os.path.basename(f)
        report[k] = report.get(k, [0, mat])
        report[k][0] += len(fc)
    return sc, report, sorted(set(wr.skipped)), crowns


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('model_paths')
    ap.add_argument('out')
    ap.add_argument('--config')
    a = ap.parse_args(argv)
    cfg = yaml.safe_load(open(a.config)) if a.config else {}
    sc, rep, skipped, crowns = build(a.world, a.model_paths.split(':'), cfg)
    for k, (n, m) in sorted(rep.items()):
        print('%-32s %8d tris  %s' % (k, n, MATERIAL_NAMES[m]))
    for f, (c, r) in crowns.items():
        print('crown %s: centre %s radii %s' % (os.path.basename(f), np.round(c, 2), np.round(r, 2)))
    print('skipped (not OBJ/STL or not found):', ', '.join(skipped))
    lo, hi = sc.bounds()
    print('%d triangles, bounds %s .. %s' % (len(sc), np.round(lo, 1), np.round(hi, 1)))
    sc.save_npz(a.out, world=os.path.abspath(a.world))


if __name__ == '__main__':
    sys.exit(main())
