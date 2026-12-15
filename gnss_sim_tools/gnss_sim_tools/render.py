"""Ray-traced render of a scene (CPU, the simulator's own ray caster): Lambert shading, materials, crowns
semi-transparent, optional URJC trajectories.

    python -m gnss_sim_tools.render scene.npz[:title] [scene2.npz[:title] ...] out.png [--paths]
           [--eye x y z] [--target x y z] [--width 1400 --height 900 --fov 50]
"""
import argparse

import numpy as np

from gnss_sim_core.raycast import Open3DBackend
from gnss_sim_core.scene import CONCRETE, FACADE, GLASS, GROUND, METAL, VEGETATION, Scene

BASE = {CONCRETE: (0.80, 0.76, 0.70), FACADE: (0.80, 0.76, 0.70), GLASS: (0.55, 0.70, 0.85),
        METAL: (0.45, 0.47, 0.50), GROUND: (0.86, 0.86, 0.82), VEGETATION: (0.11, 0.62, 0.40)}


def render(sc, eye, target, width, height, fov_deg, paths=()):
    be = Open3DBackend(sc)
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    t = np.tan(np.deg2rad(fov_deg) / 2)
    xs = (np.arange(width) + 0.5) / width * 2 - 1
    ys = 1 - (np.arange(height) + 0.5) / height * 2
    X, Y = np.meshgrid(xs * t, ys * t * height / width)
    d = f + X[..., None] * r + Y[..., None] * u
    d = (d / np.linalg.norm(d, axis=-1, keepdims=True)).reshape(-1, 3)
    o = np.repeat(eye[None], len(d), 0)
    th, face = be.first_opaque(o, d)
    nrm = sc.normals()
    light = np.array([0.35, -0.55, 0.75])
    light /= np.linalg.norm(light)
    img = np.tile(np.array([0.93, 0.95, 0.98]), (len(d), 1))            # sky
    hit = np.isfinite(th)
    n = nrm[face[hit]]
    n *= np.sign(-(n * d[hit]).sum(1))[:, None]                         # face the camera
    lam = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
    mats = sc.materials[face[hit]]
    col = np.array([BASE.get(int(m), (0.7, 0.7, 0.7)) for m in mats])
    # buildings tinted by height of the hit point
    P = eye + th[hit, None] * d[hit]
    bld = np.isin(mats, [CONCRETE, FACADE])
    hcol = np.c_[0.55 - 0.35 * np.clip(P[:, 2] / 20, 0, 1), 0.65 - 0.30 * np.clip(P[:, 2] / 20, 0, 1),
                 0.80 - 0.15 * np.clip(P[:, 2] / 20, 0, 1)]
    col[bld] = 0.5 * col[bld] + 0.5 * hcol[bld]
    img[hit] = col * lam[:, None]
    # crowns: blend over what is behind (foliage along the ray before the opaque hit)
    fol = be.foliage(o, d, th)
    a = 1 - np.exp(-fol / 2.0)
    img = img * (1 - a[:, None]) + np.array(BASE[VEGETATION]) * a[:, None] * 0.9
    img = img.reshape(height, width, 3)
    # paths: project points, draw if visible
    for p in paths:
        q = p - eye
        z = q @ f
        ok = z > 0
        px = ((q @ r)[ok] / z[ok] / t + 1) / 2 * width
        py = (1 - (q @ u)[ok] / z[ok] / (t * height / width)) / 2 * height
        dist = np.linalg.norm(q[ok], axis=1)
        dd = q[ok] / dist[:, None]
        tv, _ = be.first_opaque(np.repeat(eye[None], ok.sum(), 0), dd)
        vis = ~(tv < dist - 0.3)
        for x0, y0 in zip(px[vis].astype(int), py[vis].astype(int)):
            if 1 <= x0 < width - 1 and 1 <= y0 < height - 1:
                img[y0 - 1:y0 + 2, x0 - 1:x0 + 2] = (0.92, 0.41, 0.20)
    return np.clip(img, 0, 1)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('items', nargs='+')
    ap.add_argument('--eye', nargs=3, type=float, default=[-95.0, -110.0, 75.0])
    ap.add_argument('--target', nargs=3, type=float, default=[2.0, 15.0, 0.0])
    ap.add_argument('--width', type=int, default=1300)
    ap.add_argument('--height', type=int, default=850)
    ap.add_argument('--fov', type=float, default=55.0)
    ap.add_argument('--paths', action='store_true')
    a = ap.parse_args(argv)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out, specs = a.items[-1], a.items[:-1]
    paths = []
    if a.paths:
        from . import urjc
        for s in urjc.SEQS:
            g = urjc.load_gnss(s)
            xy = urjc.load_gt(s, float(g['first_scan']))['xy_world'][::3]
            paths.append(np.c_[xy, np.full(len(xy), 0.5)])
    fig, axs = plt.subplots(len(specs), 1, figsize=(a.width / 100, a.height / 100 * len(specs)))
    for ax, sp in zip(np.atleast_1d(axs), specs):
        path, _, title = sp.partition(':')
        ax.imshow(render(Scene.load_npz(path), a.eye, a.target, a.width, a.height, a.fov, paths))
        ax.set_title(title or path, fontsize=12)
        ax.axis('off')
    fig.savefig(out, dpi=100, bbox_inches='tight')


if __name__ == '__main__':
    main()
