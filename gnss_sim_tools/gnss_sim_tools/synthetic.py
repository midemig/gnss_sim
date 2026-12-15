"""Self-contained synthetic example: a street between two buildings with a tree; no bag needed.

    python -m gnss_sim_tools.synthetic [--out out/synthetic]

Street along y (north), 12 m wide; west building 20 m tall (concrete with a glass front), east building 12 m (metal
cladding), a tree (crown 3 m radius) on the east pavement; a receiver walks north along the street axis, 1.5 m
above the ground. Uses the repository's broadcast ephemeris (2026-11-13) at 10:20 UTC, Madrid.
"""
import argparse
import os

import numpy as np

from gnss_sim_core.config import load_config
from gnss_sim_core.scene import CONCRETE, GLASS, GROUND, METAL, VEGETATION, Scene, box, ellipsoid, quad
from gnss_sim_core.simulator import GnssSimulator

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def street_scene():
    sc = Scene()
    sc.add(*box([-26, -40, 0], [-6, 40, 20]), CONCRETE)                 # west building, 20 m
    sc.add(*quad([-5.99, -40, 0], [-5.99, 40, 0], [-5.99, 40, 20], [-5.99, -40, 20]), GLASS)   # its glass front
    sc.add(*box([6, -40, 0], [22, 40, 12]), METAL)                      # east building, 12 m
    sc.add(*quad([-60, -80, 0], [60, -80, 0], [60, 80, 0], [-60, 80, 0]), GROUND)
    v, f = ellipsoid([3.5, 10, 6], [3, 3, 3])                           # tree crown on the east pavement
    sc.add(v, f, VEGETATION)
    sc.add(*box([3.35, 9.85, 0], [3.65, 10.15, 3.0]), CONCRETE)         # trunk
    return sc


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'synthetic'))
    ap.add_argument('--backend', default='open3d')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(os.path.join(REPO, 'config', 'synthetic.yaml'))
    cfg['visibility']['ray_backend'] = a.backend
    sc = street_scene()
    sim = GnssSimulator(cfg, scene=sc)
    t0 = 1794565200.0                                    # 2026-11-13 10:20:00 UTC
    ys = np.arange(-30, 31, 1.0)
    rx = np.c_[np.zeros_like(ys), ys, np.full_like(ys, 1.5)]
    res = sim.run(t0 + ys + 30, rx)
    lines = ['y [m] | usable | LOS | foliage | blocked | HDOP | PDOP']
    for y, r in zip(ys, res):
        lines.append('%5.0f | %d | %d | %d | %d | %.2f | %.2f' % (y, r.n_usable, np.sum((r.state == 0) & (r.el >= 10)),
                                                                np.sum((r.state == 2) & (r.el >= 10)),
                                                                np.sum((r.state == 1) & (r.el >= 10)),
                                                                r.dop['hdop'], r.dop['pdop']))
    open(os.path.join(a.out, 'walk.txt'), 'w').write('\n'.join(lines) + '\n')
    # phase 2: the simulated receiver along the same walk
    from gnss_sim_core.receiver import PATH_NAMES
    ms = [sim.measure(t, p, ground_z=0.0) for t, p in zip(t0 + ys + 30, rx)]
    L2 = ['y [m] | used | NLOS used | herr [m] | reported 1-sigma E/N [m]']
    for y, m in zip(ys, ms):
        s_ = m.solution
        L2.append('%5.0f | %d | %d | %s | %s' % (y, s_.n_used, int(np.sum((m.path == 2) & m.used)),
                                              '%.2f' % np.linalg.norm(s_.error_enu[:2]) if s_.ok else 'no fix',
                                              '%.2f/%.2f' % tuple(np.sqrt(np.diag(s_.cov_reported))[:2]) if s_.ok else '-'))
    open(os.path.join(a.out, 'walk_receiver.txt'), 'w').write('\n'.join(L2) + '\n')
    print('\n'.join(L2[:4] + ['...']))
    k = len(ms) // 2
    print('\nreceiver at y=0: path per satellite')
    for i in np.flatnonzero(ms[k].epoch.el > 10):
        print('  %s el %4.1f %-14s C/N0 %5.1f code error %7.2f m' % (ms[k].epoch.prn[i], ms[k].epoch.el[i],
                                                                     PATH_NAMES[int(ms[k].path[i])], ms[k].cn0[i],
                                                                     ms[k].code_error_m[i]))
    print('\n'.join(lines[:5] + ['...']))
    r = res[len(res) // 2 + 10]                          # under the tree (y = 10)
    print('\nepoch at y=%.0f: satellite table' % rx[len(res) // 2 + 10, 1])
    for row in r.table():
        print(row)
    from . import figures
    import matplotlib.pyplot as plt
    from gnss_sim_core.raycast import make_backend
    be = sim.backend
    fig, axs = plt.subplots(1, 2, figsize=(9, 4.6), subplot_kw=dict(projection='polar'))
    for ax, k in zip(axs, (len(res) // 2, len(res) // 2 + 10)):
        figures.skyplot(ax, be, rx[k], res[k], None, 'street axis y=%.0f m' % rx[k, 1])
    figures.state_legend(fig)
    figures._save(fig, os.path.join(a.out, 'skyplots.png'))
    xs = np.arange(-30, 30, 0.5)
    yg = np.arange(-35, 35, 0.5)
    nv, hd = sim.grid(t0 + 60, xs, yg, 1.5)
    fig, ax = plt.subplots(1, 2, figsize=(11, 5))
    i0 = ax[0].imshow(nv, origin='lower', extent=[xs[0], xs[-1], yg[0], yg[-1]], cmap='Blues')
    fig.colorbar(i0, ax=ax[0], label='usable satellites')
    i1 = ax[1].imshow(np.clip(hd, 0, 5), origin='lower', extent=[xs[0], xs[-1], yg[0], yg[-1]], cmap='Oranges')
    fig.colorbar(i1, ax=ax[1], label='HDOP (clipped at 5)')
    for x in ax:
        x.grid(False)
        x.set_xlabel('east [m]')
    ax[0].set_ylabel('north [m]')
    figures._save(fig, os.path.join(a.out, 'grid.png'))
    print('outputs in', a.out)


if __name__ == '__main__':
    main()
