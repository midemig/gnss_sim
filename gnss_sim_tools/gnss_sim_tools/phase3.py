"""Phase 3 validation: the simulated receiver WITH its navigation filter (navfilter.py) vs the real u-blox.

    python -m gnss_sim_tools.phase3 [--out out/phase3] [--override JSON] [--no-figures]

Same epochs, GT, segments and metrics as phase 2; adds the temporal autocorrelation of the error (the signature
of a filtered receiver) and the comparison with the snapshot (phase 2) solution of the same run.
"""
import argparse
import json
import os

import numpy as np

from gnss_sim_core.config import load_config
from gnss_sim_core.navfilter import ReceiverFilter
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator

from . import nmea, phase1, phase2, urjc

REPO = urjc.REPO


def run_sequence(seq, sim, backend, scene):
    gn = urjc.load_gnss(seq)
    gt = urjc.load_gt(seq, float(gn['first_scan']))
    cols = list(gn['pvt_cols'])
    P = {c: gn['pvt'][:, i] for i, c in enumerate(cols)}
    keep = (P['utc'] >= gt['t'][0] + 0.5) & (P['utc'] <= gt['t'][-1] - 0.5)
    P = {k: v[keep] for k, v in P.items()}
    tu = P['utc']
    yaw_u = np.unwrap(gt['yaw_world'])

    def antenna(t):
        g = dict(xy_world=np.c_[np.interp(t, gt['t'], gt['xy_world'][:, 0]), np.interp(t, gt['t'], gt['xy_world'][:, 1])],
                 yaw_world=np.interp(t, gt['t'], yaw_u))
        return urjc.antenna_xy(g, gn['lever'])
    axy = antenna(tu)
    vel = np.c_[(antenna(tu + 0.25) - antenna(tu - 0.25)) / 0.5, np.zeros(len(tu))]
    zg = phase1.ground_height(backend, scene, axy)
    rx = np.c_[axy, zg + gn['lever'][2]]
    rf = ReceiverFilter(sim)
    meas, outs = [], []
    for t, p, v, z in zip(tu, rx, vel, zg):
        m, o = rf.step(t, p, v, ground_z=z)
        meas.append(m)
        outs.append(o)
    ep = {round(e.utc): e for e in nmea.parse_epochs(gn['nmea_t'], gn['nmea']) if np.isfinite(e.utc)}
    roofed, fb, fv = phase1.environment(backend, rx)
    covd = {round(c[1], 3): c for c in gn['cov']}
    d = dict(seq=seq, t=tu, rx=rx, meas=meas, nmea=[ep.get(round(t)) for t in tu],
             seg=phase1.segments(tu, roofed, fb, fv), pvt=P,
             cov_ne=np.array([[covd.get(round(i, 3), [np.nan] * 8)[k] for k in (2, 3, 5)] for i in P['itow']]),
             enu_real=sim.frame.geodetic2enu(P['lat'], P['lon'], P['height']), filt=outs)
    return d


def arrays(d):
    A = phase2.epoch_arrays(d)                      # snapshot solution + real
    A['e_snap'] = A['e_sim']
    A['cov_snap'] = A['cov_sim']
    A['ok_snap'] = A['ok']
    f = d['filt']
    A['ok'] = np.array([o.ok for o in f])
    A['e_sim'] = np.array([o.error_enu[:2] for o in f])
    A['cov_sim'] = np.array([o.cov_enu[:2, :2] for o in f])
    A['nused_sim'] = np.array([o.n_pr for o in f])
    return A


def acf(e, ok, lags=(1, 5, 10)):
    out = {}
    for L in lags:
        a, b = e[:-L], e[L:]
        m = ok[:-L] & ok[L:] & np.all(np.isfinite(a), 1) & np.all(np.isfinite(b), 1)
        if m.sum() > 10:
            x, y = a[m, 0] - a[m, 0].mean(), b[m, 0] - b[m, 0].mean()
            out['lag%d' % L] = float(np.corrcoef(x, y)[0, 1])
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    ap.add_argument('--scene', default=os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz'))
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'phase3'))
    ap.add_argument('--seqs', nargs='+', default=list(urjc.SEQS))
    ap.add_argument('--override', default='{}')
    ap.add_argument('--no-figures', action='store_true')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(a.config, json.loads(a.override))
    scene = Scene.load_npz(a.scene)
    be = make_backend(scene, cfg['visibility']['ray_backend'])
    sim = GnssSimulator(cfg, scene=scene, backend=be)
    data = {s: run_sequence(s, sim, be, scene) for s in a.seqs}
    A = {s: arrays(d) for s, d in data.items()}
    met = dict(config=dict(scene=os.path.relpath(a.scene, REPO), override=json.loads(a.override)), sequences={})
    outdoor = ('open', 'trees', 'facade')
    for s, d in data.items():
        o = np.isin(d['seg'], outdoor)
        met['sequences'][s] = dict(
            segments=phase2.seg_metrics(d, A[s]),
            acf_outdoor=dict(real=acf(A[s]['e_real'][o], np.ones(o.sum(), bool)),
                             sim_filter=acf(A[s]['e_sim'][o], A[s]['ok'][o]),
                             sim_snapshot=acf(A[s]['e_snap'][o], A[s]['ok_snap'][o])))
    pd = dict(seg=np.concatenate([data[s]['seg'] for s in a.seqs]))
    pA = {k: np.concatenate([A[s][k] for s in a.seqs]) for k in A[a.seqs[0]]}
    met['pooled'] = phase2.seg_metrics(pd, pA)
    snapA = dict(pA, e_sim=pA['e_snap'], cov_sim=pA['cov_snap'], ok=pA['ok_snap'])
    met['pooled_snapshot'] = phase2.seg_metrics(pd, snapA)
    json.dump(met, open(os.path.join(a.out, 'metrics.json'), 'w'), indent=1)
    write_md(met, os.path.join(a.out, 'metrics.md'))
    if not a.no_figures:
        from . import figures2
        fd = os.path.join(a.out, 'figures')
        os.makedirs(fd, exist_ok=True)
        for s in data:
            figures2.timeseries(os.path.join(fd, 'p3_timeseries_%s.png' % s), s + ' (receiver filter)', data[s], A[s])
        figures2.cdfs(os.path.join(fd, 'p3_error_cdf.png'), data, A)
        figures2.coverage(os.path.join(fd, 'p3_covariance.png'), data, A)
    print(open(os.path.join(a.out, 'metrics.md')).read())


def write_md(m, path):
    f = phase2._f
    cols = ['epochs', 'sim_fix_rate', 'sim_herr_med', 'real_herr_med', 'sim_herr_p95', 'real_herr_p95',
            'wasserstein_m', 'ks_stat', 'sim_nees_mean', 'real_nees_mean', 'sim_in_1sigma', 'real_in_1sigma',
            'sim_in_2sigma', 'real_in_2sigma']
    L = ['# Phase 3 metrics (receiver navigation filter)', '', 'scene `%s`, override `%s`' % (
        m['config']['scene'], json.dumps(m['config']['override'])), '']
    for name, block in (('pooled, filter', m['pooled']), ('pooled, snapshot WLS (same run)', m['pooled_snapshot'])):
        L += ['## %s' % name, '', '| segment | ' + ' | '.join(cols) + ' |', '|' + '---|' * (len(cols) + 1)]
        for g, r in block.items():
            L.append('| %s | ' % g + ' | '.join(str(r[c]) if c == 'epochs' else f(r.get(c)) for c in cols) + ' |')
        L.append('')
    L += ['## Autocorrelation of the east error outdoors (open, trees, facade)', '',
          '| seq | real lag1/5/10 | sim filter | sim snapshot |', '|---|---|---|---|']
    for s, o in m['sequences'].items():
        a = o['acf_outdoor']
        fm = lambda d: '/'.join('%.2f' % d.get(k, np.nan) for k in ('lag1', 'lag5', 'lag10'))  # noqa: E731
        L.append('| %s | %s | %s | %s |' % (s, fm(a['real']), fm(a['sim_filter']), fm(a['sim_snapshot'])))
    open(path, 'w').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
