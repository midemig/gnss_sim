"""Phase 2 validation: simulated receiver (C/N0, tracking, pseudorange errors, WLS fix, reported covariance) vs the
real u-blox along gi1, gi2, gb1.

    python -m gnss_sim_tools.phase2 [--scene data/urjc/urjc_scene_v2.npz] [--out out/phase2] [--override JSON]

Same epochs, GT, georeference (nominal) and segment definitions as phase 1 (segments recomputed on the scene used).
"""
import argparse
import json
import os

import numpy as np

from gnss_sim_core.config import load_config
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.receiver import PATH_NAMES
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator

from . import nmea, phase1, urjc

REPO = urjc.REPO
SEGS = ('all',) + phase1.SEGMENTS
CHI2_2D_1S, CHI2_2D_2S = 2.2789, 6.1801       # 68.27 % and 95.45 % quantiles of chi2(2)


def run_sequence(seq, sim, backend, scene):
    gn = urjc.load_gnss(seq)
    gt = urjc.load_gt(seq, float(gn['first_scan']))
    cols = list(gn['pvt_cols'])
    P = {c: gn['pvt'][:, i] for i, c in enumerate(cols)}
    keep = (P['utc'] >= gt['t'][0]) & (P['utc'] <= gt['t'][-1])
    P = {k: v[keep] for k, v in P.items()}
    tu = P['utc']
    g = dict(xy_world=np.c_[np.interp(tu, gt['t'], gt['xy_world'][:, 0]), np.interp(tu, gt['t'], gt['xy_world'][:, 1])],
             yaw_world=np.interp(tu, gt['t'], np.unwrap(gt['yaw_world'])))
    axy = urjc.antenna_xy(g, gn['lever'])
    zg = phase1.ground_height(backend, scene, axy)
    rx = np.c_[axy, zg + gn['lever'][2]]
    meas = [sim.measure(t, p, ground_z=z) for t, p, z in zip(tu, rx, zg)]
    ep = {round(e.utc): e for e in nmea.parse_epochs(gn['nmea_t'], gn['nmea']) if np.isfinite(e.utc)}
    eps = [ep.get(round(t)) for t in tu]
    roofed, fb, fv = phase1.environment(backend, rx)
    seg = phase1.segments(tu, roofed, fb, fv)
    covd = {round(c[1], 3): c for c in gn['cov']}
    ne = np.array([[covd.get(round(i, 3), [np.nan] * 8)[k] for k in (2, 3, 5)] for i in P['itow']])
    enu_real = sim.frame.geodetic2enu(P['lat'], P['lon'], P['height'])
    return dict(seq=seq, t=tu, rx=rx, meas=meas, nmea=eps, seg=seg, pvt=P, cov_ne=ne, enu_real=enu_real)


def epoch_arrays(d):
    sol = [m.solution for m in d['meas']]
    ok = np.array([s.ok for s in sol])
    e_sim = np.array([s.error_enu for s in sol])
    cov_sim = np.array([s.cov_reported for s in sol])
    cov_h = np.array([s.cov_honest for s in sol])
    e_real = d['enu_real'] - d['rx']
    cr = d['cov_ne']
    cov_real = np.full((len(cr), 2, 2), np.nan)
    cov_real[:, 0, 0], cov_real[:, 0, 1], cov_real[:, 1, 0], cov_real[:, 1, 1] = cr[:, 2], cr[:, 1], cr[:, 1], cr[:, 0]
    nused_sim = np.array([s.n_used for s in sol])
    nused_real = np.array([len(e.used) if e else np.nan for e in d['nmea']], float)
    hdop_real = np.array([e.dops[1] if e else np.nan for e in d['nmea']])
    from gnss_sim_core.dop import dop
    hdop_sim = np.array([dop(_u(m), np.array([p[0] for p in m.epoch.prn])[m.used])['hdop']
                         if m.used.sum() >= 4 else np.nan for m in d['meas']])
    return dict(ok=ok, e_sim=e_sim[:, :2], e_real=e_real[:, :2], cov_sim=cov_sim[:, :2, :2], cov_h=cov_h[:, :2, :2],
                cov_real=cov_real, hacc=d['pvt']['hacc'], nused_sim=nused_sim, nused_real=nused_real,
                hdop_sim=hdop_sim, hdop_real=hdop_real)


def _u(m):
    from gnss_sim_core.frames import unit_from_az_el
    return unit_from_az_el(m.epoch.az[m.used], m.epoch.el[m.used])


def nees(e, P):
    out = np.full(len(e), np.nan)
    for i in range(len(e)):
        if np.all(np.isfinite(P[i])) and np.all(np.isfinite(e[i])) and np.linalg.det(P[i]) > 0:
            out[i] = e[i] @ np.linalg.solve(P[i], e[i])
    return out


def seg_metrics(d, A):
    from scipy.stats import ks_2samp, wasserstein_distance
    hs = np.linalg.norm(A['e_sim'], axis=1)
    hr = np.linalg.norm(A['e_real'], axis=1)
    ns = nees(A['e_sim'], A['cov_sim'])
    nr = nees(A['e_real'], A['cov_real'])
    nh = nees(A['e_sim'], A['cov_h'])
    out = {}
    for g in SEGS:
        m = np.ones(len(hs), bool) if g == 'all' else d['seg'] == g
        if m.sum() < 3:
            continue
        a, b = hs[m & A['ok']], hr[m]
        r = dict(epochs=int(m.sum()), sim_fix_rate=float(A['ok'][m].mean()),
                 sim_used=float(np.mean(A['nused_sim'][m])), real_used=float(np.nanmean(A['nused_real'][m])),
                 sim_hdop=float(np.nanmedian(A['hdop_sim'][m])), real_hdop=float(np.nanmedian(A['hdop_real'][m])))
        if len(a) >= 3:
            r.update(sim_herr_med=float(np.median(a)), sim_herr_p95=float(np.percentile(a, 95)),
                     real_herr_med=float(np.median(b)), real_herr_p95=float(np.percentile(b, 95)),
                     wasserstein_m=float(wasserstein_distance(a, b)), ks_stat=float(ks_2samp(a, b).statistic),
                     ks_p=float(ks_2samp(a, b).pvalue))
        for name, x in (('sim', ns[m]), ('real', nr[m]), ('sim_honest', nh[m])):
            x = x[np.isfinite(x)]
            if len(x):
                r['%s_nees_mean' % name] = float(np.mean(x))
                r['%s_in_1sigma' % name] = float(np.mean(x <= CHI2_2D_1S))
                r['%s_in_2sigma' % name] = float(np.mean(x <= CHI2_2D_2S))
        out[g] = r
    return out


def sat_table(d):
    rows = []
    for k, (m, e) in enumerate(zip(d['meas'], d['nmea'])):
        if e is None:
            continue
        for i in np.flatnonzero(m.epoch.el >= 10):
            p = str(m.epoch.prn[i])
            o = e.sats.get(p)
            tr = o is not None and np.isfinite(o[2])
            rows.append((k, p, m.epoch.el[i], int(m.epoch.state[i]), int(m.path[i]), m.cn0[i], m.epoch.cn0_nominal[i],
                         o[2] if tr else np.nan, tr, p in e.used, bool(m.used[i]), m.code_error_m[i], d['seg'][k]))
    dt = np.dtype([('k', int), ('prn', 'U3'), ('el', float), ('state', int), ('path', int), ('cn0_sim', float),
                   ('cn0_nom', float), ('cn0_real', float), ('tracked', bool), ('used_real', bool), ('used_sim', bool),
                   ('code_m', float), ('seg', 'U10')])
    return np.array(rows, dtype=dt)


def cn0_metrics(st):
    out = {}
    for g in SEGS:
        m = (st['seg'] == g) | (g == 'all')
        both = m & np.isfinite(st['cn0_real']) & np.isfinite(st['cn0_sim'])
        if both.sum() < 10:
            continue
        a, b = st['cn0_sim'][both], st['cn0_real'][both]
        nom = st['cn0_nom'][both]
        out[g] = dict(n=int(both.sum()), pearson_sim=float(np.corrcoef(a, b)[0, 1]),
                      pearson_phase1_nominal=float(np.corrcoef(nom, b)[0, 1]) if np.std(nom) > 0 else None,
                      bias_db=float(np.mean(a - b)), rmse_db=float(np.sqrt(np.mean((a - b) ** 2))),
                      rmse_phase1_nominal_db=float(np.sqrt(np.mean((nom - b) ** 2))),
                      sim_lost_but_real_tracked=float(np.mean(~np.isfinite(st['cn0_sim'][m]) &
                                                              np.isfinite(st['cn0_real'][m]))))
    return out


def path_confusion(st):
    obs = np.where(st['used_real'], 0, np.where(st['tracked'], 1, 2))
    C = np.zeros((5, 3), int)
    for p in range(5):
        for j in range(3):
            C[p, j] = np.sum((st['path'] == p) & (obs == j))
    return C


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    ap.add_argument('--scene', default=os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz'))
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'phase2'))
    ap.add_argument('--seqs', nargs='+', default=list(urjc.SEQS))
    ap.add_argument('--override', default='{}')
    ap.add_argument('--no-figures', action='store_true')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(a.config, json.loads(a.override))
    scene = Scene.load_npz(a.scene)
    backend = make_backend(scene, cfg['visibility']['ray_backend'])
    sim = GnssSimulator(cfg, scene=scene, backend=backend)
    data, arrays, tables = {}, {}, {}
    for s in a.seqs:
        data[s] = run_sequence(s, sim, backend, scene)
        arrays[s] = epoch_arrays(data[s])
        tables[s] = sat_table(data[s])
    metrics = dict(config=dict(scene=os.path.relpath(a.scene, REPO), override=json.loads(a.override)), sequences={})
    for s in a.seqs:
        metrics['sequences'][s] = dict(segments=seg_metrics(data[s], arrays[s]), cn0=cn0_metrics(tables[s]),
                                       path_confusion=path_confusion(tables[s]).tolist())
    allst = np.concatenate(list(tables.values()))
    metrics['cn0_all'] = cn0_metrics(allst)
    metrics['path_confusion_all'] = path_confusion(allst).tolist()
    # pooled segment metrics
    pooled_d = dict(seg=np.concatenate([data[s]['seg'] for s in a.seqs]))
    pooled_A = {k: np.concatenate([arrays[s][k] for s in a.seqs]) for k in arrays[a.seqs[0]]}
    metrics['pooled'] = seg_metrics(pooled_d, pooled_A)
    json.dump(metrics, open(os.path.join(a.out, 'metrics.json'), 'w'), indent=1)
    np.save(os.path.join(a.out, 'sat_table.npy'), allst)
    write_md(metrics, os.path.join(a.out, 'metrics.md'))
    if not a.no_figures:
        from . import figures2
        figures2.phase2_figures(a.out, data, arrays, tables, sim, backend, scene)
    print(open(os.path.join(a.out, 'metrics.md')).read())


def _f(x, n=2):
    return '-' if x is None or (isinstance(x, float) and not np.isfinite(x)) else '%.*f' % (n, x)


def write_md(m, path):
    L = ['# Phase 2 metrics', '', 'scene: `%s`, override: `%s`' % (m['config']['scene'], json.dumps(m['config']['override'])), '']
    cols = ['epochs', 'sim_fix_rate', 'sim_used', 'real_used', 'sim_hdop', 'real_hdop', 'sim_herr_med', 'real_herr_med',
            'sim_herr_p95', 'real_herr_p95', 'wasserstein_m', 'ks_stat', 'sim_nees_mean', 'real_nees_mean',
            'sim_in_1sigma', 'real_in_1sigma', 'sim_in_2sigma', 'real_in_2sigma', 'sim_honest_in_1sigma']
    for name, block in [('pooled gi1+gi2+gb1', m['pooled'])] + [(s, o['segments']) for s, o in m['sequences'].items()]:
        L += ['## %s' % name, '', '| segment | ' + ' | '.join(cols) + ' |', '|' + '---|' * (len(cols) + 1)]
        for g, r in block.items():
            L.append('| %s | ' % g + ' | '.join(_f(r.get(c)) if c != 'epochs' else str(r[c]) for c in cols) + ' |')
        L.append('')
    L += ['## C/N0: simulated vs real (tracked by both, el >= 10)', '',
          '| segment | n | Pearson sim | Pearson phase-1 nominal | bias sim-real [dB] | RMSE sim | RMSE phase-1 nominal | sim lost, real tracked |',
          '|---|---|---|---|---|---|---|---|']
    for g, r in m['cn0_all'].items():
        L.append('| %s | %d | %s | %s | %s | %s | %s | %s |' % (g, r['n'], _f(r['pearson_sim']), _f(r['pearson_phase1_nominal']),
                                                             _f(r['bias_db'], 1), _f(r['rmse_db'], 1),
                                                             _f(r['rmse_phase1_nominal_db'], 1), _f(r['sim_lost_but_real_tracked'])))
    C = np.array(m['path_confusion_all'])
    L += ['', '## Simulated path type vs observed (el >= 10, all sequences)', '',
          '| simulated \\ observed | used | tracked, not used | not tracked |', '|---|---|---|---|']
    for p in range(5):
        L.append('| %s | %d | %d | %d |' % (PATH_NAMES[p], *C[p]))
    open(path, 'w').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
