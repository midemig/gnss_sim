"""Phase 1 validation against the URJC recordings: geometry, visibility and DOP, simulated vs real.

    python -m gnss_sim_tools.phase1 [--out out/phase1] [--seqs gi1 gi2 gb1]

Steps (docs/report_phase1.md explains the choices):
 1. receiver epochs = NAV-PVT (UTC from the receiver), GT interpolated at them (robot clock, NTP synchronised:
    offset measured from the NAV-PVT reception stamps), antenna = GT + lever arm, height = model ground + lever z;
 2. simulation of every epoch at the antenna position;
 3. environment segments from the model (indoor / transition / trees / facade / open);
 4. georeferencing map(world) -> ENU on open-sky epochs (RANSAC + Umeyama), compared with the nominal one;
 5. metrics: satellite az/el vs NMEA GSV, confusion matrix predicted state vs observed tracking/use, C/N0 per
    state, number of satellites and DOP sim vs real, real horizontal error and its reported covariance;
 6. figures.
"""
import argparse
import json
import os

import numpy as np
import numpy.lib.recfunctions  # noqa: F401

from gnss_sim_core.config import load_config
from gnss_sim_core.frames import LocalFrame, az_el, unit_from_az_el
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.scene import GROUND, Scene
from gnss_sim_core.simulator import GnssSimulator
from gnss_sim_core.visibility import ATTENUATED, BLOCKED, LOS, classify

from . import georef, nmea, urjc

REPO = urjc.REPO
SEGMENTS = ('indoor', 'transition', 'trees', 'facade', 'open')
STATE_LABELS = {LOS: 'LOS', ATTENUATED: 'attenuated', BLOCKED: 'blocked'}

# sky sample to characterise the environment of an epoch
_AZ, _EL = np.meshgrid(np.arange(0, 360, 10.0), np.arange(15, 90, 10.0))
SKY_DIRS = unit_from_az_el(_AZ.ravel(), _EL.ravel())


def ground_height(backend, scene, xy, z_top=2.0):
    """height of the first surface below z_top at xy (the robot drives on the ground floor)."""
    o = np.c_[xy, np.full(len(xy), z_top)]
    d = np.tile([0, 0, -1.0], (len(xy), 1))
    t, f = backend.first_opaque(o, d)
    z = z_top - t
    return np.where(np.isfinite(z), z, 0.0)


def environment(backend, rx):
    """zenith roofed (bool), fraction of the sky sample blocked / under foliage, per epoch."""
    n, S = len(rx), len(SKY_DIRS)
    st, _, _, _ = classify(backend, np.repeat(rx, S, 0), np.tile(SKY_DIRS, (n, 1)),
                           np.tile(_EL.ravel(), n), 0.0)
    st = st.reshape(n, S)
    zt, _ = backend.first_opaque(rx, np.tile([0, 0, 1.0], (n, 1)))
    return np.isfinite(zt), (st == BLOCKED).mean(1), (st == ATTENUATED).mean(1)


def segments(t, roofed, fblock, fveg, transition_s=10.0, veg_min=0.10, facade_min=0.10):
    lab = np.where(roofed, 'indoor', np.where(fveg > veg_min, 'trees', np.where(fblock > facade_min, 'facade',
                                                                                   'open'))).astype(object)
    ch = np.flatnonzero(np.diff(roofed.astype(int)) != 0)
    for k in ch:
        tc = 0.5 * (t[k] + t[k + 1])
        lab[np.abs(t - tc) <= transition_s] = 'transition'
    return lab


def load_sequence(seq, sim, backend, scene, lever_override=None):
    gn = urjc.load_gnss(seq)
    gt = urjc.load_gt(seq, float(gn['first_scan']))
    pvt = gn['pvt']
    cols = list(gn['pvt_cols'])
    P = {c: pvt[:, i] for i, c in enumerate(cols)}
    lever = gn['lever'] if lever_override is None else np.asarray(lever_override)
    tu = P['utc']
    keep = (tu >= gt['t'][0]) & (tu <= gt['t'][-1])
    P = {k: v[keep] for k, v in P.items()}
    tu = P['utc']
    # GT at the measurement epochs (yaw unwrapped for the interpolation)
    g = dict(xy_world=np.c_[np.interp(tu, gt['t'], gt['xy_world'][:, 0]), np.interp(tu, gt['t'], gt['xy_world'][:, 1])],
             yaw_world=np.interp(tu, gt['t'], np.unwrap(gt['yaw_world'])))
    axy = urjc.antenna_xy(g, lever)
    z = ground_height(backend, scene, axy) + lever[2]
    rx = np.c_[axy, z]
    # NMEA epochs by UTC second
    ep = {round(e.utc): e for e in nmea.parse_epochs(gn['nmea_t'], gn['nmea']) if np.isfinite(e.utc)}
    eps = [ep.get(round(t)) for t in tu]
    res = [sim.epoch(t, p) for t, p in zip(tu, rx)]
    roofed, fb, fv = environment(backend, rx)
    seg = segments(tu, roofed, fb, fv)
    cov = gn['cov']
    covd = {round(c[1], 3): c for c in cov}
    ne = np.array([[covd.get(round(i, 3), [np.nan] * 8)[k] for k in (2, 3, 5)] for i in P['itow']])
    return dict(seq=seq, t=tu, pvt=P, rx=rx, gt_xy=g['xy_world'], nmea=eps, sim=res, roofed=roofed, fblock=fb,
                fveg=fv, seg=seg, cov_ne=ne, recv_minus_utc=gn['pvt'][:, 0] - gn['pvt'][:, 1])


# ------------------------------------------------------------------------------------------- metrics
def sat_pairs(d):
    """one row per (epoch, satellite above 0 deg in the simulation)."""
    rows = []
    for k, (r, e) in enumerate(zip(d['sim'], d['nmea'])):
        if e is None:
            continue
        for i in np.flatnonzero(r.el > 0):
            p = str(r.prn[i])
            o = e.sats.get(p)
            tracked = o is not None and np.isfinite(o[2])
            rows.append((k, p, r.az[i], r.el[i], int(r.state[i]), r.foliage_m[i], r.cn0_nominal[i],
                         o[0] if o else np.nan, o[1] if o else np.nan, o[2] if tracked else np.nan,
                         tracked, p in e.used, d['seg'][k]))
    dt = np.dtype([('k', int), ('prn', 'U3'), ('az', float), ('el', float), ('state', int), ('fol', float),
                   ('cn0_nom', float), ('el_obs', float), ('az_obs', float), ('cn0', float), ('tracked', bool),
                   ('used', bool), ('seg', 'U10')])
    return np.array(rows, dtype=dt)


def obstruction_margin(backend, d, sp, step=0.5, rotation_deg=0.0):
    """for blocked satellite-epochs outside: degrees the obstacle rises above the satellite along its azimuth
    (scan upwards until the ray is free). Small margins are within the model's height uncertainty."""
    m = np.flatnonzero((sp['state'] == BLOCKED) & (sp['seg'] != 'indoor'))
    marg = np.full(len(sp), np.nan)
    if len(m) == 0:
        return marg
    rx = d['rx'][sp['k'][m]]
    az, el = sp['az'][m] - rotation_deg, sp['el'][m]     # true azimuth -> the scene frame's
    done = np.zeros(len(m), bool)
    for dl in np.arange(step, 90.0, step):
        todo = np.flatnonzero(~done & (el + dl <= 90))
        if len(todo) == 0:
            break
        u = unit_from_az_el(az[todo], el[todo] + dl)
        t, _ = backend.first_opaque(rx[todo], u)
        free = ~np.isfinite(t)
        marg[m[todo[free]]] = dl
        done[todo[free]] = True
    return marg


def confusion(sp, el_min=10.0):
    m = sp[sp['el'] >= el_min]
    obs = np.where(m['used'], 0, np.where(m['tracked'], 1, 2))
    C = np.zeros((3, 3), int)
    for i, s in enumerate((LOS, ATTENUATED, BLOCKED)):
        for j in range(3):
            C[i, j] = np.sum((m['state'] == s) & (obs == j))
    return C


def cn0_stats(sp, el_min=10.0):
    out = {}
    m = sp[(sp['el'] >= el_min) & sp['tracked']]
    for s in (LOS, ATTENUATED, BLOCKED):
        for seg in ('all',) + SEGMENTS:
            q = m[(m['state'] == s) & ((m['seg'] == seg) | (seg == 'all'))]
            if len(q) < 5:
                continue
            dd = q['cn0'] - q['cn0_nom']
            out['%s/%s' % (STATE_LABELS[s], seg)] = dict(
                n=int(len(q)), cn0_mean=float(q['cn0'].mean()), cn0_median=float(np.median(q['cn0'])),
                minus_nominal_mean=float(dd.mean()), minus_nominal_std=float(dd.std()))
    los = m[(m['state'] == LOS) & (m['seg'] == 'open')]
    if len(los) > 10:
        out['pearson_nominal_vs_real_LOS_open'] = float(np.corrcoef(los['cn0_nom'], los['cn0'])[0, 1])
    allp = m
    if len(allp) > 10:
        out['pearson_nominal_vs_real_all'] = float(np.corrcoef(allp['cn0_nom'], allp['cn0'])[0, 1])
    return out


def real_errors(d, frame, R=np.eye(2), tvec=np.zeros(2)):
    P = d['pvt']
    enu = frame.geodetic2enu(P['lat'], P['lon'], P['height'])
    gt = d['rx'][:, :2] @ R.T + tvec
    e = enu[:, :2] - gt
    return e, enu


def nees2(e, cov_ne):
    out = np.full(len(e), np.nan)
    for i, (x, c) in enumerate(zip(e, cov_ne)):
        if np.all(np.isfinite(c)):
            Pm = np.array([[c[2], c[1]], [c[1], c[0]]])        # (E, N) from NN, NE, EE
            out[i] = x @ np.linalg.solve(Pm, x)
    return out


def seq_metrics(d, sp, err):
    out = {}
    h = np.linalg.norm(err, axis=1)
    hacc = d['pvt']['hacc']
    ne = nees2(err, d['cov_ne'])
    real_used = np.array([len(e.used) if e else np.nan for e in d['nmea']], float)
    real_tracked10 = np.array([sum(1 for v in e.sats.values() if np.isfinite(v[2]) and v[0] >= 10) if e else np.nan
                               for e in d['nmea']], float)
    sim_use = np.array([r.n_usable for r in d['sim']], float)
    sim_los = np.array([int(((r.state == LOS) & (r.el >= 10)).sum()) for r in d['sim']], float)
    sim_hdop = np.array([r.dop['hdop'] for r in d['sim']])
    real_hdop = np.array([e.dops[1] if e else np.nan for e in d['nmea']])
    sim_pdop = np.array([r.dop['pdop'] for r in d['sim']])
    real_pdop = d['pvt']['pdop']
    for seg in ('all',) + SEGMENTS:
        m = np.ones(len(h), bool) if seg == 'all' else d['seg'] == seg
        if m.sum() == 0:
            continue
        nn = ne[m][np.isfinite(ne[m])]
        out[seg] = dict(
            epochs=int(m.sum()),
            sim_usable_mean=float(np.mean(sim_use[m])), sim_los10_mean=float(np.mean(sim_los[m])),
            real_used_mean=float(np.nanmean(real_used[m])), real_tracked10_mean=float(np.nanmean(real_tracked10[m])),
            sim_hdop_median=float(np.nanmedian(sim_hdop[m])), real_hdop_median=float(np.nanmedian(real_hdop[m])),
            sim_pdop_median=float(np.nanmedian(sim_pdop[m])), real_pdop_median=float(np.nanmedian(real_pdop[m])),
            real_herr_median=float(np.median(h[m])), real_herr_p95=float(np.percentile(h[m], 95)),
            real_herr_max=float(h[m].max()), real_hacc_median=float(np.median(hacc[m])),
            real_within_hacc=float(np.mean(h[m] <= hacc[m])), real_within_2hacc=float(np.mean(h[m] <= 2 * hacc[m])),
            real_nees2_mean=float(nn.mean()) if len(nn) else None,
            real_nees_in_1sigma=float(np.mean(nn <= 2.2789)) if len(nn) else None,    # chi2(2) 68.27 %
            real_nees_in_2sigma=float(np.mean(nn <= 6.1801)) if len(nn) else None)    # chi2(2) 95.45 %
    series = dict(sim_use=sim_use, sim_los=sim_los, real_used=real_used, real_tracked10=real_tracked10,
                  sim_hdop=sim_hdop, real_hdop=real_hdop, sim_pdop=sim_pdop, real_pdop=real_pdop, herr=h, hacc=hacc)
    return out, series


# ------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    ap.add_argument('--scene', default=os.path.join(REPO, 'data', 'urjc', 'urjc_scene.npz'))
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'phase1'))
    ap.add_argument('--seqs', nargs='+', default=list(urjc.SEQS))
    ap.add_argument('--no-figures', action='store_true')
    ap.add_argument('--override', default='{}', help='JSON merged into the configuration (sensitivity runs)')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(a.config, json.loads(a.override))
    scene = Scene.load_npz(a.scene)
    backend = make_backend(scene, cfg['visibility']['ray_backend'])
    sim = GnssSimulator(cfg, scene=scene, backend=backend)
    frame = sim.frame
    data = {s: load_sequence(s, sim, backend, scene) for s in a.seqs}
    pairs = {s: sat_pairs(d) for s, d in data.items()}
    for s, d in data.items():
        sp = pairs[s]
        mg = obstruction_margin(backend, d, sp, rotation_deg=sim.frame.rotation_deg)
        pairs[s] = np.lib.recfunctions.append_fields(sp, 'margin', mg, usemask=False)

    # --- clock check
    clock = {s: dict(recv_minus_gnss_utc_mean_s=float(d['recv_minus_utc'].mean()),
                     min_s=float(d['recv_minus_utc'].min()), max_s=float(d['recv_minus_utc'].max()))
             for s, d in data.items()}
    # --- satellite geometry vs GSV (integer degrees in NMEA)
    geo = {}
    for s, sp in pairs.items():
        m = sp[np.isfinite(sp['el_obs']) & (sp['el'] > 5)]
        daz = (m['az'] - m['az_obs'] + 180) % 360 - 180
        geo[s] = dict(n=int(len(m)), el_diff_mean=float(np.mean(m['el'] - m['el_obs'])),
                      el_diff_absmax=float(np.max(np.abs(m['el'] - m['el_obs']))),
                      az_diff_mean=float(np.mean(daz)), az_diff_absmax=float(np.max(np.abs(daz))),
                      sim_sats_missing_in_gsv=int(np.sum(~np.isfinite(sp['el_obs']) & (sp['el'] > 10))))
    # --- georeferencing on open-sky epochs (all sequences together)
    src, dst, tags = [], [], []
    for s, d in data.items():
        _, enu = real_errors(d, frame)
        since_in = np.array([d['t'][i] - (d['t'][:i + 1][d['roofed'][:i + 1]].max() if d['roofed'][:i + 1].any()
                                         else -1e9) for i in range(len(d['t']))])
        m = (d['seg'] == 'open') & (d['pvt']['hacc'] < 3.0) & (since_in > 20.0)
        src.append(d['rx'][m, :2])
        dst.append(enu[m, :2])
        tags += [s] * int(m.sum())
    src, dst = np.concatenate(src), np.concatenate(dst)
    R, tv, inl, resid = georef.ransac_rigid_2d(src, dst, thresh=2.5)
    gsum = georef.summary(R, tv, inl, resid)
    nom = np.linalg.norm(dst - src, axis=1)
    gsum['nominal_resid_rms_m'] = float(np.sqrt(np.mean(nom ** 2)))
    gsum['nominal_mean_offset_m'] = [float(x) for x in (dst - src).mean(0)]
    gsum['selection'] = 'segment open, hAcc < 3 m, > 20 s after leaving a roof'
    # vertical: ellipsoidal height of the world z = 0
    hs = []
    for s, d in data.items():
        m = (d['seg'] == 'open') & (d['pvt']['hacc'] < 3.0)
        hs.append(d['pvt']['height'][m] - d['rx'][m, 2])
    h0 = float(np.median(np.concatenate(hs)))
    gsum['world_z0_ellipsoidal_height_m'] = h0
    gsum['config_origin_h_m'] = cfg['origin']['h']

    metrics = dict(clock=clock, satellite_geometry_vs_gsv=geo, georef=gsum, sequences={})
    series = {}
    for s, d in data.items():
        out = {}
        for name, (Rm, tm) in (('nominal', (np.eye(2), np.zeros(2))), ('fitted', (R, tv))):
            e, _ = real_errors(d, frame, Rm, tm)
            out[name], ser = seq_metrics(d, pairs[s], e)
            series[(s, name)] = ser
        C = confusion(pairs[s])
        out['confusion_el10'] = C.tolist()
        out['cn0'] = cn0_stats(pairs[s])
        out['segment_epochs'] = {g: int(np.sum(d['seg'] == g)) for g in SEGMENTS}
        metrics['sequences'][s] = out
    allp = np.concatenate(list(pairs.values()))
    metrics['confusion_el10_all'] = confusion(allp).tolist()
    metrics['cn0_all'] = cn0_stats(allp)
    q = allp[(allp['state'] == BLOCKED) & (allp['seg'] != 'indoor') & (allp['el'] >= 10)]
    bins = [0, 2, 5, 10, 20, 90]
    mrg = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        w = q[(q['margin'] > lo) & (q['margin'] <= hi)]
        tr = w[w['tracked']]
        mrg.append(dict(margin_deg=[lo, hi], n=int(len(w)), tracked=float(np.mean(w['tracked'])) if len(w) else None,
                        used=float(np.mean(w['used'])) if len(w) else None,
                        cn0_minus_nominal=float(np.mean(tr['cn0'] - tr['cn0_nom'])) if len(tr) else None))
    metrics['blocked_outdoor_by_margin'] = mrg
    metrics['cache'] = dict(hits=sim.cache.hits, misses=sim.cache.misses) if sim.cache else None
    with open(os.path.join(a.out, 'metrics.json'), 'w') as fh:
        json.dump(metrics, fh, indent=1)
    np.save(os.path.join(a.out, 'sat_pairs.npy'), allp)
    write_tables(metrics, os.path.join(a.out, 'metrics.md'))
    if not a.no_figures:
        from . import figures
        figures.phase1_figures(a.out, data, pairs, series, sim, backend, scene, metrics)
    print(open(os.path.join(a.out, 'metrics.md')).read())


def _f(x, n=2):
    return '-' if x is None or (isinstance(x, float) and not np.isfinite(x)) else ('%.*f' % (n, x))


def write_tables(m, path):
    L = ['# Phase 1 metrics', '']
    L.append('## Clock: reception stamp - GNSS UTC (NAV-PVT)')
    L.append('| seq | mean [s] | min | max |')
    L.append('|---|---|---|---|')
    for s, c in m['clock'].items():
        L.append('| %s | %.3f | %.3f | %.3f |' % (s, c['recv_minus_gnss_utc_mean_s'], c['min_s'], c['max_s']))
    L += ['', '## Satellite az/el: simulated - NMEA GSV (GSV: integer degrees)', '',
          '| seq | n | el mean | el max abs | az mean | az max abs | sim sats > 10 deg not in GSV |', '|---|---|---|---|---|---|---|']
    for s, g in m['satellite_geometry_vs_gsv'].items():
        L.append('| %s | %d | %.2f | %.2f | %.2f | %.2f | %d |' % (s, g['n'], g['el_diff_mean'], g['el_diff_absmax'],
                                                              g['az_diff_mean'], g['az_diff_absmax'],
                                                              g['sim_sats_missing_in_gsv']))
    g = m['georef']
    L += ['', '## Georeferencing (world -> ENU, rigid 2D)', '',
          '- epochs: %d (%s), inliers %d' % (g['n'], g['selection'], g['n_inliers']),
          '- fitted: rotation %.2f deg, translation (%.2f, %.2f) m, residual rms %.2f m, median %.2f m, p95(all) %.2f m'
          % (g['rotation_deg'], *g['translation_m'], g['resid_rms_m'], g['resid_median_m'], g['resid_p95_all_m']),
          '- nominal (identity): residual rms %.2f m, mean offset (%.2f, %.2f) m'
          % (g['nominal_resid_rms_m'], *g['nominal_mean_offset_m']),
          '- ellipsoidal height of world z=0: %.2f m (config origin.h = %.2f)' % (g['world_z0_ellipsoidal_height_m'],
                                                                                g['config_origin_h_m'])]
    for s, o in m['sequences'].items():
        L += ['', '## %s' % s, '', 'segments: ' + ', '.join('%s %d' % kv for kv in o['segment_epochs'].items()), '']
        for name in ('nominal', 'fitted'):
            L += ['### %s georeference' % name, '',
                  '| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | '
                  'sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |',
                  '|' + '---|' * 19]
            for seg, r in o[name].items():
                L.append('| %s | %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
                    seg, r['epochs'], _f(r['sim_usable_mean'], 1), _f(r['sim_los10_mean'], 1), _f(r['real_used_mean'], 1),
                    _f(r['real_tracked10_mean'], 1), _f(r['sim_hdop_median']), _f(r['real_hdop_median']),
                    _f(r['sim_pdop_median']), _f(r['real_pdop_median']), _f(r['real_herr_median']),
                    _f(r['real_herr_p95']), _f(r['real_herr_max']), _f(r['real_hacc_median']),
                    _f(r['real_within_hacc']), _f(r['real_within_2hacc']), _f(r['real_nees2_mean'], 1),
                    _f(r['real_nees_in_1sigma']), _f(r['real_nees_in_2sigma'])))
            L.append('')
        C = np.array(o['confusion_el10'])
        L += ['confusion (el >= 10 deg; rows predicted, columns observed):', '',
              '| predicted | used | tracked, not used | not tracked |', '|---|---|---|---|']
        for i, nme in enumerate(('LOS', 'attenuated', 'blocked')):
            L.append('| %s | %d | %d | %d |' % (nme, *C[i]))
    C = np.array(m['confusion_el10_all'])
    L += ['', '## All sequences: confusion (el >= 10 deg)', '', '| predicted | used | tracked, not used | not tracked |',
          '|---|---|---|---|']
    for i, nme in enumerate(('LOS', 'attenuated', 'blocked')):
        L.append('| %s | %d | %d | %d |' % (nme, *C[i]))
    L += ['', '## All sequences: real C/N0 by predicted state (tracked, el >= 10 deg)', '',
          '| state/segment | n | C/N0 mean | median | real - nominal mean | std |', '|---|---|---|---|---|---|']
    for k, v in m['cn0_all'].items():
        if isinstance(v, dict):
            L.append('| %s | %d | %.1f | %.1f | %.1f | %.1f |' % (k, v['n'], v['cn0_mean'], v['cn0_median'],
                                                             v['minus_nominal_mean'], v['minus_nominal_std']))
    L += ['', '## Blocked satellites outside buildings, by obstruction margin (el >= 10 deg)', '',
          'margin: how many degrees the model obstacle rises above the satellite along its azimuth', '',
          '| margin [deg] | n | tracked | used | C/N0 - nominal [dB] |', '|---|---|---|---|---|']
    for r in m['blocked_outdoor_by_margin']:
        L.append('| %g-%g | %d | %s | %s | %s |' % (*r['margin_deg'], r['n'], _f(r['tracked']), _f(r['used']),
                                                 _f(r['cn0_minus_nominal'], 1)))
    for k in ('pearson_nominal_vs_real_LOS_open', 'pearson_nominal_vs_real_all'):
        if k in m['cn0_all']:
            L.append('\n%s: %.3f' % (k, m['cn0_all'][k]))
    with open(path, 'w') as fh:
        fh.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
