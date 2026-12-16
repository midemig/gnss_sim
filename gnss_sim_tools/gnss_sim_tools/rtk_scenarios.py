"""RTK / correction-link scenarios without ROS: the ZED-F9P emulator, the simulated base and a link model run in one
process along the URJC reference trajectories (the same code the ROS nodes use).

    python -m gnss_sim_tools.rtk_scenarios [--out out/rtk] [--quick]

Scenarios (all parameters are the documented assumptions of config/default.yaml receiver.rtk unless stated):
  baseline      NTRIP over internet, base 0.6 km north, no outage (gb1, gi1)
  tunnel        same with a 60 s link cut (gb1, t = 60..120 s)
  indoor_cell   internet without coverage under a roof (gi1: the robot enters building 3)
  radio_868     868 MHz modem from the base (27 dBm, 2 dBi, -110 dBm, n = 2.7, 4 dB shadowing), obstruction by the
                scene (gi1, gb1)
  base_distance base at 1, 5, 10, 20, 35, 50 km (internet, gb1)
  base_quality  base position broadcast 0.5 m off; base code noise 1 m (gb1)
"""
import argparse
import json
import os

import numpy as np

from gnss_sim_core.basestation import BaseStation
from gnss_sim_core.config import load_config
from gnss_sim_core.links import InternetLink, PassLink, RadioLink
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.receiver_emulator import ZedF9pEmulator
from gnss_sim_core.rtk import STATE_NAMES
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator

from . import phase1, urjc

REPO = urjc.REPO


def trajectory(seq, backend, scene, step=1.0):
    gn = urjc.load_gnss(seq)
    gt = urjc.load_gt(seq, float(gn['first_scan']))
    t = np.arange(np.ceil(gt['t'][0]) + 1, gt['t'][-1] - 1, step)
    yaw = np.unwrap(gt['yaw_world'])

    def ant(tt):
        g = dict(xy_world=np.c_[np.interp(tt, gt['t'], gt['xy_world'][:, 0]),
                                np.interp(tt, gt['t'], gt['xy_world'][:, 1])], yaw_world=np.interp(tt, gt['t'], yaw))
        return urjc.antenna_xy(g, gn['lever'])
    xy = ant(t)
    vel = np.c_[(ant(t + 0.25) - ant(t - 0.25)) / 0.5, np.zeros(len(t))]
    zg = phase1.ground_height(backend, scene, xy)
    return t, np.c_[xy, zg + gn['lever'][2]], vel, zg


def run(cfg, scene, backend, seq, link_kind='internet', base_offset_enu=(0.0, 600.0), link_kw=None, base_kw=None,
        seed=0):
    emu = ZedF9pEmulator(dict(cfg, constellations=['G', 'R', 'E', 'C', 'J']), scene=scene, backend=backend)
    emu.gnss_enabled.update({2: False, 3: False})          # the robot's rover.yaml: GPS, SBAS, QZSS, GLONASS
    t, rx, vel, zg = trajectory(seq, backend, scene)
    fr = emu.sim.frame
    bz = float(np.median(zg)) + 2.0
    lat, lon, h = fr.enu2geodetic(np.array([base_offset_enu[0], base_offset_enu[1], bz]))
    base = BaseStation(GnssSimulator(dict(cfg, constellations=['G', 'R'])), lat, lon, h, seed=seed, **(base_kw or {}))
    emu.base_offset_enu = base.pos_err @ fr.R.T            # side channel: broadcast - true base, ECEF -> ENU
    emu.base_code_sigma_m = base.code_sigma
    lk = dict(link_kw or {})
    if link_kind == 'internet':
        link = InternetLink(backend=backend, seed=seed, **lk)
    elif link_kind == 'radio':
        link = RadioLink(base.enu, backend=backend, materials=cfg['materials'], seed=seed, **lk)
    else:
        link = PassLink(seed=seed, **lk)
    pending = []
    rows = []
    for k, (tk, p, v, z) in enumerate(zip(t, rx, vel, zg)):
        frames = base.frames(tk, with_station=(k % 10 == 0))
        ok, delay, info = link.decide(tk, p)
        if ok:
            pending.append((tk + delay, frames))
        keep = []
        for ta, f in pending:
            if ta <= tk + 0.5:
                emu.handle_input(f, ta)
            else:
                keep.append((ta, f))
        pending = keep
        _, inf = emu.epoch(tk, p, v, tk, ground_z=z)
        rows.append((tk, inf['state'], np.hypot(*inf['error'][:2]) if inf['ok'] else np.nan,
                     np.hypot(*inf['sigma'][:2]) if inf['ok'] else np.nan,
                     np.nan if inf['age'] is None else inf['age'], inf['baseline_km'], inf['n_clean'], ok,
                     info.get('margin_db', np.nan)))
    dt = np.dtype([('t', float), ('state', int), ('herr', float), ('hsig', float), ('age', float), ('base_km', float),
                   ('clean', int), ('link_ok', bool), ('margin_db', float)])
    return np.array(rows, dtype=dt), t[0]


def summarise(r):
    out = dict(epochs=int(len(r)))
    for s, name in STATE_NAMES.items():
        out['frac_%s' % name.replace(' ', '_')] = float(np.mean(r['state'] == s))
    fx = np.flatnonzero(r['state'] == 3)
    out['time_to_first_fix_s'] = float(r['t'][fx[0]] - r['t'][0]) if len(fx) else None
    for s, name in ((3, 'fixed'), (2, 'float')):
        e = r['herr'][r['state'] == s]
        if len(e):
            out['herr_%s_median_m' % name] = float(np.nanmedian(e))
            out['herr_%s_p95_m' % name] = float(np.nanpercentile(e, 95))
    out['herr_all_median_m'] = float(np.nanmedian(r['herr']))
    out['herr_all_p95_m'] = float(np.nanpercentile(r['herr'], 95))
    out['link_delivered'] = float(np.mean(r['link_ok']))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    ap.add_argument('--scene', default=os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz'))
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'rtk'))
    ap.add_argument('--quick', action='store_true', help='fewer distances, one sequence per scenario')
    ap.add_argument('--only', default='', help='run only the scenarios whose name contains this text (merged into '
                    'the existing metrics.json)')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(a.config)
    scene = Scene.load_npz(a.scene)
    be = make_backend(scene)
    S = []
    S.append(('baseline gb1', 'gb1', 'internet', (0, 600), dict(indoor_outage=False), None))
    S.append(('baseline gi1', 'gi1', 'internet', (0, 600), dict(indoor_outage=False), None))
    S.append(('tunnel 60 s gb1', 'gb1', 'internet', (0, 600), dict(indoor_outage=False, outage_windows=[(60, 120)]),
              None))
    S.append(('indoor no cell gi1', 'gi1', 'internet', (0, 600), dict(indoor_outage=True), None))
    S.append(('radio 868 MHz gi1', 'gi1', 'radio', (0, 600), {}, None))
    S.append(('radio 868 MHz gb1', 'gb1', 'radio', (0, 600), {}, None))
    S.append(('radio 868 MHz gb1, base 3 km', 'gb1', 'radio', (0, 3000), {}, None))
    S.append(('radio 2.4 GHz 20 dBm gi1, base 1 km', 'gi1', 'radio', (0, 1000),
              dict(freq_mhz=2400.0, tx_power_dbm=20.0, sensitivity_dbm=-100.0), None))
    S.append(('radio 868 MHz 14 dBm gb1, base 8 km', 'gb1', 'radio', (0, 8000), dict(tx_power_dbm=14.0), None))
    for d in ([5, 35] if a.quick else [1, 5, 10, 20, 35, 50]):
        S.append(('base %d km gb1' % d, 'gb1', 'internet', (0, d * 1000.0), dict(indoor_outage=False), None))
    S.append(('base position 0.5 m off gb1', 'gb1', 'internet', (0, 600), dict(indoor_outage=False),
              dict(position_error_m=0.5)))
    S.append(('base code noise 1 m gb1', 'gb1', 'internet', (0, 600), dict(indoor_outage=False),
              dict(code_sigma_m=1.0)))
    results, series = {}, {}
    if a.only and os.path.exists(os.path.join(a.out, 'metrics.json')):
        results = json.load(open(os.path.join(a.out, 'metrics.json')))
        old = np.load(os.path.join(a.out, 'series.npz'))
        series = {k.replace('_', ' '): old[k] for k in old.files}
        S = [x for x in S if a.only in x[0]]
    for name, seq, kind, off, lk, bk in S:
        r, t0 = run(cfg, scene, be, seq, kind, off, lk, bk)
        results[name] = summarise(r)
        series[name] = r
        print('%-30s %s' % (name, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in results[name].items()}))
    json.dump(results, open(os.path.join(a.out, 'metrics.json'), 'w'), indent=1)
    np.savez_compressed(os.path.join(a.out, 'series.npz'), **{k.replace(' ', '_'): v for k, v in series.items()})
    order = [x[0] for x in S] if not a.only else list(results)
    results = {k: results[k] for k in order if k in results}
    write_md(results, os.path.join(a.out, 'metrics.md'))
    figures(series, a.out, cfg, scene, be)


def _f(v, n=2):
    return '-' if v is None or (isinstance(v, float) and not np.isfinite(v)) else ('%.*f' % (n, v) if isinstance(v, float) else str(v))


def write_md(res, path):
    cols = ['frac_RTK_fixed', 'frac_RTK_float', 'frac_DGNSS', 'frac_SPP', 'time_to_first_fix_s', 'herr_fixed_median_m',
            'herr_fixed_p95_m', 'herr_float_median_m', 'herr_all_median_m', 'herr_all_p95_m', 'link_delivered']
    L = ['| scenario | ' + ' | '.join(cols) + ' |', '|' + '---|' * (len(cols) + 1)]
    for k, r in res.items():
        L.append('| %s | ' % k + ' | '.join(_f(r.get(c), 3) for c in cols) + ' |')
    open(path, 'w').write('\n'.join(L) + '\n')


def figures(series, out, cfg, scene, be):
    from .figures import AQUA, BLUE, INK, MUTED, ORANGE, YELLOW, _save, plt
    fd = os.path.join(out, 'figures')
    os.makedirs(fd, exist_ok=True)
    col = {0: MUTED, 1: YELLOW, 2: AQUA, 3: BLUE}
    names = [n for n in series if not n.startswith('base ') or n.startswith('base position') or
             n.startswith('base code')][:7]
    fig, axs = plt.subplots(len(names), 1, figsize=(10, 1.9 * len(names)), sharex=False)
    for ax, n in zip(axs, names):
        r = series[n]
        t = r['t'] - r['t'][0]
        for s in range(4):
            m = r['state'] == s
            ax.scatter(t[m], np.maximum(r['herr'][m], 1e-3), s=6, color=col[s], label=STATE_NAMES[s])
        lost = ~r['link_ok']
        ax.fill_between(t, 1e-3, 1e3, where=lost, color=ORANGE, alpha=0.12, step='mid', linewidth=0)
        ax.set_yscale('log')
        ax.set_ylim(3e-3, 300)
        ax.set_ylabel('m')
        ax.set_title(n + '   (orange band: corrections not delivered)', fontsize=9, loc='left')
    axs[0].legend(ncol=4, loc='upper right', fontsize=7, markerscale=2)
    axs[-1].set_xlabel('time [s]')
    _save(fig, os.path.join(fd, 'rtk_timelines.png'))
    dist = sorted([(float(n.split()[1]), n) for n in series if n.startswith('base ') and n.split()[1].replace('.', '').isdigit()])
    if dist:
        fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
        d = [x for x, _ in dist]
        fix = [np.mean(series[n]['state'] == 3) for _, n in dist]
        ttf = [(series[n]['t'][np.flatnonzero(series[n]['state'] == 3)[0]] - series[n]['t'][0])
               if np.any(series[n]['state'] == 3) else np.nan for _, n in dist]
        e50 = [np.nanmedian(series[n]['herr'][series[n]['state'] == 3]) if np.any(series[n]['state'] == 3) else np.nan
               for _, n in dist]
        e_all = [np.nanmedian(series[n]['herr']) for _, n in dist]
        ax[0].plot(d, fix, 'o-', color=BLUE, label='fraction of epochs RTK fixed')
        ax[0].set_xlabel('distance to the base [km]')
        ax[0].set_ylim(0, 1.05)
        ax2 = ax[0].twinx() if False else None
        ax[0].legend(loc='lower left')
        ax[1].plot(d, e50, 'o-', color=BLUE, label='median error when fixed')
        ax[1].plot(d, e_all, 's--', color=ORANGE, label='median error, all epochs')
        ax[1].set_yscale('log')
        ax[1].set_xlabel('distance to the base [km]')
        ax[1].set_ylabel('horizontal error [m]')
        ax[1].legend()
        for x, y in zip(d, ttf):
            if np.isfinite(y):
                ax[0].annotate('%.0f s' % y, (x, 0.05), fontsize=7, color=INK, ha='center')
        ax[0].set_title('time to first fix annotated')
        _save(fig, os.path.join(fd, 'rtk_base_distance.png'))
    # radio coverage map around building 3 (base 0.6 km north, 868 MHz, no shadowing)
    base_enu = np.array([0.0, 600.0, 2.0])
    lk = RadioLink(base_enu, backend=be, materials=cfg['materials'], shadowing_db=0.0)
    xs, ys = np.arange(-70, 85, 2.0), np.arange(-50, 100, 2.0)
    M = np.full((len(ys), len(xs)), np.nan)
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            M[i, j] = lk.power(np.array([x, y, 0.4]))[0] - lk.sens
    fig, ax = plt.subplots(figsize=(7, 6.5))
    im = ax.imshow(M, origin='lower', extent=[xs[0], xs[-1], ys[0], ys[-1]], cmap='RdBu', vmin=-30, vmax=30)
    fig.colorbar(im, ax=ax, label='radio link margin [dB] (868 MHz, base 600 m north, 2 m mast)')
    for seq in urjc.SEQS:
        g = urjc.load_gnss(seq)
        ax.plot(*urjc.load_gt(seq, float(g['first_scan']))['xy_world'].T, color=INK, lw=0.6)
    ax.set_title('Correction radio coverage at the robot antenna (no shadowing)')
    ax.grid(False)
    _save(fig, os.path.join(fd, 'radio_margin_map.png'))


if __name__ == '__main__':
    main()
