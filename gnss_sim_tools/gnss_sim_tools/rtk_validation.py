"""RTK validation against the ZED-F9P recordings of 2026-12-22 (NTRIP corrections switched on and off).

    python -m gnss_sim_tools.rtk_validation [--config config/urjc.yaml] [--out out/rtk_validation] [--seeds 5]

Recordings (data/urjc/rtk/rtk_<bag>.npz, from gnss_sim_tools.extract_rtk; base: the network station 1015, 17.9 km
north-east, MSM5 GPS/GLONASS/Galileo/BeiDou at 1 Hz; the rover uses GPS + GLONASS):
  121547  static in the open east of building 3, NTRIP switched on and later off
  122155  loop: open area far east, south street, through building 3 (corrections kept arriving indoors), out of the
          east door
  123022  static near the north facade, NTRIP switched off
  123248  static near the east door, NTRIP switched on (never fixes)

Frames: the receiver's RTK, float and DGNSS positions are in the base's datum (ETRS89) and are converted to ITRF2020
(its SPP ones already are); all go to the world with the world's georeference (config origin with rotation,
georef_rtk.py). Truth: static bags, the mean of the RTK fixed epochs; 123248 never fixes: the lidar localization of
its scans on the campus map (ICP, fitness 0.9, georef_rtk.py); the loop, wheel speed and the integrated gyro
anchored on its two RTK fixed segments (yaw, gyro bias and speed scale fitted on both; the residual at the second
anchor spread linearly in time), 1-2 m in between.

The simulator runs the ZED-F9P emulator (the code of the ROS ublox_emulator) at the real antenna positions and UTC
epochs, with the simulated base at the real station's ARP (from its RTCM 1006) and the corrections delivered at the
seconds the real receiver got them, so both see the same correction timeline. Output: metrics.md / metrics.json
(state durations, times to DGNSS/float/fix, fix hold after the corrections stop, errors per state, indoor/outdoor),
series.npz and figures (timelines real vs simulated, loop map).
"""
import argparse
import json
import os

import numpy as np
import pymap3d as pm
from gnss_sim_core.datum import decimal_year, etrs89_to_itrf

from gnss_sim_core.basestation import BaseStation
from gnss_sim_core.config import load_config
from gnss_sim_core.frames import LocalFrame
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.receiver_emulator import ZedF9pEmulator
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator

from . import phase1, urjc

REPO = urjc.REPO
DATA = os.path.join(REPO, 'data', 'urjc', 'rtk')
LIDAR_TRUTH = {'123248': (12.693, 57.394)}     # antenna in the world from the lidar localization (ICP, 15 scans)
ANTENNA_HEIGHT = 0.383                         # base_footprint -> gps_link of the robot (its /tf_static)
# (case, bag, label, shift of the RTK position in the scene [m]). 123022 stood in the open (its zenith satellites at
# 42-47 dB-Hz, the southern ones attenuated) about 1 m north of the north facade, but the scenes have roof up to
# 0.75 m north of its RTK position in the world (the lidar map is ~1 m off there, a local distortion that the rigid
# georeference does not remove, report_phase6.md): the case is run there and 1 m north, at the first open zenith.
BAGS = [('121547', '121547', 'parado, NTRIP on/off', (0.0, 0.0)), ('122155', '122155', 'vuelta in/out', (0.0, 0.0)),
        ('123022', '123022', 'pared, NTRIP off', (0.0, 0.0)),
        ('123022n', '123022', 'pared, NTRIP off (1 m al norte: cenit abierto en la escena)', (0.0, 1.0)),
        ('123248', '123248', 'entrada, NTRIP on', (0.0, 0.0))]
STATE = {0: 'SPP', 1: 'DGNSS', 2: 'float', 3: 'fixed'}


def load(bag):
    return dict(np.load(os.path.join(DATA, 'rtk_%s.npz' % bag)))


def real_states(p):
    """NAV-PVT -> 0 SPP, 1 DGNSS, 2 float, 3 fixed."""
    return np.where(p[:, 13] == 2, 3, np.where(p[:, 13] == 1, 2, np.where(p[:, 14] == 1, 1, 0))).astype(int)


def to_world(p, frame):
    """NAV-PVT positions -> world: the differential ones (base datum ETRS89) converted to ITRF2020 first."""
    lat, lon, h = p[:, 3].copy(), p[:, 4].copy(), p[:, 5].copy()
    diff = real_states(p) >= 1
    if diff.any():
        lat[diff], lon[diff], h[diff] = etrs89_to_itrf(lat[diff], lon[diff], h[diff], decimal_year(p[0, 1]))
    return frame.geodetic2enu(lat, lon, h)


def loop_truth(d, e, st):
    """antenna xy of the loop: wheel speed + integrated gyro, fitted to both RTK fixed segments."""
    p, o, imu = d['pvt'], d['odom'], d['imu']
    t = p[:, 0]
    fx = np.flatnonzero(st == 3)
    gap = np.flatnonzero(np.diff(fx) > 1)
    i1, i2 = fx[:gap[0] + 1], fx[gap[0] + 1:]
    to, v = o[:, 0], o[:, 4]
    dt = np.diff(to, prepend=to[0])
    ti, wz = imu[:, 0], imu[:, 2]
    lev = d['lever'][:2]

    def track(yaw0, bias, scale):
        yg = np.r_[0, np.cumsum((wz[1:] - bias) * np.diff(ti))]
        y = np.interp(to, ti, yg) + yaw0
        x, yy = np.cumsum(scale * v * np.cos(y) * dt), np.cumsum(scale * v * np.sin(y) * dt)
        yt = np.interp(t, to, y)
        return np.c_[np.interp(t, to, x) + np.cos(yt) * lev[0] - np.sin(yt) * lev[1],
                     np.interp(t, to, yy) + np.sin(yt) * lev[0] + np.cos(yt) * lev[1]]

    def cost(yaw0, bias, scale):
        a = track(yaw0, bias, scale)
        tr = (e[i1, :2] - a[i1]).mean(0)
        r = np.r_[np.hypot(*(a[i1] + tr - e[i1, :2]).T), np.hypot(*(a[i2] + tr - e[i2, :2]).T)]
        return np.sqrt(np.mean(r ** 2)), a + tr

    best = None
    for bias in np.arange(-3e-3, 3.01e-3, 2.5e-4):
        for scale in (0.98, 0.99, 1.0, 1.01, 1.02):
            y = min(np.radians(np.arange(-180, 180, 2.0)), key=lambda y0: cost(y0, bias, scale)[0])
            for yaw0 in y + np.radians(np.arange(-2, 2.01, 0.1)):
                c, a = cost(yaw0, bias, scale)
                if best is None or c < best[0]:
                    best = (c, a, (yaw0, bias, scale))
    _, a, prm = best
    a[i1] = e[i1, :2]
    end = (e[i2, :2] - a[i2]).mean(0)                    # residual at the second anchor: spread in time
    mid = slice(i1[-1] + 1, i2[0])
    w = (t[mid] - t[i1[-1]]) / (t[i2[0]] - t[i1[-1]])
    a[mid] += w[:, None] * end
    a[i2] = e[i2, :2]
    return a, dict(yaw0_deg=float(np.degrees(prm[0])), gyro_bias=float(prm[1]), speed_scale=float(prm[2]),
                   rms_anchors_m=float(best[0]), residual_second_anchor_m=float(np.hypot(*end)))


def truth(bag, d, frame):
    """antenna truth in the world: xy, z (nan where unknown) and how it was obtained."""
    p = d['pvt']
    st = real_states(p)
    e = to_world(p, frame)
    info = {}
    z = np.full(len(p), np.nan)
    if bag == '122155':
        xy, info = loop_truth(d, e, st)
    elif bag in LIDAR_TRUTH:
        info['truth_from'] = 'lidar localization on the campus map'
        xy = np.tile(LIDAR_TRUTH[bag], (len(p), 1))
    else:
        info['truth_from'] = 'RTK fixed mean'
        xy = np.tile(np.median(e[st == 3, :2], axis=0), (len(p), 1))
        z[:] = np.median(e[st == 3, 2])
    return xy, z, info


def scene_heights(bags, scene, backend, frame):
    """RTK antenna height minus the scene's ground + the robot's antenna height (the scene's vertical error)."""
    out = {}
    for b in bags:
        d = load(b)
        st = real_states(d['pvt'])
        e = to_world(d['pvt'], frame)[st == 3]
        xy = np.median(e[:, :2], axis=0)[None]
        out[b] = float(np.median(e[:, 2]) - phase1.ground_height(backend, scene, xy)[0] - ANTENNA_HEIGHT)
    return out


def roofed(backend, rx):
    t, _ = backend.first_opaque(rx, np.tile([0, 0, 1.0], (len(rx), 1)))
    return np.isfinite(t)


def simulate(cfg, scene, backend, d, rx, zg, seed):
    p = d['pvt']
    emu = ZedF9pEmulator(dict(cfg, constellations=['G', 'R', 'E', 'C', 'J'], seed=seed), scene=scene,
                         backend=backend)
    emu.gnss_enabled.update({2: False, 3: False})        # the robot's rover.yaml: GPS, SBAS, QZSS, GLONASS
    arp = d['arp'][0]
    lat, lon, h = pm.ecef2geodetic(*arp[2:])             # ETRS89 (the 1006 of MAD1): compared in ITRF, so the
    base = BaseStation(GnssSimulator(dict(cfg, constellations=['G', 'R'])), lat, lon, h, station_id=int(arp[1]),
                       seed=seed, datum='ETRS89', t_unix=p[0, 1])   # base is placed at its ITRF position ...
    base.pos_err = np.zeros(3)                           # ... and broadcasts it (no datum offset in the output)
    emu.base_offset_enu = np.zeros(3)
    emu.base_code_sigma_m = base.code_sigma
    utc_of_rt = np.median(p[:, 1] - p[:, 0])              # receiver UTC - bag log time
    arrivals = np.unique(np.floor(d['rtcm'][:, 0] + utc_of_rt))   # seconds with corrections (UTC)
    vel = np.gradient(rx, p[:, 1], axis=0) if len(p) > 1 else np.zeros_like(rx)
    rows = []
    sent = 0
    if real_states(p)[0] == 3 and len(arrivals) and arrivals[0] <= p[0, 1] + 1:   # the recording begins fixed
        emu.handle_input(base.frames(p[0, 1] - 1.0, with_station=True), p[0, 1] - 0.7)
        emu.rtk.warm_start(p[0, 1] - 1.0, float(np.median(d['relpos'][:, 5])) / 1e3)
    for k, tk in enumerate(p[:, 1]):
        while sent < len(arrivals) and arrivals[sent] <= tk:
            ta = arrivals[sent]
            emu.handle_input(base.frames(ta, with_station=(sent % 10 == 0)), ta + 0.3)
            sent += 1
        _, inf = emu.epoch(tk, rx[k], vel[k], tk, ground_z=zg[k])
        err = inf['error'] if inf['ok'] else np.full(3, np.nan)
        rows.append((tk, inf['state'], np.hypot(*err[:2]), err[2], np.hypot(*inf['sigma'][:2]) if inf['ok'] else
                     np.nan, np.nan if inf['age'] is None else inf['age'], inf['n_clean'], inf['n_used']))
    return np.array(rows, dtype=[('t', float), ('state', int), ('herr', float), ('verr', float), ('hsig', float),
                                 ('age', float), ('clean', int), ('used', int)])


def real_series(d, xy, z, frame):
    p = d['pvt']
    e = to_world(p, frame)
    rx = np.c_[xy, z]
    g = d['gga']
    age = np.interp(p[:, 0], g[:, 0], np.nan_to_num(g[:, 5], nan=-1.0))
    age[age < 0] = np.nan
    return np.array(list(zip(p[:, 1], real_states(p), np.hypot(*(e[:, :2] - rx[:, :2]).T), e[:, 2] - rx[:, 2],
                             p[:, 7], age, np.zeros(len(p), int), p[:, 9].astype(int))), dtype=[
        ('t', float), ('state', int), ('herr', float), ('verr', float), ('hsig', float), ('age', float),
        ('clean', int), ('used', int)])


def events(s, corr_t):
    """times (from the corrections' start / end) of the first DGNSS, float, fixed and of the end of the fix."""
    t = s['t']
    out = {}
    on = corr_t[0]
    if on > t[0] + 2:                                     # corrections switched on during the recording
        for st, name in ((1, 'dgnss'), (2, 'float'), (3, 'fixed')):
            k = np.flatnonzero((t >= on) & (s['state'] >= st))
            out['to_%s_s' % name] = float(t[k[0]] - on) if len(k) else None
        k = np.flatnonzero((t >= on) & (s['state'] == 3))
        out['float_to_fix_s'] = None
        if len(k):
            f = np.flatnonzero((t >= on) & (s['state'] == 2))
            out['float_to_fix_s'] = float(t[k[0]] - t[f[0]]) if len(f) and f[0] < k[0] else 0.0
    off = corr_t[-1]
    if off < t[-1] - 5:                                   # switched off
        k = np.flatnonzero(t > off)
        fixed_after = t[k][s['state'][k] == 3]
        out['fix_hold_after_off_s'] = float(fixed_after[-1] - off) if len(fixed_after) else 0.0
        out['state_after_hold'] = STATE[int(s['state'][-1])]
    return out


def summary(s, inside):
    out = {}
    for st, name in STATE.items():
        m = s['state'] == st
        out['frac_%s' % name] = float(m.mean())
        if m.any() and np.any(np.isfinite(s['herr'][m])):
            out['herr_%s_median_m' % name] = float(np.nanmedian(s['herr'][m]))
            out['herr_%s_p95_m' % name] = float(np.nanpercentile(s['herr'][m], 95))
            out['hsig_%s_median_m' % name] = float(np.nanmedian(s['hsig'][m]))
    for lab, m in (('in', inside), ('out', ~inside)):
        if m.any():
            out['states_%s' % lab] = {STATE[k]: float(np.mean(s['state'][m] == k)) for k in STATE}
            out['herr_%s_median_m' % lab] = float(np.nanmedian(s['herr'][m])) if np.any(
                np.isfinite(s['herr'][m])) else None
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(REPO, 'config', 'urjc.yaml'))
    ap.add_argument('--scene', default=os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz'))
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'rtk_validation'))
    ap.add_argument('--seeds', type=int, default=5)
    ap.add_argument('--bags', nargs='*', default=[c for c, _, _, _ in BAGS])
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    cfg = load_config(a.config)
    frame = LocalFrame.from_origin(cfg['origin'])
    scene = Scene.load_npz(a.scene)
    be = make_backend(scene)
    res = dict(rtk_antenna_minus_scene_ground_plus_antenna_m=scene_heights(['121547', '123022'], scene, be, frame))
    series = {}
    for case, bag, label, shift in BAGS:
        if case not in a.bags and bag not in a.bags:
            continue
        d = load(bag)
        xy, z, info = truth(bag, d, frame)
        sxy = xy + np.asarray(shift)                      # position in the scene
        zg = phase1.ground_height(be, scene, sxy)
        rx = np.c_[sxy, zg + ANTENNA_HEIGHT]
        inside = roofed(be, rx)
        utc_of_rt = np.median(d['pvt'][:, 1] - d['pvt'][:, 0])
        corr_t = np.sort(d['rtcm'][:, 0] + utc_of_rt)
        real = real_series(d, xy, z, frame)
        r = dict(label=label, truth=info, shift_m=list(shift), baseline_km=float(np.median(d['relpos'][:, 5]) / 1e3),
                 roofed_fraction=float(inside.mean()), real=dict(summary(real, inside), **events(real, corr_t)),
                 sim=[])
        series['%s_real' % case] = real
        series['%s_inside' % case] = inside
        series['%s_xy' % case] = rx
        for sd in range(a.seeds):
            s = simulate(cfg, scene, be, d, rx, zg, sd)
            series['%s_sim%d' % (case, sd)] = s
            r['sim'].append(dict(summary(s, inside), **events(s, corr_t)))
        res[case] = r
        print(case, label, json.dumps({'real': {k: v for k, v in r['real'].items() if not k.startswith('states')},
                                       'sim0': {k: v for k, v in r['sim'][0].items() if not k.startswith('states')}},
                                      default=lambda x: round(x, 3)))
    json.dump(res, open(os.path.join(a.out, 'metrics.json'), 'w'), indent=1)
    np.savez_compressed(os.path.join(a.out, 'series.npz'), **series)
    write_md(res, os.path.join(a.out, 'metrics.md'))
    figures(res, series, a.out)


def _f(v, n=2):
    if v is None:
        return '—'
    if isinstance(v, str):
        return v
    return ('%.' + str(n) + 'f') % v


def _sim_stat(sims, key):
    v = [s.get(key) for s in sims if s.get(key) is not None]
    if not v:
        return '—'
    if isinstance(v[0], str):
        return '/'.join(sorted(set(v)))
    return '%s (%s–%s)' % (_f(float(np.median(v)), 1), _f(min(v), 1), _f(max(v), 1))


def write_md(res, path):
    keys = [('to_dgnss_s', 'correcciones → DGNSS (s)'), ('to_float_s', 'correcciones → float (s)'),
            ('to_fixed_s', 'correcciones → fix (s)'), ('float_to_fix_s', 'float → fix (s)'),
            ('fix_hold_after_off_s', 'fix mantenido tras cortar (s)'), ('state_after_hold', 'estado final'),
            ('frac_SPP', 'fracción SPP'), ('frac_DGNSS', 'fracción DGNSS'), ('frac_float', 'fracción float'),
            ('frac_fixed', 'fracción fix'), ('herr_SPP_median_m', 'error H SPP mediana (m)'),
            ('herr_DGNSS_median_m', 'error H DGNSS mediana (m)'), ('herr_float_median_m', 'error H float mediana (m)'),
            ('herr_fixed_median_m', 'error H fix mediana (m)'), ('herr_in_median_m', 'error H interior mediana (m)'),
            ('herr_out_median_m', 'error H exterior mediana (m)')]
    n_seeds = len(next(v for v in res.values() if isinstance(v, dict) and 'sim' in v)['sim'])
    L = ['# Validación RTK: grabaciones del 2026-12-22 frente al simulador', '',
         'Simulado: mediana (mínimo–máximo) de %d semillas.' % n_seeds, '']
    for bag, r in res.items():
        if not isinstance(r, dict) or 'sim' not in r:
            continue
        L += ['## %s: %s (línea base %.1f km)' % (bag, r['label'], r['baseline_km']), '',
              '| métrica | real | simulado |', '|---|---|---|']
        for k, name in keys:
            if r['real'].get(k) is None and all(s.get(k) is None for s in r['sim']):
                continue
            L.append('| %s | %s | %s |' % (name, _f(r['real'].get(k)), _sim_stat(r['sim'], k)))
        L.append('')
    open(path, 'w').write('\n'.join(L) + '\n')


def figures(res, series, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fd = os.path.join(out, 'figures')
    os.makedirs(fd, exist_ok=True)
    colors = {0: '#c0392b', 1: '#e67e22', 2: '#2e86c1', 3: '#27ae60'}
    bags = [c for c, _, _, _ in BAGS if '%s_real' % c in series]
    fig, axs = plt.subplots(len(bags), 1, figsize=(11, 2.6 * len(bags)), squeeze=False)
    for ax, bag in zip(axs[:, 0], bags):
        real = series['%s_real' % bag]
        t0 = real['t'][0]
        rows = [('real', real)] + [('sim %d' % k, series['%s_sim%d' % (bag, k)]) for k in range(5)
                                   if '%s_sim%d' % (bag, k) in series]
        for i, (name, s) in enumerate(rows):
            for st in STATE:
                m = s['state'] == st
                ax.scatter(s['t'][m] - t0, np.full(m.sum(), -i), c=colors[st], s=6, marker='s', lw=0)
        ins = series['%s_inside' % bag]
        if ins.any():
            ax.fill_between(real['t'] - t0, 0.6, 0.9, where=ins, color='0.6', step='mid', lw=0)
        age = real['age']
        has = np.isfinite(age) & (age <= 60)
        ax.fill_between(real['t'] - t0, 0.95, 1.25, where=np.isfinite(age) & (age <= 3), color='k', step='mid', lw=0)
        ax.set_yticks([1.1, 0.75] + [-i for i in range(len(rows))])
        ax.set_yticklabels(['correcciones', 'bajo techo'] + [n for n, _ in rows], fontsize=8)
        ax.set_title('%s: %s' % (bag, res[bag]['label']), fontsize=10)
        ax.set_xlim(0, real['t'][-1] - t0)
        del has
    axs[-1, 0].set_xlabel('t (s)')
    handles = [plt.Line2D([], [], color=colors[k], marker='s', ls='', label=v) for k, v in STATE.items()]
    fig.legend(handles=handles, loc='upper right', ncol=4, fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(os.path.join(fd, 'rtk_validation_timelines.png'), dpi=110)
    plt.close(fig)
    fig, axs = plt.subplots(len(bags), 1, figsize=(11, 2.4 * len(bags)), squeeze=False)
    for ax, bag in zip(axs[:, 0], bags):
        real = series['%s_real' % bag]
        t0 = real['t'][0]
        ax.semilogy(real['t'] - t0, np.maximum(real['herr'], 1e-3), 'k.', ms=3, label='real')
        s = series['%s_sim0' % bag]
        ax.semilogy(s['t'] - t0, np.maximum(s['herr'], 1e-3), '.', color='#c0392b', ms=3, label='simulado (semilla 0)')
        ax.set_ylabel('error H (m)')
        ax.set_title('%s: %s' % (bag, res[bag]['label']), fontsize=10)
        ax.grid(alpha=0.3)
    axs[0, 0].legend(fontsize=8)
    axs[-1, 0].set_xlabel('t (s)')
    fig.tight_layout()
    fig.savefig(os.path.join(fd, 'rtk_validation_errors.png'), dpi=110)
    plt.close(fig)


if __name__ == '__main__':
    main()
