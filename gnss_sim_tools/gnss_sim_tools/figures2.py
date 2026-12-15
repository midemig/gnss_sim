"""Phase 2 figures (same palette and conventions as figures.py)."""
import os

import numpy as np

from gnss_sim_core import dll
from gnss_sim_core.receiver import PATH_NAMES

from .figures import AQUA, BLUE, INK, MAGENTA, MUTED, ORANGE, SEG_COLORS, YELLOW, _save, _seg_band, plt, sky_mask

PATH_COLORS = {0: BLUE, 1: AQUA, 2: ORANGE, 3: YELLOW, 4: MUTED}


def phase2_figures(out, data, arrays, tables, sim, backend, scene):
    fd = os.path.join(out, 'figures')
    os.makedirs(fd, exist_ok=True)
    envelope_figure(os.path.join(fd, 'dll_envelope.png'))
    for s in data:
        timeseries(os.path.join(fd, 'p2_timeseries_%s.png' % s), s, data[s], arrays[s])
        skyplots(os.path.join(fd, 'p2_skyplots_%s.png' % s), s, data[s], backend)
    cdfs(os.path.join(fd, 'p2_error_cdf.png'), data, arrays)
    cn0_figure(os.path.join(fd, 'p2_cn0.png'), np.concatenate(list(tables.values())))
    coverage(os.path.join(fd, 'p2_covariance.png'), data, arrays)
    topview(os.path.join(fd, 'p2_scene_v2.png'), backend, scene, data)


def envelope_figure(path):
    D = np.linspace(0.0, 1.6, 161)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for (d, corr, name), c in zip([(1.0, dll.r_bpsk, 'BPSK d=1'), (0.5, dll.r_bpsk, 'BPSK d=0.5'),
                                   (0.1, dll.r_bpsk, 'BPSK d=0.1'), (0.1, dll.r_boc11, 'BOC(1,1) d=0.1')],
                                  (BLUE, AQUA, ORANGE, MAGENTA)):
        ip, op = dll.envelope(0.5, D, d, corr)
        ax[0].plot(D, ip, color=c, label=name)
        ax[0].plot(D, op, color=c, ls='--')
    ax[0].axhline(0, color=MUTED, lw=0.8)
    ax[0].set_xlabel('multipath delay [chips]')
    ax[0].set_ylabel('code tracking error [chips]')
    ax[0].set_title('NC early-minus-late, alpha = 0.5 (solid: in phase, dashed: opposite)')
    ax[0].legend()
    # running envelope vs carrier phase for C/A d = 1 in metres
    lam = 0.1903
    Dm = np.linspace(0, 450, 451)
    chip = 293.05
    err = [dll.track([1, 0.5], [0, x / chip], [0, -2 * np.pi * x / lam], 1.0)[0] * chip for x in Dm]
    ip, op = dll.envelope(0.5, Dm / chip, 1.0)
    ax[1].fill_between(Dm, op * chip, ip * chip, color=BLUE, alpha=0.15, label='envelope (alpha 0.5, d 1)')
    ax[1].plot(Dm, err, color=BLUE, lw=0.6, label='error with phase from the excess path')
    ax[1].set_xlabel('excess path [m]')
    ax[1].set_ylabel('pseudorange error [m]')
    ax[1].set_title('GPS C/A')
    ax[1].legend()
    _save(fig, path)


def timeseries(path, seq, d, A):
    t = d['t'] - d['t'][0]
    fig, ax = plt.subplots(4, 1, figsize=(10, 9), sharex=True, gridspec_kw=dict(height_ratios=[0.25, 1, 1, 1]))
    _seg_band(ax[0], d['t'], d['seg'])
    ax[0].set_title('%s: simulated receiver vs real u-blox' % seq, pad=28)
    hs = np.linalg.norm(A['e_sim'], axis=1)
    hr = np.linalg.norm(A['e_real'], axis=1)
    ss = np.sqrt(np.trace(A['cov_sim'], axis1=1, axis2=2))
    sr = np.sqrt(np.trace(A['cov_real'], axis1=1, axis2=2))
    ax[1].plot(t, hr, color=ORANGE, label='real error')
    ax[1].plot(t, hs, color=BLUE, label='simulated error')
    ax[1].set_yscale('log')
    ax[1].set_ylabel('horizontal error [m]')
    ax[1].legend(loc='upper right', ncol=2)
    ax[2].plot(t, sr, color=ORANGE, label='real: reported 2D sigma (NAV-COV)')
    ax[2].plot(t, ss, color=BLUE, label='sim: reported 2D sigma (residuals)')
    ax[2].set_yscale('log')
    ax[2].set_ylabel('m')
    ax[2].legend(loc='upper right', ncol=2)
    ax[3].plot(t, A['nused_real'], color=ORANGE, label='real used')
    ax[3].plot(t, A['nused_sim'], color=BLUE, label='sim used')
    ax[3].set_ylabel('satellites')
    ax[3].set_xlabel('time [s]')
    ax[3].legend(loc='lower right', ncol=2)
    _save(fig, path)


def skyplots(path, seq, d, backend):
    picks = []
    for g in ('indoor', 'transition', 'facade', 'trees', 'open'):
        idx = np.flatnonzero(d['seg'] == g)
        if len(idx):
            picks.append((g, idx[len(idx) // 2]))
    fig, axs = plt.subplots(1, len(picks), figsize=(4.2 * len(picks), 4.8), subplot_kw=dict(projection='polar'))
    for ax, (g, k) in zip(np.atleast_1d(axs), picks):
        m = d['meas'][k]
        az, el, st = sky_mask(backend, m.epoch.rx_enu)
        ax.scatter(np.deg2rad(az[st == 1]), 90 - el[st == 1], s=4, c=ORANGE, alpha=0.18, marker='s', linewidths=0)
        e = d['nmea'][k]
        for i in np.flatnonzero(m.epoch.el > 0):
            ax.scatter(np.deg2rad(m.epoch.az[i]), 90 - m.epoch.el[i], s=70, c=PATH_COLORS[int(m.path[i])],
                       edgecolors='white', linewidths=1.5, zorder=3)
            real = e.sats.get(str(m.epoch.prn[i]), [0, 0, np.nan])[2] if e else np.nan
            lab = '%s %s/%s' % (m.epoch.prn[i], '-' if not np.isfinite(m.cn0[i]) else '%d' % m.cn0[i],
                                '-' if not np.isfinite(real) else '%d' % real)
            ax.annotate(lab, (np.deg2rad(m.epoch.az[i]), 90 - m.epoch.el[i]), xytext=(5, 4),
                        textcoords='offset points', fontsize=6.5, color=INK)
        ax.set_theta_zero_location('N')
        ax.set_theta_direction(-1)
        ax.set_ylim(0, 90)
        ax.set_yticks([0, 30, 60, 90])
        ax.set_yticklabels(['90', '60', '30', '0'], fontsize=7)
        ax.set_title('%s t=%.0f s (%s)\nPRN C/N0 sim/real' % (seq, d['t'][k] - d['t'][0], g), fontsize=9)
    h = [plt.Line2D([], [], marker='o', ls='', color=PATH_COLORS[p], label=PATH_NAMES[p], ms=8) for p in range(5)]
    fig.legend(handles=h, loc='lower center', ncol=5)
    _save(fig, path)


def cdfs(path, data, arrays):
    segs = [g for g in ('open', 'trees', 'facade', 'transition', 'indoor')]
    fig, axs = plt.subplots(1, len(segs), figsize=(3.4 * len(segs), 3.4), sharey=True)
    for ax, g in zip(axs, segs):
        hs = np.concatenate([np.linalg.norm(arrays[s]['e_sim'], axis=1)[data[s]['seg'] == g] for s in data])
        hr = np.concatenate([np.linalg.norm(arrays[s]['e_real'], axis=1)[data[s]['seg'] == g] for s in data])
        hs = np.sort(hs[np.isfinite(hs)])
        hr = np.sort(hr)
        if len(hr):
            ax.plot(hr, np.arange(1, len(hr) + 1) / len(hr), color=ORANGE, label='real')
        if len(hs):
            n_all = np.sum([np.sum(data[s]['seg'] == g) for s in data])
            ax.plot(hs, np.arange(1, len(hs) + 1) / n_all, color=BLUE, label='sim (no fix counted as missing)')
        ax.set_xscale('log')
        ax.set_title(g)
        ax.set_xlabel('horizontal error [m]')
    axs[0].set_ylabel('CDF')
    axs[0].legend(loc='upper left', fontsize=7)
    _save(fig, path)


def cn0_figure(path, st):
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.4))
    both = np.isfinite(st['cn0_sim']) & np.isfinite(st['cn0_real'])
    for p in range(4):
        m = both & (st['path'] == p)
        ax[0].scatter(st['cn0_real'][m], st['cn0_sim'][m], s=4, alpha=0.3, color=PATH_COLORS[p], linewidths=0,
                      label=PATH_NAMES[p])
    ax[0].plot([0, 55], [0, 55], color=INK, lw=0.8)
    ax[0].set_xlabel('real C/N0 [dB-Hz]')
    ax[0].set_ylabel('simulated C/N0 [dB-Hz]')
    ax[0].legend(markerscale=3, fontsize=7, loc='upper left')
    segs = ['open', 'trees', 'facade', 'transition', 'indoor']
    data = [(st['cn0_sim'] - st['cn0_real'])[both & (st['seg'] == g)] for g in segs]
    b = ax[1].boxplot(data, patch_artist=True, showfliers=False)
    for patch, g in zip(b['boxes'], segs):
        patch.set_facecolor(SEG_COLORS[g])
        patch.set_alpha(0.7)
    for med in b['medians']:
        med.set_color(INK)
    ax[1].set_xticks(range(1, len(segs) + 1))
    ax[1].set_xticklabels(['%s\n(%d)' % (g, len(x)) for g, x in zip(segs, data)], fontsize=8)
    ax[1].axhline(0, color=MUTED, lw=0.8)
    ax[1].set_ylabel('sim - real C/N0 [dB] (tracked by both)')
    _save(fig, path)


def coverage(path, data, arrays):
    from .phase2 import CHI2_2D_1S, CHI2_2D_2S, nees
    segs = ['open', 'trees', 'facade', 'transition', 'indoor']
    vals = {k: [] for k in ('sim1', 'sim2', 'real1', 'real2', 'hon1')}
    for g in segs:
        ns = np.concatenate([nees(arrays[s]['e_sim'], arrays[s]['cov_sim'])[data[s]['seg'] == g] for s in data])
        nr = np.concatenate([nees(arrays[s]['e_real'], arrays[s]['cov_real'])[data[s]['seg'] == g] for s in data])
        nh = np.concatenate([nees(arrays[s]['e_sim'], arrays[s]['cov_h'])[data[s]['seg'] == g] for s in data])
        for key, x, q in (('sim1', ns, CHI2_2D_1S), ('sim2', ns, CHI2_2D_2S), ('real1', nr, CHI2_2D_1S),
                          ('real2', nr, CHI2_2D_2S), ('hon1', nh, CHI2_2D_1S)):
            x = x[np.isfinite(x)]
            vals[key].append(np.mean(x <= q) if len(x) else np.nan)
    x = np.arange(len(segs))
    fig, ax = plt.subplots(figsize=(9, 3.8))
    w = 0.18
    ax.bar(x - 1.5 * w, vals['real1'], w, color=ORANGE, label='real, within 1 sigma')
    ax.bar(x - 0.5 * w, vals['sim1'], w, color=BLUE, label='sim (reported), within 1 sigma')
    ax.bar(x + 0.5 * w, vals['real2'], w, color=ORANGE, alpha=0.5, label='real, within 2 sigma')
    ax.bar(x + 1.5 * w, vals['sim2'], w, color=BLUE, alpha=0.5, label='sim (reported), within 2 sigma')
    ax.plot(x, vals['hon1'], 'o', color=INK, label='sim honest covariance, within 1 sigma')
    ax.axhline(0.683, color=MUTED, lw=0.8, ls='--')
    ax.axhline(0.954, color=MUTED, lw=0.8, ls=':')
    ax.set_xticks(x)
    ax.set_xticklabels(segs)
    ax.set_ylabel('fraction of epochs (2D NEES)')
    ax.set_ylim(0, 1.05)
    ax.legend(fontsize=7, ncol=3, loc='lower left')
    _save(fig, path)


def topview(path, backend, scene, data, step=0.5):
    xs = np.arange(-75, 90, step)
    ys = np.arange(-60, 110, step)
    X, Y = np.meshgrid(xs, ys)
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, 60.0)]
    t, f = backend.first_opaque(o, np.tile([0, 0, -1.0], (X.size, 1)))
    h = np.where(np.isfinite(t), 60 - t, np.nan)
    mat = np.where(f >= 0, scene.materials[np.maximum(f, 0)], -1)
    h = np.where(mat == 4, np.nan, h)
    fol = backend.foliage(o, np.tile([0, 0, -1.0], (X.size, 1)), t)
    fig, ax = plt.subplots(figsize=(8, 8))
    im = ax.imshow(h.reshape(X.shape), origin='lower', extent=[xs[0], xs[-1], ys[0], ys[-1]], cmap='Blues', vmin=0,
                   vmax=20, interpolation='nearest')
    vg = np.where(fol > 0, 1.0, np.nan).reshape(X.shape)
    ax.imshow(vg, origin='lower', extent=[xs[0], xs[-1], ys[0], ys[-1]], cmap='Greens', vmin=0, vmax=1.6, alpha=0.6,
              interpolation='nearest')
    fig.colorbar(im, ax=ax, label='building height [m] (Catastro footprint + IGN MDSn)', shrink=0.8)
    for (s, d), c in zip(data.items(), (INK, MAGENTA, ORANGE)):
        ax.plot(*d['rx'][:, :2].T, color=c, lw=0.9, label=s)
    ax.legend(loc='upper left')
    ax.grid(False)
    ax.set_title('Scene v2 (green: tree crowns)')
    _save(fig, path)
