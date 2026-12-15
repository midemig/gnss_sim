"""Figures (matplotlib, PNG). Colours: the validated categorical order of the dataviz reference palette
(blue, orange, aqua, yellow, magenta); state colours LOS / attenuated / blocked = slots 1, 3, 2."""
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from gnss_sim_core.frames import unit_from_az_el  # noqa: E402
from gnss_sim_core.scene import GROUND, MATERIAL_NAMES, VEGETATION  # noqa: E402
from gnss_sim_core.visibility import ATTENUATED, BLOCKED, LOS, classify  # noqa: E402

BLUE, ORANGE, AQUA, YELLOW, MAGENTA = '#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4'
INK, MUTED, GRID = '#0b0b0b', '#52514e', '#e4e3df'
STATE_COLORS = {LOS: BLUE, ATTENUATED: AQUA, BLOCKED: ORANGE}
STATE_NAMES = {LOS: 'LOS', ATTENUATED: 'attenuated (foliage)', BLOCKED: 'blocked'}
SEG_COLORS = {'indoor': '#52514e', 'transition': YELLOW, 'trees': AQUA, 'facade': ORANGE, 'open': BLUE}

plt.rcParams.update({'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED, 'ytick.color': MUTED,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.spines.top': False,
                     'axes.spines.right': False, 'font.size': 9, 'lines.linewidth': 1.5, 'legend.frameon': False})


def _save(fig, path):
    fig.savefig(path, dpi=130, bbox_inches='tight')
    plt.close(fig)


def sky_mask(backend, rx, az_step=2.0, el_step=1.0):
    """obstruction mask from rx: state per (el, az) cell."""
    az, el = np.meshgrid(np.arange(0, 360, az_step) + az_step / 2, np.arange(0, 90, el_step) + el_step / 2)
    u = unit_from_az_el(az.ravel(), el.ravel())
    st, _, _, _ = classify(backend, np.repeat(rx[None], len(u), 0), u, el.ravel(), -1.0)
    return az, el, st.reshape(az.shape)


def skyplot(ax, backend, rx, res, cn0_real=None, title=''):
    az, el, st = sky_mask(backend, rx)
    th = np.deg2rad(az)
    r = 90 - el
    for s, c in ((BLOCKED, ORANGE), (ATTENUATED, AQUA)):
        m = st == s
        ax.scatter(th[m], r[m], s=4, c=c, alpha=0.25, linewidths=0, marker='s')
    for i in np.flatnonzero(res.el > 0):
        c = STATE_COLORS.get(int(res.state[i]), MUTED)
        ax.scatter(np.deg2rad(res.az[i]), 90 - res.el[i], s=70, c=c, edgecolors='white', linewidths=1.5, zorder=3)
        lab = str(res.prn[i])
        if cn0_real is not None and lab in cn0_real and np.isfinite(cn0_real[lab]):
            lab += ' %d' % cn0_real[lab]
        ax.annotate(lab, (np.deg2rad(res.az[i]), 90 - res.el[i]), xytext=(5, 4), textcoords='offset points',
                    fontsize=7, color=INK)
    ax.set_theta_zero_location('N')
    ax.set_theta_direction(-1)
    ax.set_ylim(0, 90)
    ax.set_yticks([0, 30, 60, 90])
    ax.set_yticklabels(['90', '60', '30', '0'], fontsize=7)
    ax.set_title(title, fontsize=9)


def state_legend(fig):
    h = [plt.Line2D([], [], marker='o', ls='', color=STATE_COLORS[s], label=STATE_NAMES[s], ms=8)
         for s in (LOS, ATTENUATED, BLOCKED)]
    fig.legend(handles=h, loc='lower center', ncol=3)


def phase1_figures(out, data, pairs, series, sim, backend, scene, metrics):
    fd = os.path.join(out, 'figures')
    os.makedirs(fd, exist_ok=True)
    for s, d in data.items():
        timeseries(os.path.join(fd, 'timeseries_%s.png' % s), s, d, series[(s, 'nominal')])
        skyplots(os.path.join(fd, 'skyplots_%s.png' % s), s, d, backend)
    cn0_figure(os.path.join(fd, 'cn0_by_state.png'), np.concatenate(list(pairs.values())))
    cdf_figure(os.path.join(fd, 'real_error_cdf.png'), data, series)
    confusion_figure(os.path.join(fd, 'confusion.png'), np.array(metrics['confusion_el10_all']))
    d0 = data[list(data)[0]]
    t_mid = float(d0['t'][len(d0['t']) // 2])
    grid_figure(os.path.join(fd, 'grid_map.png'), sim, backend, scene, data, t_mid)
    topview(os.path.join(fd, 'scene_topview.png'), backend, scene, data)
    animation(os.path.join(fd, 'animation_%s.gif' % list(data)[0]), d0, backend, scene)


def _seg_band(ax, t, seg):
    t = t - t[0]
    for g, c in SEG_COLORS.items():
        m = seg == g
        if m.any():
            ax.fill_between(t, 0, 1, where=m, color=c, alpha=0.8, step='mid', transform=ax.get_xaxis_transform(),
                            label=g, linewidth=0)
    ax.set_yticks([])
    ax.legend(ncol=5, loc='upper center', bbox_to_anchor=(0.5, 1.6))


def timeseries(path, seq, d, ser):
    t = d['t'] - d['t'][0]
    fig, ax = plt.subplots(4, 1, figsize=(10, 8), sharex=True, gridspec_kw=dict(height_ratios=[0.25, 1, 1, 1]))
    _seg_band(ax[0], d['t'], d['seg'])
    ax[0].set_title('%s: environment (from the model at the GT antenna position)' % seq, pad=28)
    ax[1].plot(t, ser['sim_use'], color=BLUE, label='sim: LOS + foliage, el >= 10')
    ax[1].plot(t, ser['real_used'], color=ORANGE, label='real: used (GSA)')
    ax[1].plot(t, ser['real_tracked10'], color=ORANGE, ls=':', label='real: tracked, el >= 10 (GSV)')
    ax[1].set_ylabel('satellites')
    ax[1].legend(ncol=3, loc='lower right')
    ax[2].plot(t, ser['sim_hdop'], color=BLUE, label='sim HDOP')
    ax[2].plot(t, ser['real_hdop'], color=ORANGE, label='real HDOP (GSA)')
    ax[2].set_ylabel('HDOP')
    ax[2].set_ylim(0, 5)
    ax[2].legend(loc='upper right')
    ax[3].plot(t, ser['herr'], color=ORANGE, label='real horizontal error vs GT')
    ax[3].plot(t, ser['hacc'], color=MUTED, ls='--', label='receiver hAcc')
    ax[3].set_ylabel('m')
    ax[3].set_xlabel('time [s]')
    ax[3].legend(loc='upper right')
    _save(fig, path)


def skyplots(path, seq, d, backend):
    picks = []
    for g in ('indoor', 'transition', 'facade', 'trees', 'open'):
        idx = np.flatnonzero(d['seg'] == g)
        if len(idx):
            picks.append((g, idx[len(idx) // 2]))
    fig, axs = plt.subplots(1, len(picks), figsize=(4.2 * len(picks), 4.6), subplot_kw=dict(projection='polar'))
    axs = np.atleast_1d(axs)
    for ax, (g, k) in zip(axs, picks):
        e = d['nmea'][k]
        cn = {p: v[2] for p, v in e.sats.items()} if e else None
        skyplot(ax, backend, d['rx'][k], d['sim'][k], cn, '%s  t=%.0f s  (%s)\nlabels: PRN real C/N0' %
                (seq, d['t'][k] - d['t'][0], g))
    state_legend(fig)
    _save(fig, path)


def cn0_figure(path, sp):
    m = sp[(sp['el'] >= 10) & sp['tracked']]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    groups, labels, colors = [], [], []
    for s in (LOS, ATTENUATED, BLOCKED):
        for g in ('open', 'facade', 'trees', 'transition', 'indoor'):
            q = m[(m['state'] == s) & (m['seg'] == g)]
            if len(q) >= 20:
                groups.append(q['cn0'] - q['cn0_nom'])
                labels.append('%s / %s (%d)' % ({LOS: 'LOS', ATTENUATED: 'foliage', BLOCKED: 'blocked'}[s], g, len(q)))
                colors.append(STATE_COLORS[s])
    b = ax[0].boxplot(groups, patch_artist=True, showfliers=False, widths=0.6)
    for p, c in zip(b['boxes'], colors):
        p.set_facecolor(c)
        p.set_alpha(0.7)
    for med in b['medians']:
        med.set_color(INK)
    ax[0].set_xticks(range(1, len(labels) + 1))
    ax[0].set_xticklabels(labels, fontsize=7, rotation=50, ha='right')
    ax[0].axhline(0, color=MUTED, lw=0.8)
    ax[0].set_ylabel('real C/N0 - nominal(el) [dB]')
    ax[0].set_title('Real C/N0 by predicted state and environment (tracked, el >= 10 deg)')
    for s in (BLOCKED, ATTENUATED, LOS):
        q = m[m['state'] == s]
        ax[1].scatter(q['el'], q['cn0'], s=4, alpha=0.25, color=STATE_COLORS[s], label=STATE_NAMES[s], linewidths=0)
    e = np.linspace(10, 90, 50)
    nom = np.interp(e, *_nom_curve(sp))
    ax[1].plot(e, nom, color=INK, lw=2, label='nominal C/N0 (config)')
    ax[1].set_xlabel('elevation [deg]')
    ax[1].set_ylabel('real C/N0 [dB-Hz]')
    ax[1].legend(markerscale=3, loc='lower left', bbox_to_anchor=(0.0, 0.0), fontsize=7, frameon=True)
    _save(fig, path)


def _nom_curve(sp):
    o = np.argsort(sp['el'])
    return sp['el'][o], sp['cn0_nom'][o]


def cdf_figure(path, data, series):
    fig, ax = plt.subplots(figsize=(6.5, 4))
    allh = {g: [] for g in SEG_COLORS}
    for s, d in data.items():
        h = series[(s, 'nominal')]['herr']
        for g in SEG_COLORS:
            allh[g].append(h[d['seg'] == g])
    for g, c in SEG_COLORS.items():
        h = np.sort(np.concatenate(allh[g]))
        if len(h):
            ax.plot(h, np.arange(1, len(h) + 1) / len(h), color=c, label='%s (n=%d)' % (g, len(h)))
    ax.set_xscale('log')
    ax.set_xlabel('real horizontal error vs GT [m] (nominal georeference)')
    ax.set_ylabel('CDF')
    ax.legend()
    _save(fig, path)


def confusion_figure(path, C):
    fig, ax = plt.subplots(figsize=(5.5, 3.6))
    R = C / np.maximum(C.sum(1, keepdims=True), 1)
    ax.imshow(R, cmap='Blues', vmin=0, vmax=1)
    for i in range(3):
        for j in range(3):
            ax.text(j, i, '%d\n%.0f %%' % (C[i, j], 100 * R[i, j]), ha='center', va='center',
                    color='white' if R[i, j] > 0.6 else INK, fontsize=8)
    ax.set_xticks(range(3))
    ax.set_xticklabels(['used', 'tracked,\nnot used', 'not tracked'])
    ax.set_yticks(range(3))
    ax.set_yticklabels(['LOS', 'attenuated', 'blocked'])
    ax.set_xlabel('observed (NMEA GSA/GSV)')
    ax.set_ylabel('predicted (model)')
    ax.grid(False)
    ax.set_title('Satellite-epochs, el >= 10 deg, gi1+gi2+gb1')
    _save(fig, path)


def _ground_fn(backend):
    def f(X, Y):
        o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, 2.0)]
        t, _ = backend.first_opaque(o, np.tile([0, 0, -1.0], (X.size, 1)))
        return (2.0 - np.where(np.isfinite(t), t, 2.0)).reshape(X.shape) + 0.383
    return f


def grid_figure(path, sim, backend, scene, data, t_unix, step=1.5):
    xs = np.arange(-70, 85, step)
    ys = np.arange(-45, 100, step)
    nv, hd = sim.grid(t_unix, xs, ys, _ground_fn(backend))
    import time
    fig, ax = plt.subplots(1, 2, figsize=(13, 5.5))
    ext = [xs[0], xs[-1], ys[0], ys[-1]]
    a = ax[0].imshow(nv, origin='lower', extent=ext, cmap='Blues', vmin=0)
    fig.colorbar(a, ax=ax[0], label='usable satellites (LOS + foliage, el >= 10 deg)')
    b = ax[1].imshow(np.clip(hd, 0, 5), origin='lower', extent=ext, cmap='Oranges', vmin=0.5, vmax=5)
    fig.colorbar(b, ax=ax[1], label='HDOP (clipped at 5; blank: < 4 satellites)')
    for x in ax:
        for s, d in data.items():
            x.plot(*d['rx'][:, :2].T, color=INK, lw=0.6)
        x.set_xlabel('x world (east) [m]')
        x.set_ylabel('y world (north) [m]')
        x.grid(False)
    ax[0].set_title('Usable satellites, GPS+GLONASS, %s UTC' %
                    time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(t_unix)))
    ax[1].set_title('HDOP')
    _save(fig, path)


def topview(path, backend, scene, data, step=0.4):
    xs = np.arange(-75, 90, step)
    ys = np.arange(-50, 110, step)
    X, Y = np.meshgrid(xs, ys)
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, 60.0)]
    d = np.tile([0, 0, -1.0], (X.size, 1))
    t, f = backend.first_opaque(o, d)
    mat = np.where(f >= 0, scene.materials[np.maximum(f, 0)], -1)
    fol = backend.foliage(o, d, t)
    mat = np.where(fol > 0, VEGETATION, mat)
    h = np.where(np.isfinite(t), 60 - t, np.nan)
    from matplotlib.colors import ListedColormap
    cols = ['#ffffff', '#b8ab98', '#5fa8d3', '#52514e', AQUA, '#ecebe4']
    fig, ax = plt.subplots(1, 2, figsize=(14, 6.5))
    ax[0].imshow((mat + 1).reshape(X.shape), origin='lower', extent=[xs[0], xs[-1], ys[0], ys[-1]],
                 cmap=ListedColormap(cols), vmin=-0.5, vmax=5.5, interpolation='nearest')
    hh = np.where(mat == GROUND, np.nan, h).reshape(X.shape)
    im = ax[1].imshow(hh, origin='lower', extent=[xs[0], xs[-1], ys[0], ys[-1]], cmap='Blues', vmin=0, vmax=14,
                      interpolation='nearest')
    fig.colorbar(im, ax=ax[1], label='height of the top surface [m] (blank: ground)')
    for x in ax:
        for (s, dd), c in zip(data.items(), (INK, MAGENTA, ORANGE)):
            x.plot(*dd['rx'][:, :2].T, color=c, lw=0.9, label=s)
        x.grid(False)
        x.set_xlabel('x world [m]')
    h = [plt.Rectangle((0, 0), 1, 1, color=cols[m + 1], label=MATERIAL_NAMES[m]) for m in range(5)]
    ax[0].legend(handles=h + ax[0].get_lines(), loc='upper left', fontsize=7)
    ax[0].set_title('Top material (vegetation = crown proxies)')
    ax[1].set_title('Top surface height')
    _save(fig, path)


def animation(path, d, backend, scene, every=4):
    from matplotlib.animation import FuncAnimation, PillowWriter
    fig = plt.figure(figsize=(10, 4.8))
    a0 = fig.add_subplot(1, 2, 1)
    a1 = fig.add_subplot(1, 2, 2, projection='polar')
    frames = list(range(0, len(d['t']), every))
    a0.plot(*d['rx'][:, :2].T, color=MUTED, lw=0.8)

    def draw(k):
        for ln in a0.lines[1:]:
            ln.remove()
        a0.plot(*d['rx'][k, :2], 'o', color=ORANGE, ms=8)
        a0.set_title('%s t=%.0f s  segment: %s  sim usable %d, real used %d' %
                     (d['seq'], d['t'][k] - d['t'][0], d['seg'][k], d['sim'][k].n_usable,
                      len(d['nmea'][k].used) if d['nmea'][k] else -1), fontsize=8)
        a1.clear()
        e = d['nmea'][k]
        skyplot(a1, backend, d['rx'][k], d['sim'][k], {p: v[2] for p, v in e.sats.items()} if e else None)
        return []

    a0.set_aspect('equal')
    an = FuncAnimation(fig, draw, frames=frames, blit=False)
    an.save(path, writer=PillowWriter(fps=4))
    plt.close(fig)
