"""Phase 2 receiver model: signal paths -> C/N0, tracking, code errors -> pseudoranges -> WLS fix + covariance.

Per satellite (reference: the unobstructed direct signal, whose C/N0 is cn0_nominal(el) and already contains the
RHCP antenna gain at the satellite elevation):
  direct path   amplitude 10^(-L/20), L = foliage (dB/m x length) + penetration (sum over the opaque surfaces
                crossed, materials.MaterialTable.penetration_db); delay 0
  reflections   amplitude^2 = (|G_co|^2 g_R(e_a) + |G_x|^2 g_L(e_a)) / g_R(el) * 10^(-foliage/10), with e_a the
                elevation the echo arrives from, g_R the RHCP antenna gain pattern, g_L = g_R - LHCP rejection;
                delay = excess path; carrier phase -2 pi Delta / lambda + arg(dominant Gamma)
  tracking      dll.track on the composite correlation (spacing, BPSK or BOC(1,1)) -> code error tau [m] and the
                composite amplitude |S|; C/N0 = cn0_nominal(el) + 20 log10 |S|; lost below tracking_threshold
  pseudorange   true range + clock + tau + thermal noise (DLL formula at that C/N0) + residual iono/tropo (fraction of
                the modelled delay) + broadcast orbit/clock error (one Gaussian draw per satellite and run)
Position: iterative weighted least squares (position + one clock per constellation) from the frame origin, weights
from elevation or C/N0. Reported covariance: 'residuals' (a-posteriori variance factor x (G'WG)^-1, as a receiver
does), 'uere' (UERE^2 (G'G)^-1) or 'honest' (the covariance of the WLS with the true per-satellite error budget).
"""
from dataclasses import dataclass, field

import numpy as np

from . import dll
from .constants import C, CHIP_RATE_B1I, CHIP_RATE_CA, CHIP_RATE_GLO
from .dop import design_matrix
from .visibility import ATTENUATED, BLOCKED, LOS

CHIP_RATE = {'G': CHIP_RATE_CA, 'E': CHIP_RATE_CA, 'J': CHIP_RATE_CA, 'R': CHIP_RATE_GLO, 'C': CHIP_RATE_B1I}
PATH_NAMES = {0: 'LOS', 1: 'LOS+multipath', 2: 'NLOS', 3: 'penetrated', 4: 'lost'}


@dataclass
class Solution:
    ok: bool
    enu: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    error_enu: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))
    cov_reported: np.ndarray = field(default_factory=lambda: np.full((3, 3), np.nan))
    cov_honest: np.ndarray = field(default_factory=lambda: np.full((3, 3), np.nan))
    clocks: dict = field(default_factory=dict)
    n_used: int = 0
    variance_factor: float = np.nan
    iterations: int = 0


def antenna_gain(cfg_ant, el_deg):
    tab = cfg_ant['rhcp_gain_db']
    return np.interp(el_deg, tab['elevation_deg'], tab['gain_db'])


def path_amplitudes(mt, ant, el_sat, refl, lam):
    """(amplitudes, excess delays [m], phases) of the reflections of one satellite."""
    if len(refl['excess']) == 0:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    ea = np.degrees(np.arcsin(np.clip(refl['arrival'][:, 2], -1, 1)))
    gr = 10 ** ((antenna_gain(ant, ea) - antenna_gain(ant, el_sat)) / 10)
    gl = gr * 10 ** (-ant['lhcp_rejection_db'] / 10)
    amps, phs = [], []
    for m, ci, f, g1, g2 in zip(refl['material'], refl['cos_inc'], refl['foliage_m'], gr, gl):
        co, cx = mt.reflection(m, ci)
        co, cx = complex(np.asarray(co)), complex(np.asarray(cx))
        p = abs(co) ** 2 * g1 + abs(cx) ** 2 * g2
        p *= 10 ** (-mt.foliage_db_per_m() * f / 10)
        amps.append(np.sqrt(p))
        phs.append(np.angle(co if abs(co) ** 2 * g1 >= abs(cx) ** 2 * g2 else cx))
    ex = np.asarray(refl['excess'], float)
    return np.array(amps), ex, np.array(phs) - 2 * np.pi * ex / lam


def thermal_sigma_m(rcfg, cn0, sys):
    d = rcfg['dll']
    chips = dll.thermal_sigma_chips(cn0, d['spacing_chips'], d['bl_hz'], d['t_int_s'])
    return chips * C / CHIP_RATE[sys]


def weights(rcfg, el, cn0, sigma_thermal):
    w = rcfg['weighting']
    if w['model'] == 'elevation':
        s2 = w['a_m'] ** 2 + w['b_m'] ** 2 / np.sin(np.deg2rad(np.maximum(el, 1.0))) ** 2
    elif w['model'] == 'cn0':
        s2 = w['cn0_sigma0_m'] ** 2 * 10 ** (-(np.asarray(cn0) - w['cn0_ref_dbhz']) / 10)
    elif w['model'] == 'equal':
        s2 = np.full(len(el), w['a_m'] ** 2)
    else:
        raise ValueError(w['model'])
    return s2


def wls(sat_ecef, rho, systems, sigma2, x0, clock_per_system=True, max_iter=15):
    """Gauss-Newton on rho_i = |s_i - x| + b_sys(i). -> (x, clocks, residuals, G (ECEF), W, iterations)."""
    x = np.asarray(x0, float).copy()
    sysl = list(dict.fromkeys(systems)) if clock_per_system else ['*']
    b = np.zeros(len(sysl))
    W = 1.0 / np.asarray(sigma2, float)
    for it in range(max_iter):
        d = sat_ecef - x
        r = np.linalg.norm(d, axis=1)
        u = d / r[:, None]
        G, _ = design_matrix(u, systems if clock_per_system else None, clock_per_system)
        clk = G[:, 3:] @ b
        v = rho - (r + clk)
        N = G.T @ (G * W[:, None])
        dx = np.linalg.solve(N, G.T @ (W * v))
        x += dx[:3]
        b += dx[3:]
        if np.linalg.norm(dx[:3]) < 1e-4:
            break
    d = sat_ecef - x
    r = np.linalg.norm(d, axis=1)
    G, _ = design_matrix(d / r[:, None], systems if clock_per_system else None, clock_per_system)
    v = rho - (r + G[:, 3:] @ b)
    return x, dict(zip(sysl, b)), v, G, W, it + 1
