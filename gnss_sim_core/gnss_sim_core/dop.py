"""Dilution of precision from line-of-sight unit vectors."""
import numpy as np


def design_matrix(u_enu, systems=None, clock_per_system=True):
    """Rows [-e, -n, -u, clock columns]: one receiver clock, plus one inter-system bias per extra system when
    clock_per_system (what a multi-constellation SPP receiver estimates). Returns (G, list of systems)."""
    u = np.asarray(u_enu, float)
    n = len(u)
    if systems is None or not clock_per_system:
        return np.c_[-u, np.ones(n)], ['*']
    systems = np.asarray(systems)
    sysl = list(dict.fromkeys(systems.tolist()))
    clk = np.zeros((n, len(sysl)))
    for j, s in enumerate(sysl):
        clk[systems == s, j] = 1.0
    return np.c_[-u, clk], sysl


def dop(u_enu, systems=None, clock_per_system=True, weights=None):
    """dict(gdop, pdop, hdop, vdop, tdop, n); NaN when the geometry is singular."""
    u = np.asarray(u_enu, float)
    nan = dict(gdop=np.nan, pdop=np.nan, hdop=np.nan, vdop=np.nan, tdop=np.nan, n=len(u))
    if len(u) == 0:
        return nan
    G, sysl = design_matrix(u, systems, clock_per_system)
    if len(u) < G.shape[1]:
        return nan
    W = np.ones(len(u)) if weights is None else np.asarray(weights, float)
    N = G.T @ (G * W[:, None])
    if np.linalg.cond(N) > 1e12:
        return nan
    Q = np.linalg.inv(N)
    d = np.diag(Q)
    return dict(gdop=float(np.sqrt(d.sum())), pdop=float(np.sqrt(d[:3].sum())), hdop=float(np.sqrt(d[:2].sum())),
                vdop=float(np.sqrt(d[2])), tdop=float(np.sqrt(d[3])), n=len(u))
