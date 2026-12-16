"""Receiver navigation filter (phase 3): what a commercial receiver does between the pseudoranges and the fix.

u-blox does not publish its filter; every element below is a documented ASSUMPTION exposed as a parameter
(receiver.navigation_filter in the configuration) until the exact receiver/firmware/driver configuration is known:

- code smoothing (Hatch-type, carrier aided): per satellite the code error (DLL lock point + thermal noise) is
  averaged over up to smoothing_time_s / dt epochs while the carrier stays locked (C/N0 >= carrier_lock_dbhz and the
  satellite tracked every epoch); a loss of lock restarts it. The assumed measurement variance drops to
  max(1/N, variance_floor) of the snapshot one (multipath is time correlated: it does not average out fully).
  The carrier itself is not simulated (no cycle slips, no code-carrier divergence).
- Doppler (range rate) measurements: (v_sat - v_rx).s for a direct path, v_sat.s - v_rx.u_arrival for an echo
  (NLOS Doppler follows the arrival direction), noise sigma_mps_at_45 * 10^(-(C/N0 - 45)/20).
- extended Kalman filter: position, velocity (white-acceleration model; horizontal / vertical acceleration of the
  chosen dynamic model), one clock bias per constellation + a common clock drift (random walks).
- measurement screening: innovation gate (|nu| / sqrt(S) > innovation_gate_sigma -> rejected), and the u-blox style
  minimum signal condition cno_thresh_num_svs satellites >= cno_thresh_dbhz before a fix is computed.
- initialisation from a snapshot WLS fix with >= init_min_svs satellites and horizontal sigma <= init_max_hsigma_m;
  re-initialisation when more than half of the measurements are rejected for reset_after_bad_epochs epochs;
- validity: the fix is flagged invalid when the horizontal 1-sigma exceeds pacc_mask_m (the filter keeps
  propagating through outages: "hold" behaviour of a receiver indoors).
Reported covariance (reported_covariance): 'filter' (the EKF position covariance: optimistic, the EKF takes the
time-correlated errors as white), 'snapshot' (the residual-based covariance of the same epoch's WLS) or 'max'
(the larger of both, by trace).
"""
from dataclasses import dataclass

import numpy as np

from .constants import C

LIGHT = C


@dataclass
class FilterOutput:
    ok: bool
    enu: np.ndarray
    vel_enu: np.ndarray
    cov_enu: np.ndarray
    error_enu: np.ndarray
    n_pr: int
    n_dop: int
    n_rejected: int
    initialised: bool


class ReceiverFilter:
    def __init__(self, sim):
        self.sim = sim
        self.p = sim.cfg['receiver']['navigation_filter']
        self.x = None
        self.P = None
        self.t = None
        self.sys_list = None
        self.bad_epochs = 0
        self.smooth = {}           # prn -> (n, smoothed code error)
        self.last_tracked = {}

    # ------------------------------------------------------------------ helpers
    def _dyn(self):
        dm = self.p['dynamic_models'][self.p['dynamic_model']]
        return dm['accel_h'], dm['accel_v']

    def _q(self, dt):
        ah, av = self._dyn()
        R = self.sim.frame.R                                   # rows: E, N, U in ECEF
        Sa = R.T @ np.diag([ah ** 2, ah ** 2, av ** 2]) @ R    # acceleration PSD in ECEF
        n = len(self.x)
        Q = np.zeros((n, n))
        Q[:3, :3] = Sa * dt ** 3 / 3
        Q[:3, 3:6] = Q[3:6, :3] = Sa * dt ** 2 / 2
        Q[3:6, 3:6] = Sa * dt
        k = len(self.sys_list)
        cb, cd = self.p['clock']['bias_psd'], self.p['clock']['drift_psd']
        for j in range(k):
            Q[6 + j, 6 + j] = cb * dt + cd * dt ** 3 / 3
            Q[6 + j, 6 + k] = Q[6 + k, 6 + j] = cd * dt ** 2 / 2
        Q[6 + k, 6 + k] = cd * dt
        return Q

    def _predict(self, dt):
        n = len(self.x)
        F = np.eye(n)
        F[:3, 3:6] = np.eye(3) * dt
        k = len(self.sys_list)
        for j in range(k):
            F[6 + j, 6 + k] = dt
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self._q(dt)

    def _init(self, m, sat):
        s = m.solution
        if not s.ok or s.n_used < self.p['init_min_svs']:
            return False
        if not np.sqrt(s.cov_reported[0, 0] + s.cov_reported[1, 1]) <= self.p['init_max_hsigma_m']:
            return False
        self.sys_list = list(dict.fromkeys(self.sim.cfg['constellations']))
        k = len(self.sys_list)
        x0 = self.sim.frame.enu2ecef(s.enu)
        self.x = np.r_[x0, np.zeros(3), [s.clocks.get(sy, 0.0) for sy in self.sys_list], 0.0]
        P = np.zeros((6 + k + 1, 6 + k + 1))
        R = self.sim.frame.R
        P[:3, :3] = R.T @ s.cov_reported @ R if np.all(np.isfinite(s.cov_reported)) else np.eye(3) * 100
        P[3:6, 3:6] = np.eye(3) * self.p['init_velocity_sigma_mps'] ** 2
        for j in range(k):
            P[6 + j, 6 + j] = 1e4
        P[6 + k, 6 + k] = 1e2
        self.P = P
        return True

    # ------------------------------------------------------------------ one epoch
    def step(self, t_unix, rx_enu, vel_enu=(0.0, 0.0, 0.0), ground_z=None, corrections=None, measurement=None):
        """simulate the raw measurement at the true position/velocity and run the receiver filter on it.
        corrections (DGNSS): dict(atm_scale, sisre_scale, extra_sigma_m) applied to the common errors.
        -> (Measurement, FilterOutput)"""
        sim = self.sim
        m = measurement if measurement is not None else sim.measure(t_unix, rx_enu, ground_z=ground_z)
        ep = m.epoch
        rx_true = np.asarray(rx_enu, float)
        sat, _ = sim.sky(ep.t_gps)
        ok = np.all(np.isfinite(sat), axis=1)
        sat = sat[ok]
        dt = 1.0 if self.t is None else max(1e-3, t_unix - self.t)
        # ---- code smoothing per satellite
        sp = self.p['code_smoothing']
        nmax = max(1, int(round(sp['time_s'] / dt))) if sp['enabled'] else 1
        code_s = np.zeros(len(ep.prn))
        var_factor = np.ones(len(ep.prn))
        for i, prn in enumerate(ep.prn):
            e = (np.nan_to_num(m.code_error_m[i]) + np.nan_to_num(m.noise_m[i]))
            locked = m.tracked[i] and np.nan_to_num(m.cn0[i]) >= sp['carrier_lock_dbhz']
            if locked and prn in self.smooth and self.last_tracked.get(prn) == self.t:
                n, es = self.smooth[prn]
                n = min(n + 1, nmax)
                es = es + (e - es) / n
            else:
                n, es = 1, e
            if m.tracked[i]:
                self.smooth[prn] = (n, es)
                self.last_tracked[prn] = t_unix
            code_s[i] = es
            var_factor[i] = max(1.0 / n, sp['variance_floor']) if sp['enabled'] else 1.0
        rx_ecef = sim.frame.enu2ecef(rx_true)
        if corrections:
            crng = np.random.default_rng([int(sim.cfg['seed']), int(round(ep.t_gps * 1000)) % (2 ** 32), 11])
            common = m.atmosphere_m * corrections['atm_scale'] + m.sisre_m * corrections['sisre_scale'] + \
                crng.normal(0, corrections['extra_sigma_m'], len(code_s))
        else:
            common = m.atmosphere_m + m.sisre_m
        rho = np.linalg.norm(sat - rx_ecef, axis=1) + code_s + common
        # ---- Doppler
        dp = self.p['doppler']
        v_rx = sim.frame.R.T @ np.asarray(vel_enu, float)
        sat2, _ = sim.eph.at_reception(ep.t_gps + 0.5, sim.frame.origin_ecef, list(sim.prns))
        sat1, _ = sim.eph.at_reception(ep.t_gps - 0.5, sim.frame.origin_ecef, list(sim.prns))
        v_sat = (sat2 - sat1)[ok]
        los = sat - rx_ecef
        s_hat = los / np.linalg.norm(los, axis=1)[:, None]
        arr = sim.frame.R.T @ m.arrival.T if m.arrival is not None else s_hat.T
        u_arr = arr.T
        rng = np.random.default_rng([int(sim.cfg['seed']), int(round(ep.t_gps * 1000)) % (2 ** 32), 7])
        sig_d = dp['sigma_mps_at_45'] * 10 ** (-(np.nan_to_num(m.cn0, nan=0.0) - 45) / 20)
        rr = np.einsum('ij,ij->i', v_sat, s_hat) - u_arr @ v_rx + rng.normal(0, 1, len(sig_d)) * sig_d
        # ---- u-blox style minimum signal condition
        thr_ok = np.sum(np.nan_to_num(m.cn0) >= self.p['cno_thresh_dbhz']) >= self.p['cno_thresh_num_svs']
        used = m.used.copy() if thr_ok else np.zeros_like(m.used)
        # ---- filter
        if self.x is None:
            if not self._init(m, sat):
                self.t = t_unix
                nan3 = np.full(3, np.nan)
                return m, FilterOutput(False, nan3, nan3, np.full((3, 3), np.nan), nan3, 0, 0, 0, False)
        else:
            self._predict(dt)
        self.t = t_unix
        from .receiver import weights
        idx = np.flatnonzero(used)
        k = len(self.sys_list)
        n_rej = 0
        n_pr = n_dop = 0
        if len(idx):
            s2 = weights(sim.cfg['receiver'], ep.el[idx], m.cn0[idx], m.sigma_m[idx]) * var_factor[idx]
            for j, i in enumerate(idx):                     # sequential scalar updates with gating
                sysi = ep.prn[i][0]
                if sysi not in self.sys_list:
                    continue
                d = sat[i] - self.x[:3]
                r = np.linalg.norm(d)
                H = np.zeros(len(self.x))
                H[:3] = -d / r
                H[6 + self.sys_list.index(sysi)] = 1.0
                nu = rho[i] - (r + self.x[6 + self.sys_list.index(sysi)])
                n_rej += not self._update(H, nu, s2[j])
                n_pr += 1
            if dp['enabled']:
                for i in idx:
                    d = sat[i] - self.x[:3]
                    u = d / np.linalg.norm(d)
                    H = np.zeros(len(self.x))
                    H[3:6] = -u
                    H[6 + k] = 1.0
                    nu = rr[i] - (v_sat[i] @ u - u @ self.x[3:6] + self.x[6 + k])
                    n_rej += not self._update(H, nu, sig_d[i] ** 2)
                    n_dop += 1
        # persistent rejection of most measurements: the state is wrong -> re-initialise from the snapshot fix
        if n_pr + n_dop >= 4 and n_rej > 0.5 * (n_pr + n_dop):
            self.bad_epochs += 1
        else:
            self.bad_epochs = 0
        if self.bad_epochs >= self.p['reset_after_bad_epochs'] > 0:
            self.x = None
            self.bad_epochs = 0
            if not self._init(m, sat):
                nan3 = np.full(3, np.nan)
                return m, FilterOutput(False, nan3, nan3, np.full((3, 3), np.nan), nan3, n_pr, n_dop, n_rej, False)
        R = sim.frame.R
        enu = sim.frame.ecef2enu(self.x[:3])
        Pe = R @ self.P[:3, :3] @ R.T
        rep = self.p['reported_covariance']
        if rep != 'filter' and m.solution.ok and np.all(np.isfinite(m.solution.cov_reported)):
            Ps = m.solution.cov_reported
            Pe = Ps if rep == 'snapshot' else np.where(np.trace(Ps) > np.trace(Pe), Ps, Pe)
        hsig = np.sqrt(Pe[0, 0] + Pe[1, 1])
        valid = hsig <= self.p['pacc_mask_m']
        return m, FilterOutput(bool(valid), enu, R @ self.x[3:6], Pe, enu - rx_true, n_pr, n_dop, n_rej, True)

    def _update(self, H, nu, r):
        S = H @ self.P @ H + r
        if self.p['innovation_gate_sigma'] > 0 and abs(nu) > self.p['innovation_gate_sigma'] * np.sqrt(S):
            return False
        K = self.P @ H / S
        self.x = self.x + K * nu
        IKH = np.eye(len(self.x)) - np.outer(K, H)
        self.P = IKH @ self.P @ IKH.T + np.outer(K, K) * r      # Joseph form
        return True
