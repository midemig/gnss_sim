"""RTK behaviour model (level A): no carrier phase is simulated; the solution state and its error follow a state
machine driven by the physics of the simulator (which satellites have a clean carrier, NLOS, slips) and by the
corrections (age, base distance, common satellites). Every number is a configurable parameter (receiver.rtk); the
ones marked CALIBRATED in docs/parameters.md come from the ZED-F9P recordings of 2026-12-22 (NTRIP from MAD1 at
17.9 km switched on and off, report_phase6.md), the others are ASSUMPTIONS.

States: 0 SPP (no usable corrections), 1 DGNSS (code differential), 2 RTK float, 3 RTK fixed.
- corrections usable while their age <= max_correction_age_s (u-blox CFG-NAVSPG-CONSTR_DGNSSTO, default 60 s);
  after an absence they are used corrections_startup_s after the first one arrives;
- DGNSS: the common errors (broadcast orbit/clock, atmosphere) are removed except a residual that grows with the
  base distance (atmosphere_decorrelation_km, orbit_decorrelation_km) plus the base's own noise; the receiver's
  navigation filter computes the fix (code multipath, NLOS and noise stay);
- float after time_to_float_s of DGNSS with >= min_sats_float clean carriers common with the base. Its error is the
  code (DGNSS) solution's error weighted by w(t) = w_end + (w_start - w_end) exp(-t / float_convergence_s) (the
  ambiguities absorb the code error slowly: multipath and NLOS keep the float metres off near buildings) plus a
  Gauss-Markov term of sigma_float_floor_m + ppm_float * baseline;
- fixed after a float time of time_to_fix_s * (1 + baseline / fix_time_baseline_km), log-normally spread by
  time_to_fix_spread per float episode, with >= min_sats_fix clean carriers, baseline <= max_fix_baseline_km and
  dgnss_mode allowing it; error sigma_fixed_m + ppm_fixed * baseline (u-blox ZED-F9P datasheet: 0.01 m + 1 ppm CEP);
- a fixed solution is kept while >= min_sats_fix_hold clean carriers remain and the corrections are younger than
  fixed_hold_s (the ZED-F9P keeps the fix until the corrections expire), its sigma growing by hold_sigma_rate_m_s per
  second of correction age; slips on more than slip_fraction of the clean satellites in one epoch drop it to float;
- wrong fix: each fix attempt with NLOS satellites carrying a clean carrier is wrong with probability
  1 - (1 - p_wrong_fix_per_nlos)^n_nlos; a wrong fix adds a constant offset of wrong_fix_offset_m in a random
  horizontal direction until the next drop to float;
- the error is a first-order Gauss-Markov process per axis (tau per state) with the state's sigma.
Leaving RTK for SPP/DGNSS, the receiver's output relaxes from the RTK position to the code solution with
release_tau_s (receiver_emulator.py).
"""
import numpy as np

SPP, DGNSS, FLOAT, FIXED = 0, 1, 2, 3
EPOCH_TOL = 0.05             # receiver epochs are not exactly 1 s apart in UTC (clock steering)
STATE_NAMES = {SPP: 'SPP', DGNSS: 'DGNSS', FLOAT: 'RTK float', FIXED: 'RTK fixed'}


class RtkModel:
    def __init__(self, cfg_rtk, seed=0):
        self.p = cfg_rtk
        self.rng = np.random.default_rng([int(seed), 99])
        self.state = SPP
        self.t_state = None          # time the current candidate condition started
        self.float_since = None
        self.corr_since = None       # arrival of the first correction of the current run of usable corrections
        self.ttf = None              # time to fix of the current float episode
        self.err = np.zeros(3)
        self.wrong = np.zeros(3)
        self.clean_prev = set()
        self.t_prev = None
        self.last_fix_time = None

    def sigma(self, state, baseline_km, t, corr_age_s=0.0):
        p = self.p
        if state == FIXED:
            h = p['sigma_fixed_m'] + p['ppm_fixed'] * 1e-6 * baseline_km * 1e3 + \
                p['hold_sigma_rate_m_s'] * max(0.0, corr_age_s or 0.0)
            return np.array([h, h, h * p['vertical_factor']])
        if state == FLOAT:
            h = p['sigma_float_floor_m'] + p['ppm_float'] * 1e-6 * baseline_km * 1e3
            return np.array([h, h, h * p['vertical_factor']])
        return None

    def code_weight(self, t):
        """weight of the code solution's error in the float solution, float_since seconds into the float."""
        p = self.p
        age = 0.0 if self.float_since is None else t - self.float_since
        return p['float_code_weight_end'] + (p['float_code_weight_start'] - p['float_code_weight_end']) * \
            np.exp(-age / p['float_convergence_s'])

    def time_to_fix(self, baseline_km):
        p = self.p
        s = p.get('time_to_fix_spread', 0.0)
        f = np.exp(self.rng.normal(0, s)) if s > 0 else 1.0
        return p['time_to_fix_s'] * (1 + baseline_km / p['fix_time_baseline_km']) * f

    def step(self, t, corr_age_s, baseline_km, clean_sats, nlos_clean, dgnss_mode=3, code_err=None):
        """corr_age_s: age of the latest corrections (None: never received); clean_sats: set of satellites with a
        clean carrier common with the base; nlos_clean: how many of them are NLOS; code_err: ENU error of the code
        (DGNSS) solution of this epoch (None: not part of the float error).
        -> (state, ENU error offset [m] or None for SPP/DGNSS, sigma ENU or None)"""
        p = self.p
        dt = 1.0 if self.t_prev is None else max(1e-3, t - self.t_prev)
        self.t_prev = t
        have = corr_age_s is not None and corr_age_s <= p['max_correction_age_s']
        if not have:
            self.corr_since = None
        elif self.corr_since is None:
            self.corr_since = t - corr_age_s          # arrival of the first correction of this run
        n = len(clean_sats)
        slips = len(self.clean_prev - clean_sats)
        slip_frac = slips / max(1, len(self.clean_prev))
        self.clean_prev = set(clean_sats)
        prev = self.state
        if not have:
            new = SPP
        elif prev == SPP and t - self.corr_since < p['corrections_startup_s'] - EPOCH_TOL:
            new = SPP
        else:
            fresh = corr_age_s <= p['fixed_hold_s']
            if prev == FIXED and fresh and n >= p['min_sats_fix_hold'] and slip_frac <= p['slip_fraction']:
                new = FIXED
            elif n >= p['min_sats_float'] and corr_age_s <= p['float_max_age_s']:
                new = FLOAT if prev in (FLOAT, FIXED) or self._waited(t, 'float', p['time_to_float_s']) else DGNSS
                if new == FLOAT and prev != FIXED and dgnss_mode == 3 and fresh and n >= p['min_sats_fix'] and \
                        baseline_km <= p['max_fix_baseline_km'] and slip_frac <= p['slip_fraction']:
                    if self.float_since is not None and self.ttf is not None and \
                            t - self.float_since >= self.ttf - EPOCH_TOL:
                        new = FIXED
                        pw = 1 - (1 - p['p_wrong_fix_per_nlos']) ** nlos_clean
                        if self.rng.random() < pw:
                            a = self.rng.uniform(0, 2 * np.pi)
                            self.wrong = p['wrong_fix_offset_m'] * np.array([np.cos(a), np.sin(a), 0.0])
                        else:
                            self.wrong = np.zeros(3)
            else:
                new = DGNSS
        if new != FLOAT and new != FIXED:
            self.float_since = None
            self.ttf = None
        elif self.float_since is None or (prev == FIXED and new == FLOAT):
            self.float_since = t
            self.ttf = self.time_to_fix(baseline_km)
        if new != FIXED:
            self.wrong = np.zeros(3)
        if new == DGNSS and prev != DGNSS:
            self.t_state = ('float', t)
        self.state = new
        sg = self.sigma(new, baseline_km, t, corr_age_s)
        if sg is None:
            self.err[:] = 0.0
            return new, None, None
        tau = p['tau_fixed_s'] if new == FIXED else p['tau_float_s']
        if prev != new:                      # a new state has its own error (a fix is not the float estimate)
            self.err = self.rng.normal(0, 1, 3) * sg
        else:
            a = np.exp(-dt / tau)
            self.err = a * self.err + np.sqrt(1 - a * a) * self.rng.normal(0, 1, 3) * sg
        out = self.err + self.wrong
        if new == FLOAT and code_err is not None and np.all(np.isfinite(code_err)):
            out = out + self.code_weight(t) * np.asarray(code_err, float)
        return new, out, sg

    def warm_start(self, t, baseline_km):
        """start in RTK fixed with corrections flowing (a recording that begins with the receiver already fixed)."""
        self.state = FIXED
        self.corr_since = self.float_since = t - 1000.0
        self.ttf = 0.0
        self.err = self.rng.normal(0, 1, 3) * self.sigma(FIXED, baseline_km, t)

    def _waited(self, t, key, seconds):
        if self.t_state is None or self.t_state[0] != key:
            self.t_state = (key, t)
        return t - self.t_state[1] >= seconds - EPOCH_TOL
