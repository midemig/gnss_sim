"""Code tracking (DLL) under multipath, solved numerically.

Correlation functions (infinite front-end bandwidth, long random code: the normalised autocorrelation is the
autocorrelation of the chip waveform):
  BPSK(1) (GPS C/A, GLONASS, BeiDou B1I): R(tau) = 1 - |tau| for |tau| < 1 chip
  BOC(1,1) (Galileo E1 OS, data/pilot approximated by BOC(1,1)): computed from the chip waveform sign(sin(pi t/Tc*2))
    -> 1 - 3|tau| (|tau| <= 1/2), |tau| - 1 (1/2 <= |tau| <= 1)
Composite signal at the correlator: S(tau) = sum_k a_k R(tau - Delta_k) exp(j phi_k), with a_k the amplitude of path k
relative to the reference (direct, unobstructed) signal, Delta_k its delay in chips and phi_k = -2 pi Delta_k[m] / lambda
its carrier phase.
Discriminator: non-coherent early-minus-late power D(tau) = |S(tau - d/2)|^2 - |S(tau + d/2)|^2 (d: early-late
spacing in chips). The DLL settles at a zero of D crossing from - to + (the stable point of the loop) on the strongest
correlation peak; the code tracking error is that tau (chips).
Thermal noise: sigma_tau^2 = B_L d / (2 C/N0) (1 + 2 / ((2 - d) T C/N0)) chips^2 (NC EMLP, infinite bandwidth;
Betz & Kolodziejski 2000, Kaplan & Hegarty eq. 8.40).
"""
import numpy as np


def r_bpsk(tau):
    t = np.abs(np.asarray(tau, float))
    return np.maximum(0.0, 1.0 - t)


def r_boc11(tau):
    t = np.abs(np.asarray(tau, float))
    return np.where(t <= 0.5, 1 - 3 * t, np.where(t <= 1.0, t - 1, 0.0))


def r_numeric(chip_waveform, n=2000):
    """normalised autocorrelation of a chip waveform p(t), t in [0, 1) chips, of a long random code; returns a
    function of tau (chips). Used to check the closed forms above."""
    t = (np.arange(n) + 0.5) / n
    p = chip_waveform(t)
    e = np.sum(p * p)
    ac = np.correlate(p, p, mode='full') / e
    lags = np.arange(-(n - 1), n) / n

    def f(tau):
        return np.interp(np.asarray(tau, float), lags, ac, left=0.0, right=0.0)
    return f


CORRELATORS = {'BPSK': r_bpsk, 'BOC11': r_boc11}


def composite(tau, amps, delays, phases, corr=r_bpsk):
    tau = np.asarray(tau, float)
    S = np.zeros(tau.shape, complex)
    for a, dl, ph in zip(amps, delays, phases):
        S += a * corr(tau - dl) * np.exp(1j * ph)
    return S


def discriminator(tau, amps, delays, phases, spacing, corr=r_bpsk, coherent=False):
    e = composite(np.asarray(tau) - spacing / 2, amps, delays, phases, corr)
    l = composite(np.asarray(tau) + spacing / 2, amps, delays, phases, corr)
    if coherent:
        return np.real(e - l)
    return np.abs(e) ** 2 - np.abs(l) ** 2


def track(amps, delays, phases, spacing=1.0, corr=r_bpsk, coherent=False, step=None):
    """DLL lock point (chips, relative to the reference path's delay 0) and the composite amplitude there.
    -> (tau, |S(tau)|), or (nan, 0) when there is no signal."""
    amps = np.asarray(amps, float)
    delays = np.asarray(delays, float)
    if len(amps) == 0 or amps.max() <= 0:
        return np.nan, 0.0
    lo, hi = delays.min() - 1.5, delays.max() + 1.5
    step = step or min(0.01, spacing / 20)
    g = np.arange(lo, hi + step, step)
    mag = np.abs(composite(g, amps, delays, phases, corr))
    D = discriminator(g, amps, delays, phases, spacing, corr, coherent)
    # stable points: D = E - L goes from - to + with increasing tau (late > early before the peak)
    idx = np.flatnonzero((D[:-1] < 0) & (D[1:] >= 0))
    if len(idx) == 0:
        k = int(np.argmax(mag))
        return float(g[k]), float(mag[k])
    peak = g[int(np.argmax(mag))]
    cand = []
    for i in idx:
        a, b = g[i], g[i + 1]
        fa, fb = D[i], D[i + 1]
        for _ in range(40):                                   # bisection refine
            m = 0.5 * (a + b)
            fm = discriminator(m, amps, delays, phases, spacing, corr, coherent)
            if fm < 0:
                a, fa = m, fm
            else:
                b, fb = m, fm
        cand.append(0.5 * (a + b))
    cand = np.array(cand)
    cmag = np.abs(composite(cand, amps, delays, phases, corr))
    # the lock the loop reaches from acquisition on the strongest peak: largest correlation, ties -> nearest the peak
    k = int(np.lexsort((np.abs(cand - peak), -np.round(cmag, 6)))[0])
    return float(cand[k]), float(cmag[k])


def thermal_sigma_chips(cn0_dbhz, spacing=1.0, bl_hz=1.0, t_int=0.02):
    cn0 = 10 ** (np.asarray(cn0_dbhz, float) / 10)
    return np.sqrt(bl_hz * spacing / (2 * cn0) * (1 + 2 / ((2 - spacing) * t_int * cn0)))


def envelope(alpha, delays_chips, spacing, corr=r_bpsk, coherent=False):
    """(in-phase, out-of-phase) multipath error envelopes [chips] for one reflection of relative amplitude alpha."""
    ip, op = [], []
    for dl in delays_chips:
        ip.append(track([1.0, alpha], [0.0, dl], [0.0, 0.0], spacing, corr, coherent)[0])
        op.append(track([1.0, alpha], [0.0, dl], [0.0, np.pi], spacing, corr, coherent)[0])
    return np.array(ip), np.array(op)
