"""Atmospheric delays on the pseudorange.

- Ionosphere: Klobuchar broadcast model (IS-GPS-200 20.3.3.5.2.5) with the alpha/beta of the navigation file,
  L1 delay scaled by (f_L1/f)^2 to other carriers (first-order, dispersive).
- Troposphere: Saastamoinen zenith delays (Saastamoinen 1972, in the form of RTKLIB tropmodel) with a standard
  atmosphere (Berg 1948 pressure / temperature lapse) and a configurable relative humidity, mapped to the slant
  with the Niell (1996) hydrostatic and wet mapping functions (coefficients from Niell 1996, Table 3/4).
  Assumptions: the height used is the ellipsoidal one (the geoid undulation, ~50 m in Madrid, changes ZHD by
  ~1.3 cm); the atmosphere is the standard one, not a weather record.

The receiver-side partial correction is applied in receiver.py: residual = fraction * modelled delay.
"""
import numpy as np

from .constants import C, F_L1


def klobuchar(lat_deg, lon_deg, az_deg, el_deg, tow, alpha, beta, freq=F_L1):
    """Ionospheric group delay [m] (positive: the pseudorange gets longer)."""
    phi_u = np.asarray(lat_deg, float) / 180.0
    lam_u = np.asarray(lon_deg, float) / 180.0
    A = np.deg2rad(az_deg)
    E = np.asarray(el_deg, float) / 180.0
    psi = 0.0137 / (E + 0.11) - 0.022
    phi_i = np.clip(phi_u + psi * np.cos(A), -0.416, 0.416)
    lam_i = lam_u + psi * np.sin(A) / np.cos(phi_i * np.pi)
    phi_m = phi_i + 0.064 * np.cos((lam_i - 1.617) * np.pi)
    t = np.mod(4.32e4 * lam_i + np.asarray(tow, float), 86400.0)
    F = 1.0 + 16.0 * (0.53 - E) ** 3
    per = sum(beta[n] * phi_m ** n for n in range(4))
    per = np.maximum(per, 72000.0)
    amp = sum(alpha[n] * phi_m ** n for n in range(4))
    amp = np.maximum(amp, 0.0)
    x = 2 * np.pi * (t - 50400.0) / per
    tiono = np.where(np.abs(x) < 1.57, F * (5e-9 + amp * (1 - x ** 2 / 2 + x ** 4 / 24)), F * 5e-9)
    return C * tiono * (F_L1 / freq) ** 2


def standard_atmosphere(h, rel_humidity=0.5):
    """pressure [hPa], temperature [K], water vapour partial pressure [hPa] at height h [m]."""
    h = np.maximum(np.asarray(h, float), 0.0)
    p = 1013.25 * (1 - 2.2557e-5 * h) ** 5.2568
    T = 15.0 - 6.5e-3 * h + 273.16
    e = 6.108 * rel_humidity * np.exp((17.15 * T - 4684.0) / (T - 38.45))
    return p, T, e


def vapour_pressure(T_kelvin, rel_humidity):
    """water vapour partial pressure [hPa] (saturation formula of the RTKLIB form of Saastamoinen)."""
    return 6.108 * rel_humidity * np.exp((17.15 * T_kelvin - 4684.0) / (T_kelvin - 38.45))


def saastamoinen_zenith(lat_deg, h, rel_humidity=0.5, met=None):
    """(zenith hydrostatic delay, zenith wet delay) [m]; met = (P hPa, T K, RH) overrides the standard atmosphere."""
    if met is None:
        p, T, e = standard_atmosphere(h, rel_humidity)
    else:
        p, T, rh = met
        e = vapour_pressure(T, rh)
    lat = np.deg2rad(lat_deg)
    zhd = 0.0022768 * p / (1 - 0.00266 * np.cos(2 * lat) - 0.00028 * np.maximum(h, 0) / 1e3)
    zwd = 0.002277 * (1255.0 / T + 0.05) * e
    return zhd, zwd


_LAT = np.array([15.0, 30.0, 45.0, 60.0, 75.0])
_NMF = np.array([
    [1.2769934e-3, 1.2683230e-3, 1.2465397e-3, 1.2196049e-3, 1.2045996e-3],   # a hydrostatic, average
    [2.9153695e-3, 2.9152299e-3, 2.9288445e-3, 2.9022565e-3, 2.9024912e-3],   # b
    [62.610505e-3, 62.837393e-3, 63.721774e-3, 63.824265e-3, 64.258455e-3],   # c
    [0.0, 1.2709626e-5, 2.6523662e-5, 3.4000452e-5, 4.1202191e-5],            # a hydrostatic, amplitude
    [0.0, 2.1414979e-5, 3.0160779e-5, 7.2562722e-5, 11.723375e-5],            # b
    [0.0, 9.0128400e-5, 4.3497037e-5, 84.795348e-5, 170.37206e-5],            # c
    [5.8021897e-4, 5.6794847e-4, 5.8118019e-4, 5.9727542e-4, 6.1641693e-4],   # a wet
    [1.4275268e-3, 1.5138625e-3, 1.4572752e-3, 1.5007428e-3, 1.7599082e-3],   # b wet
    [4.3472961e-2, 4.6729510e-2, 4.3908931e-2, 4.4626982e-2, 5.4736038e-2],   # c wet
])
_AHT = (2.53e-5, 5.49e-3, 1.14e-3)


def _mapf(sin_el, a, b, c):
    return (1 + a / (1 + b / (1 + c))) / (sin_el + a / (sin_el + b / (sin_el + c)))


def niell(el_deg, lat_deg, h, doy):
    """(hydrostatic, wet) Niell mapping functions."""
    el = np.deg2rad(np.maximum(np.asarray(el_deg, float), 0.5))
    s = np.sin(el)
    y = (doy - 28.0) / 365.25 + (0.5 if lat_deg < 0 else 0.0)
    cy = np.cos(2 * np.pi * y)
    la = abs(float(lat_deg))
    v = [np.interp(la, _LAT, _NMF[i]) for i in range(9)]
    ah = [v[i] - v[i + 3] * cy for i in range(3)]
    dm = (1 / s - _mapf(s, *_AHT)) * np.maximum(h, 0.0) / 1e3
    return _mapf(s, *ah) + dm, _mapf(s, *v[6:9])


def tropo_slant(el_deg, lat_deg, h, doy, rel_humidity=0.5, met=None):
    """Slant tropospheric delay [m] (standard atmosphere, or the surface weather met = (P hPa, T K, RH))."""
    zhd, zwd = saastamoinen_zenith(lat_deg, h, rel_humidity, met)
    mh, mw = niell(el_deg, lat_deg, h, doy)
    return zhd * mh + zwd * mw
