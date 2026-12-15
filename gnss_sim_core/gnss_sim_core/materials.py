"""Electromagnetic properties of the scene materials at L-band.

- Relative permittivity and conductivity: ITU-R P.2040-3 Table 3, eps_r' = a f^b, sigma = c f^d (f in GHz), complex
  permittivity eps = eps_r' - j sigma / (2 pi f eps0) (ITU-R P.2040 eq. 9b/12).
  concrete: a 5.24, b 0, c 0.0462, d 0.7822; glass: 6.31, 0, 0.0036, 1.3394; metal: perfect conductor
  (eps -> -j inf, sigma = 1e7); medium dry ground: 15, -0.1, 0.035, 1.63 (P.2040 Table 3); wood: 1.99, 0, 0.0047, 1.0718.
- Fresnel reflection coefficients of a half-space (P.2040 eq. 31a/b), TE (perpendicular) and TM (parallel).
- Circular polarisation: a RHCP wave reflects into co-polar (RHCP) and cross-polar (LHCP) parts
  Gamma_co = (Gamma_TE + Gamma_TM)/2, Gamma_cross = (Gamma_TE - Gamma_TM)/2 (with the TE/TM sign convention of
  eq. 31: both -> -1 at grazing incidence, so a grazing reflection keeps the handedness, a normal one flips it).
- Penetration of a slab of thickness t: absorption alpha t / cos(theta_t) (alpha from the complex permittivity) plus
  the two interface transmissions at normal incidence: L = 8.686 alpha t / cos(theta_t) - 2 * 10 log10(1 - |Gamma_n|^2).
  This neglects multiple internal reflections (P.2040 eq. 37 keeps them): a slab-resonance effect of +-1-2 dB.
"""
import numpy as np

from .constants import C, F_L1

EPS0 = 8.8541878128e-12

# ITU-R P.2040-3 Table 3 (valid 1-10 GHz for concrete/glass/wood, 1-10 GHz for ground)
ITU_P2040 = {
    'concrete': (5.24, 0.0, 0.0462, 0.7822),
    'glass': (6.31, 0.0, 0.0036, 1.3394),
    'wood': (1.99, 0.0, 0.0047, 1.0718),
    'ground': (15.0, -0.1, 0.035, 1.63),       # medium dry ground
    'metal': (1.0, 0.0, 1e7, 0.0),
}


def complex_permittivity(name_or_params, freq=F_L1):
    a, b, c, d = ITU_P2040[name_or_params] if isinstance(name_or_params, str) else name_or_params
    fg = freq / 1e9
    er = a * fg ** b
    sigma = c * fg ** d
    return er - 1j * sigma / (2 * np.pi * freq * EPS0)


def fresnel(eps, cos_i):
    """TE and TM reflection coefficients of a half-space of complex permittivity eps for incidence angle with cosine
    cos_i (angle from the surface normal)."""
    cos_i = np.clip(np.asarray(cos_i, float), 0.0, 1.0)
    s2 = 1 - cos_i ** 2
    root = np.sqrt(eps - s2 + 0j)
    te = (cos_i - root) / (cos_i + root)
    tm = (eps * cos_i - root) / (eps * cos_i + root)
    return te, tm


def circular(te, tm):
    """(co-polar, cross-polar) reflection coefficients for a circularly polarised incident wave."""
    return (te + tm) / 2, (te - tm) / 2


def attenuation_np_per_m(eps, freq=F_L1):
    """amplitude attenuation constant [Np/m] in the material."""
    k0 = 2 * np.pi * freq / C
    return k0 * abs(np.imag(np.sqrt(eps + 0j)))


def slab_loss_db(eps, thickness, cos_i=1.0, freq=F_L1):
    """penetration loss [dB] of a slab (absorption + two interfaces, see the module docstring)."""
    n = np.sqrt(eps + 0j)
    sin_t = np.sqrt(np.maximum(1 - np.asarray(cos_i, float) ** 2, 0)) / abs(n)
    cos_t = np.sqrt(1 - sin_t ** 2)
    gn, _ = fresnel(eps, 1.0)
    return 8.686 * attenuation_np_per_m(eps, freq) * thickness / cos_t - 2 * 10 * np.log10(1 - abs(gn) ** 2)


class MaterialTable:
    """per material id: reflection model, penetration loss, foliage specific attenuation (from the configuration)."""

    def __init__(self, cfg_materials, freq=F_L1):
        self.by_id = {}
        for name, m in cfg_materials.items():
            self.by_id[int(m['id'])] = dict(m, name=name)
        self.freq = freq

    def get(self, mid):
        return self.by_id.get(int(mid), self.by_id.get(0))

    def eps(self, mid, freq=None):
        m = self.get(mid)
        itu = m.get('itu_p2040')
        if itu is None:
            return None
        return complex_permittivity(itu if isinstance(itu, str) else tuple(itu), freq or self.freq)

    def reflection(self, mid, cos_i, freq=None):
        """(co-polar, cross-polar) amplitude coefficients; a 'reflection_coefficient' constant overrides Fresnel
        (then the whole power goes cross-polar for incidence closer than 45 deg to the normal, co-polar beyond)."""
        m = self.get(mid)
        cos_i = np.asarray(cos_i, float)
        if m.get('reflection_coefficient') is not None:
            g = float(m['reflection_coefficient'])
            cross = cos_i > np.cos(np.deg2rad(45))
            return np.where(cross, 0.0, g), np.where(cross, g, 0.0)
        e = self.eps(mid, freq)
        if e is None:
            return np.zeros_like(cos_i), np.zeros_like(cos_i)
        return circular(*fresnel(e, cos_i))

    def penetration_db(self, mid, cos_i=1.0, freq=None):
        """loss of crossing one surface of this material (a slab of its configured thickness)."""
        m = self.get(mid)
        if m.get('window_fraction', 0.0) > 0 and m.get('window_material'):
            # facade of opaque wall + windows: power-averaged transmission (diffuse approximation)
            f = float(m['window_fraction'])
            wall = dict(m, window_fraction=0.0)
            lw = self._loss(wall, cos_i, freq)
            lg = self.penetration_db(self.by_name(m['window_material']), cos_i, freq)
            return -10 * np.log10(f * 10 ** (-lg / 10) + (1 - f) * 10 ** (-lw / 10))
        return self._loss(m, cos_i, freq)

    def by_name(self, name):
        return next(k for k, v in self.by_id.items() if v['name'] == name)

    def _loss(self, m, cos_i, freq):
        if m.get('penetration_loss_db') is not None:
            return np.full_like(np.asarray(cos_i, float), float(m['penetration_loss_db']))
        if m.get('opaque', False):
            return np.full_like(np.asarray(cos_i, float), np.inf)
        itu = m.get('itu_p2040')
        if itu is None:
            return np.full_like(np.asarray(cos_i, float), np.inf)
        e = complex_permittivity(itu if isinstance(itu, str) else tuple(itu), freq or self.freq)
        return slab_loss_db(e, float(m.get('thickness_m', 0.2)), cos_i, freq or self.freq)

    def foliage_db_per_m(self, mid=3):
        return float(self.get(mid).get('attenuation_db_per_m', 0.0))
