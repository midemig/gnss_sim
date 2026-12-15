import numpy as np
import pytest

from gnss_sim_core import atmosphere as atm
from gnss_sim_core.constants import C, F_L1


def test_zenith_tropo_sea_level():
    zhd, zwd = atm.saastamoinen_zenith(45.0, 0.0, 0.5)
    assert zhd == pytest.approx(2.31, abs=0.02)        # ~2.3 m hydrostatic at sea level
    assert 0.05 < zwd < 0.25
    assert 2.3 < zhd + zwd < 2.6


def test_tropo_decreases_with_height():
    assert atm.saastamoinen_zenith(40, 700.0)[0] < atm.saastamoinen_zenith(40, 0.0)[0] * 0.93


def test_niell():
    mh, mw = atm.niell(90.0, 40.0, 0.0, 180)
    assert mh == pytest.approx(1.0, abs=1e-3) and mw == pytest.approx(1.0, abs=1e-3)
    mh5, mw5 = atm.niell(5.0, 40.0, 0.0, 180)
    assert 9.5 < mh5 < 10.6 and 10.0 < mw5 < 11.5      # Niell 1996, Fig. 1 range at 5 deg
    # close to 1/sin(el) at moderate elevation
    mh30, _ = atm.niell(30.0, 40.0, 0.0, 180)
    assert mh30 == pytest.approx(2.0, rel=0.01)


def test_klobuchar_night_zenith():
    """at night (x outside +-1.57) the model is F * 5 ns; F ~ 1 at zenith."""
    a = [1e-8, 0, 0, 0]
    b = [72000, 0, 0, 0]
    d = atm.klobuchar(40.0, 0.0, 0.0, 90.0, 0.0, a, b)        # local time ~ 00:00
    F = 1 + 16 * (0.53 - 0.5) ** 3
    assert d == pytest.approx(C * 5e-9 * F, rel=1e-6)


def test_klobuchar_obliquity_and_frequency():
    a = [2.5146e-08, -7.4506e-09, -1.1921e-07, 1.7881e-07]
    b = [1.3312e+05, -8.1920e+04, 6.5536e+04, -3.9322e+05]
    z = atm.klobuchar(40.28, -3.82, 0.0, 90.0, 43200 + 14 * 3600 - 86400 * 0, a, b)
    low = atm.klobuchar(40.28, -3.82, 0.0, 10.0, 43200 + 14 * 3600, a, b)
    assert 1.0 < z < 15 and 2.0 < low / z < 3.5
    g1 = atm.klobuchar(40.28, -3.82, 0.0, 90.0, 50400, a, b, freq=1602e6)
    assert g1 == pytest.approx(atm.klobuchar(40.28, -3.82, 0.0, 90.0, 50400, a, b) * (F_L1 / 1602e6) ** 2)
