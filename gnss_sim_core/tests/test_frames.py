import numpy as np
import pytest

from gnss_sim_core.frames import LocalFrame, az_el


def test_rotated_frame_round_trips_and_true_azimuth():
    f0 = LocalFrame(40.28, -3.82, 730.0)
    f = LocalFrame(40.28, -3.82, 730.0, rotation_deg=1.37)
    p = np.array([[30.0, -20.0, 1.5], [0.0, 100.0, 0.0]])
    assert np.allclose(f.ecef2enu(f.enu2ecef(p)), p, atol=1e-6)
    lat, lon, h = f.enu2geodetic(p).T
    assert np.allclose(f.geodetic2enu(lat, lon, h), p, atol=1e-6)
    # the frame's y axis points 1.37 deg east of north: a point 100 m along it is east of the ENU north
    e = f0.geodetic2enu(*f.enu2geodetic(np.array([0.0, 100.0, 0.0])))
    assert e[0] == pytest.approx(100 * np.sin(np.radians(1.37)), abs=1e-3)
    sat = f0.enu2ecef(np.array([0.0, 2e7, 2e7]))          # due north, 45 deg up
    u = f.directions(np.zeros(3), sat[None])
    assert az_el(u)[0][0] == pytest.approx(360 - 1.37, abs=1e-3)       # in the frame's axes
    az, el = f.az_el(u)
    assert az[0] % 360 == pytest.approx(0.0, abs=1e-3) or az[0] == pytest.approx(360.0, abs=1e-3)
    assert el[0] == pytest.approx(45.0, abs=0.1)


def test_from_origin_defaults_to_north_aligned():
    f = LocalFrame.from_origin({'lat': 40.28, 'lon': -3.82, 'h': 730.0})
    assert f.rotation_deg == 0.0 and np.allclose(f.R[:2, 2], [0.0, np.cos(np.radians(40.28))])
