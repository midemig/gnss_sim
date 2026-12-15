import calendar

from gnss_sim_core import timeconv as tc


def test_leap_seconds():
    assert tc.leap_seconds(calendar.timegm((2016, 12, 31, 23, 59, 59))) == 17
    assert tc.leap_seconds(calendar.timegm((2017, 1, 1, 0, 0, 0))) == 18
    assert tc.leap_seconds(calendar.timegm((2026, 11, 13, 0, 0, 0))) == 18


def test_bag_epoch_matches_ublox_itow():
    # gps_inout_1, first NAV-PVT: UTC 2026-11-13 10:19:06 (nano -467870 ns), iTOW 469164000 ms
    t_unix = calendar.timegm((2026, 11, 13, 10, 19, 6)) - 467870e-9
    week, tow = tc.gps_to_week_tow(tc.unix_to_gps(t_unix))
    assert week == 2444
    assert abs(tow - 469164.0) < 1e-3


def test_roundtrip():
    t = 1794565146.037
    assert abs(tc.gps_to_unix(tc.unix_to_gps(t)) - t) < 1e-6
