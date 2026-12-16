"""NMEA 0183 4.11 output of a u-blox F9 receiver (talker GN for combined solutions, GP/GL/GA/GB/GQ for GSV), the
sentences the URJC recordings contain: RMC, VTG, GGA, GSA (one per constellation, system id), GSV (one set per
constellation and signal id) and GLL."""
import math

TALKER = {'G': 'GP', 'R': 'GL', 'E': 'GA', 'C': 'GB', 'J': 'GQ'}
SYSTEM_ID = {'G': 1, 'R': 2, 'E': 3, 'C': 4, 'J': 5}
# NMEA 4.11 signal ids: GPS 1 L1C/A, 5 L2CM, 6 L2CL; GLONASS 1 L1OF, 3 L2OF; Galileo 7 E1, 2 E5b; BeiDou 1 B1I, B B2I
SIGNALS = {'G': {'L1': '1', 'L2': '6'}, 'R': {'L1': '1', 'L2': '3'}, 'E': {'L1': '7', 'L2': '2'},
           'C': {'L1': '1', 'L2': 'B'}, 'J': {'L1': '1', 'L2': '6'}}


def _cs(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return '$%s*%02X\r\n' % (body, c)


def nmea_id(sys, prn):
    return prn + 64 if sys == 'R' else prn


def _lat(lat):
    a = abs(lat)
    d = int(a)
    return '%02d%08.5f' % (d, (a - d) * 60), 'N' if lat >= 0 else 'S'


def _lon(lon):
    a = abs(lon)
    d = int(a)
    return '%03d%08.5f' % (d, (a - d) * 60), 'E' if lon >= 0 else 'W'


def _hms(utc):
    return '%02d%02d%05.2f' % (utc[3], utc[4], utc[5])


def epoch_sentences(utc, fix, lat, lon, hmsl, geoid, speed_mps, course_deg, quality, n_used, hdop, pdop, vdop,
                    used_by_sys, sats_by_signal, age_s=None, station=None):
    """utc: (y, mo, d, hh, mi, ss.ss); quality: 0 none, 1 GNSS, 2 DGNSS, 4 RTK fixed, 5 RTK float;
    used_by_sys: {sys: [prn, ...]}; sats_by_signal: {(sys, 'L1'|'L2'): [(prn, el, az, cn0 or None), ...]}."""
    t = _hms(utc)
    la, ns = _lat(lat) if fix else ('', '')
    lo, ew = _lon(lon) if fix else ('', '')
    mode = {0: 'N', 1: 'A', 2: 'D', 4: 'R', 5: 'F'}[quality if fix else 0]
    kn = speed_mps * 1.943844
    crs = '%.2f' % course_deg if fix and speed_mps > 0.1 else ''
    date = '%02d%02d%02d' % (utc[2], utc[1], utc[0] % 100)
    out = [_cs('GNRMC,%s,%s,%s,%s,%s,%s,%.3f,%s,%s,,,%s,V' % (t, 'A' if fix else 'V', la, ns, lo, ew, kn, crs, date,
                                                             mode))]
    out.append(_cs('GNVTG,%s,T,,M,%.3f,N,%.3f,K,%s' % (crs, kn, speed_mps * 3.6, mode)))
    age = '%.1f' % age_s if (age_s is not None and quality in (2, 4, 5)) else ''
    stn = '%04d' % station if (station is not None and quality in (2, 4, 5)) else ''
    out.append(_cs('GNGGA,%s,%s,%s,%s,%s,%d,%02d,%.2f,%s,M,%.1f,M,%s,%s' % (
        t, la, ns, lo, ew, quality if fix else 0, min(n_used, 12), hdop if fix else 99.99,
        '%.1f' % hmsl if fix else '', geoid, age, stn)))
    for sys in ('G', 'R', 'E', 'C'):
        if sys not in used_by_sys:
            continue
        ids = [str(nmea_id(sys, p)) for p in used_by_sys[sys][:12]]
        ids += [''] * (12 - len(ids))
        out.append(_cs('GNGSA,A,%d,%s,%.2f,%.2f,%.2f,%d' % (3 if fix else 1, ','.join(ids), pdop, hdop, vdop,
                                                          SYSTEM_ID[sys])))
    for (sys, band), sats in sats_by_signal.items():
        talker = TALKER[sys]
        sig = SIGNALS[sys][band]
        n = len(sats)
        nmsg = max(1, math.ceil(n / 4))
        for k in range(nmsg):
            chunk = sats[4 * k:4 * k + 4]
            f = []
            for prn, el, az, cn0 in chunk:
                f.append('%02d,%02d,%03d,%s' % (nmea_id(sys, prn), max(0, round(el)), round(az) % 360,
                                                '' if cn0 is None else '%02d' % round(cn0)))
            out.append(_cs('%sGSV,%d,%d,%02d,%s,%s' % (talker, nmsg, k + 1, n, ','.join(f), sig)) if f else
                       _cs('%sGSV,1,1,00,%s' % (talker, sig)))
    out.append(_cs('GNGLL,%s,%s,%s,%s,%s,%s,%s' % (la, ns, lo, ew, t, 'A' if fix else 'V', mode)))
    return out
