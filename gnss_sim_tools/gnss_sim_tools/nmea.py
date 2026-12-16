"""NMEA 0183 (4.10/4.11, u-blox) parsing into per-epoch satellite tables. The URJC receiver is a dual-band ZED-F9P:
GSV comes per signal (GPS 1 L1 C/A, 5/6 L2 CM/CL; GLONASS 1 L1, 3 L2); the tables keep the L1 C/N0.

GSV: satellites in view with elevation, azimuth and C/N0 (empty SNR: in view per almanac but not tracked).
GSA: satellites used in the navigation solution (system id field of NMEA 4.10).
NMEA satellite numbering (u-blox): GPS 1-32, SBAS 33-64, GLONASS 65-96 (slot + 64), Galileo 1-36 under GA,
BeiDou 1-63 under GB.
"""
import calendar
import math

import numpy as np

_TALKER_SYS = {'GP': 'G', 'GL': 'R', 'GA': 'E', 'GB': 'C', 'BD': 'C', 'GQ': 'J'}
_GSA_SYS = {1: 'G', 2: 'R', 3: 'E', 4: 'C', 5: 'J'}
# NMEA 4.11 signal ids of the L1 band per system (GPS/QZSS L1 C/A 1, GLONASS L1 OF 1, Galileo E1 7, BeiDou B1I 1)
L1_SIGNAL = {'G': ('1',), 'J': ('1',), 'R': ('1',), 'E': ('7',), 'C': ('1',)}


def checksum_ok(s):
    if '*' not in s or not s.startswith('$'):
        return False
    body, cs = s[1:].split('*', 1)
    c = 0
    for ch in body:
        c ^= ord(ch)
    try:
        return c == int(cs[:2], 16)
    except ValueError:
        return False


def nmea_prn(sys_hint, n):
    """-> 'G05' / 'R07' / ... or None (SBAS and unknown)."""
    if 65 <= n <= 96:
        return 'R%02d' % (n - 64)
    if sys_hint == 'G' and 1 <= n <= 32:
        return 'G%02d' % n
    if sys_hint in ('E', 'C', 'J') and n >= 1:
        return '%s%02d' % (sys_hint, n)
    if sys_hint == 'R' and 1 <= n <= 24:
        return 'R%02d' % n
    return None


def _num(x):
    try:
        return float(x)
    except ValueError:
        return math.nan


class Epoch:
    def __init__(self, recv):
        self.recv = recv
        self.utc = math.nan
        self.sats = {}          # prn -> [el, az, L1 C/N0]
        self.signals = {}       # prn -> {signal id: C/N0} (all bands, e.g. GPS '1' L1 C/A, '6' L2 CL, GLONASS '3' L2)
        self.used = set()
        self.dops = (math.nan, math.nan, math.nan)
        self.gga_quality = -1
        self.gga_nsat = -1


def parse_epochs(recv_times, sentences):
    """recv_times (n,), sentences (n,) str -> list of Epoch, one per RMC."""
    out = []
    cur = None
    date = None
    for t, s in zip(recv_times, sentences):
        s = str(s).strip()
        if not checksum_ok(s):
            continue
        body = s[1:s.index('*')]
        f = body.split(',')
        talker, kind = f[0][:2], f[0][2:]
        if kind == 'RMC':
            cur = Epoch(float(t))
            out.append(cur)
            hms, d = f[1], f[9]
            if hms and d:
                date = (2000 + int(d[4:6]), int(d[2:4]), int(d[0:2]))
                cur.utc = calendar.timegm(date + (int(hms[0:2]), int(hms[2:4]), 0)) + float(hms[4:])
            continue
        if cur is None:
            continue
        if kind == 'GSV':
            sys = _TALKER_SYS.get(talker)
            n_fields = len(f) - 4
            blocks = n_fields // 4
            sig = f[-1] if (len(f) - 4) % 4 == 1 else ''          # NMEA 4.10+: trailing signal id
            l1 = sig in L1_SIGNAL.get(sys, ('1',))
            for b in range(blocks):
                k = 4 + 4 * b
                if k + 3 >= len(f) or not f[k]:
                    continue
                prn = nmea_prn(sys, int(f[k]))
                if prn is None:
                    continue
                el, az, snr = _num(f[k + 1]), _num(f[k + 2]), _num(f[k + 3])
                cur.signals.setdefault(prn, {})[sig] = snr
                prev = cur.sats.get(prn)
                # C/N0 of the L1 signal (L1 C/A, G1, E1): the band the simulator models; other signals only fill in
                # elevation/azimuth of satellites not reported on L1
                if l1 or sig == '' or prev is None:
                    if prev is None or l1 or (sig == '' and not np.isfinite(prev[2])):
                        cur.sats[prn] = [el, az, snr if (l1 or sig == '') else math.nan]
        elif kind == 'GSA':
            sysid = int(f[18]) if len(f) > 18 and f[18].isdigit() else None
            sys = _GSA_SYS.get(sysid, 'G')
            for x in f[3:15]:
                if x:
                    p = nmea_prn(sys, int(x))
                    if p:
                        cur.used.add(p)
            cur.dops = (_num(f[15]), _num(f[16]), _num(f[17]))
        elif kind == 'GGA':
            cur.gga_quality = int(f[6]) if f[6] else -1
            cur.gga_nsat = int(f[7]) if f[7] else -1
    return out
