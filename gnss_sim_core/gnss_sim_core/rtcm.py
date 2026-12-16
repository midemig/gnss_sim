"""RTCM 3.3 (RTCM 10403.3): framing (CRC-24Q), message 1005 (reference station ARP), MSM4 observations
(1074 GPS, 1084 GLONASS, 1094 Galileo, 1124 BeiDou) and 1230 (GLONASS code-phase biases), encode and decode.

MSM4 carries per satellite the rough range (integer ms DF397, 2^-10 ms DF398) and per cell (satellite x signal)
the fine pseudorange (DF400, 2^-24 ms), fine phase range (DF401, 2^-29 ms), lock time indicator (DF402),
half-cycle flag (DF420) and C/N0 (DF403, 1 dB-Hz).
"""
import numpy as np

LIGHT_MS = 299792.458                     # metres per millisecond
MSM4_TYPES = {'G': 1074, 'R': 1084, 'E': 1094, 'C': 1124}
MSM4_SYS = {v: k for k, v in MSM4_TYPES.items()}
# RTCM signal ids (signal mask bit index 1..32) for the bands the simulator produces
SIGNAL_IDS = {'G': {'L1': 2, 'L2': 16}, 'R': {'L1': 2, 'L2': 8}, 'E': {'L1': 2, 'L2': 14}, 'C': {'L1': 2, 'L2': 14}}


def crc24q(data):
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def frame(payload):
    n = len(payload)
    head = bytes([0xD3, (n >> 8) & 0x03, n & 0xFF])
    body = head + payload
    return body + crc24q(body).to_bytes(3, 'big')


class BitWriter:
    def __init__(self):
        self.bits = []

    def u(self, v, n):
        v = int(v)
        self.bits += [(v >> (n - 1 - i)) & 1 for i in range(n)]

    def s(self, v, n):
        v = int(v)
        if v < 0:
            v += 1 << n
        self.u(v, n)

    def bytes(self):
        b = self.bits + [0] * (-len(self.bits) % 8)
        return bytes(int(''.join(map(str, b[i:i + 8])), 2) for i in range(0, len(b), 8))


class BitReader:
    def __init__(self, data):
        self.data = data
        self.pos = 0

    def u(self, n):
        v = 0
        for _ in range(n):
            byte = self.data[self.pos >> 3]
            v = (v << 1) | ((byte >> (7 - (self.pos & 7))) & 1)
            self.pos += 1
        return v

    def s(self, n):
        v = self.u(n)
        return v - (1 << n) if v & (1 << (n - 1)) else v


def msg_type(fr):
    return (fr[3] << 4) | (fr[4] >> 4)


def encode_1005(station_id, ecef):
    w = BitWriter()
    w.u(1005, 12)
    w.u(station_id, 12)
    w.u(0, 6)                                   # ITRF realisation year
    w.u(1, 1); w.u(1, 1); w.u(1, 1); w.u(0, 1)  # GPS, GLONASS, Galileo indicators, reference station indicator
    w.s(round(ecef[0] * 1e4), 38)
    w.u(0, 1); w.u(0, 1)                        # single receiver oscillator, reserved
    w.s(round(ecef[1] * 1e4), 38)
    w.u(0, 2)                                   # quarter cycle indicator
    w.s(round(ecef[2] * 1e4), 38)
    return frame(w.bytes())


def decode_1005(fr):
    r = BitReader(fr[3:-3])
    assert r.u(12) == 1005
    sid = r.u(12)
    r.u(6); r.u(4)
    x = r.s(38) * 1e-4
    r.u(2)
    y = r.s(38) * 1e-4
    r.u(2)
    z = r.s(38) * 1e-4
    return sid, np.array([x, y, z])


def encode_msm4(sys, station_id, epoch_ms, obs, multiple=False):
    """obs: list of (prn, {band: (pseudorange_m, phase_m or None, cn0_dbhz, lock_s)}). epoch_ms: GPS TOW ms
    (GLONASS: (day of week << 27) | ms of GLONASS day, the caller builds it)."""
    obs = sorted(obs, key=lambda o: o[0])
    sats = [o[0] for o in obs]
    bands = sorted({b for _, d in obs for b in d}, key=lambda b: SIGNAL_IDS[sys][b])
    sig_ids = [SIGNAL_IDS[sys][b] for b in bands]
    w = BitWriter()
    w.u(MSM4_TYPES[sys], 12)
    w.u(station_id, 12)
    w.u(epoch_ms, 30)
    w.u(1 if multiple else 0, 1)
    w.u(0, 3); w.u(0, 7); w.u(0, 2); w.u(0, 2); w.u(0, 1); w.u(0, 3)
    for k in range(1, 65):
        w.u(1 if k in sats else 0, 1)
    for k in range(1, 33):
        w.u(1 if k in sig_ids else 0, 1)
    cells = []
    for prn, d in obs:
        for b in bands:
            present = b in d
            w.u(1 if present else 0, 1)
            if present:
                cells.append((prn, b))
    rough = {}
    for prn, d in obs:
        pr = min(v[0] for v in d.values())
        ms = pr / LIGHT_MS
        rough[prn] = np.floor(ms * 1024) / 1024           # 2^-10 ms resolution
    for prn in sats:
        w.u(int(rough[prn]), 8)
    for prn in sats:
        w.u(int(round((rough[prn] - int(rough[prn])) * 1024)) & 0x3FF, 10)
    dd = dict(obs)
    for prn, b in cells:
        pr = dd[prn][b][0] / LIGHT_MS - rough[prn]
        w.s(round(pr * 2 ** 24) if abs(pr) < 2 ** -10 else -16384, 15)
    for prn, b in cells:
        ph = dd[prn][b][1]
        if ph is None:
            w.s(-2097152, 22)
        else:
            v = ph / LIGHT_MS - rough[prn]
            w.s(round(v * 2 ** 29) if abs(v) < 2 ** -8 else -2097152, 22)
    for prn, b in cells:
        lock = dd[prn][b][3]
        w.u(min(15, int(np.log2(max(lock, 0.032) / 0.032)) + 1) if lock > 0 else 0, 4)
    for prn, b in cells:
        w.u(0, 1)
    for prn, b in cells:
        w.u(int(max(0, min(63, round(dd[prn][b][2])))), 6)
    return frame(w.bytes())


def decode_msm4(fr):
    """-> dict(sys, station, epoch_ms, obs={prn: {band: (pr_m, phase_m, cn0)}})"""
    r = BitReader(fr[3:-3])
    mt = r.u(12)
    sys = MSM4_SYS[mt]
    sid = r.u(12)
    ep = r.u(30)
    r.u(1); r.u(3); r.u(7); r.u(2); r.u(2); r.u(1); r.u(3)
    sats = [k for k in range(1, 65) if r.u(1)]
    sigs = [k for k in range(1, 33) if r.u(1)]
    inv = {v: k for k, v in SIGNAL_IDS[sys].items()}
    cells = [(p, s) for p in sats for s in sigs if r.u(1)]
    ri = {p: r.u(8) for p in sats}
    rm = {p: r.u(10) / 1024 for p in sats}
    fpr = [r.s(15) for _ in cells]
    fph = [r.s(22) for _ in cells]
    [r.u(4) for _ in cells]
    [r.u(1) for _ in cells]
    cn = [r.u(6) for _ in cells]
    obs = {}
    for (p, s), a, b, c in zip(cells, fpr, fph, cn):
        rough = ri[p] + rm[p]
        pr = (rough + a * 2 ** -24) * LIGHT_MS if a != -16384 else np.nan
        ph = (rough + b * 2 ** -29) * LIGHT_MS if b != -2097152 else np.nan
        obs.setdefault(p, {})[inv.get(s, str(s))] = (pr, ph, c)
    return dict(sys=sys, station=sid, epoch_ms=ep, obs=obs)


def encode_1230(station_id):
    """GLONASS code-phase biases: 'not aligned', no bias fields (the u-blox receiver accepts it)."""
    w = BitWriter()
    w.u(1230, 12)
    w.u(station_id, 12)
    w.u(0, 1); w.u(0, 3); w.u(0, 4)
    return frame(w.bytes())
