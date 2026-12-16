"""u-blox UBX protocol: framing, the messages a ZED-F9P (protocol 27.x) outputs, and parsing of the configuration
messages a host driver sends. Layouts from the u-blox F9 HPG 1.32 Interface Description (UBX-22008968); field
names as there. Pure Python (struct).
"""
import struct

SYNC = b'\xb5\x62'
ACK, NAV, RXM, CFG, MON, INF = 0x05, 0x01, 0x02, 0x06, 0x0A, 0x04

# NAV ids
NAV_POSECEF, NAV_POSLLH, NAV_STATUS, NAV_DOP, NAV_PVT, NAV_VELNED, NAV_HPPOSLLH = 0x01, 0x02, 0x03, 0x04, 0x07, 0x12, 0x14
NAV_CLOCK, NAV_SAT, NAV_COV, NAV_RELPOSNED, NAV_TIMEGPS = 0x22, 0x35, 0x36, 0x3C, 0x20
# CFG ids
CFG_PRT, CFG_MSG, CFG_INF, CFG_RST, CFG_DAT, CFG_RATE, CFG_CFG, CFG_SBAS, CFG_NAV5, CFG_NAVX5 = \
    0x00, 0x01, 0x02, 0x04, 0x06, 0x08, 0x09, 0x16, 0x24, 0x23
CFG_TMODE3, CFG_GNSS, CFG_DGNSS, CFG_NMEA, CFG_VALSET, CFG_VALGET, CFG_PMS = 0x71, 0x3E, 0x70, 0x17, 0x8A, 0x8B, 0x86
MON_VER, MON_HW = 0x04, 0x09

GNSS_ID = {'G': 0, 'S': 1, 'E': 2, 'C': 3, 'J': 5, 'R': 6}
DYN_MODELS = {0: 'portable', 2: 'stationary', 3: 'pedestrian', 4: 'automotive', 5: 'sea', 6: 'airborne1g',
              7: 'airborne2g', 8: 'airborne4g', 9: 'wrist', 10: 'bike'}


def checksum(data):
    a = b = 0
    for x in data:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return bytes([a, b])


def frame(cls, mid, payload=b''):
    body = bytes([cls, mid]) + struct.pack('<H', len(payload)) + payload
    return SYNC + body + checksum(body)


class StreamParser:
    """splits a byte stream into UBX frames and RTCM3 frames (the driver writes both to the receiver port)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        """-> list of ('ubx', cls, id, payload) and ('rtcm', frame bytes)."""
        self.buf += data
        out = []
        while True:
            i_u = self.buf.find(SYNC)
            i_r = self.buf.find(b'\xd3')
            cands = [i for i in (i_u, i_r) if i >= 0]
            if not cands:
                self.buf.clear()
                break
            i = min(cands)
            del self.buf[:i]
            if self.buf[:2] == SYNC:
                if len(self.buf) < 6:
                    break
                n = struct.unpack_from('<H', self.buf, 4)[0]
                if len(self.buf) < 8 + n:
                    break
                body = bytes(self.buf[2:6 + n])
                if checksum(body) == bytes(self.buf[6 + n:8 + n]):
                    out.append(('ubx', body[0], body[1], body[4:]))
                    del self.buf[:8 + n]
                else:
                    del self.buf[:1]
            else:
                if len(self.buf) < 3:
                    break
                n = ((self.buf[1] & 0x03) << 8) | self.buf[2]
                if len(self.buf) < 6 + n:
                    break
                from .rtcm import crc24q
                fr = bytes(self.buf[:6 + n])
                if crc24q(fr[:-3]) == int.from_bytes(fr[-3:], 'big'):
                    out.append(('rtcm', fr))
                    del self.buf[:6 + n]
                else:
                    del self.buf[:1]
        return out


# ------------------------------------------------------------------ output messages
def ack(cls, mid, ok=True):
    return frame(ACK, 0x01 if ok else 0x00, bytes([cls, mid]))


def mon_ver(sw='EXT CORE 1.00 (fb3d00)', hw='00190000',
            ext=('ROM BASE 0x118B2060', 'FWVER=HPG 1.32', 'PROTVER=27.31', 'MOD=ZED-F9P', 'GPS;GLO;GAL;BDS',
                 'SBAS;QZSS')):
    p = sw.encode()[:30].ljust(30, b'\0') + hw.encode()[:10].ljust(10, b'\0')
    for e in ext:
        p += e.encode()[:30].ljust(30, b'\0')
    return frame(MON, MON_VER, p)


def cfg_prt(port_id=1, baud=38400, in_mask=0x23, out_mask=0x03):
    p = struct.pack('<BBHIIHHHH', port_id, 0, 0, 0x08D0, baud, in_mask, out_mask, 0, 0)
    return frame(CFG, CFG_PRT, p)


def cfg_gnss(enabled):
    """enabled: dict gnssId -> bool."""
    blocks = [(0, 8, 16, 0x01010000), (1, 1, 3, 0x01010000), (2, 4, 8, 0x21010000), (3, 8, 16, 0x11010000),
              (5, 0, 3, 0x11010000), (6, 8, 14, 0x11010000)]
    p = struct.pack('<BBBB', 0, 60, 60, len(blocks))
    for gid, res, mx, flags in blocks:
        f = (flags & ~1) | (1 if enabled.get(gid, False) else 0)
        p += struct.pack('<BBBBI', gid, res, mx, 0, f)
    return frame(CFG, CFG_GNSS, p)


def nav_pvt(itow_ms, utc, fix_type, flags, flags2, num_sv, lat, lon, h, hmsl, hacc, vacc, vel_ned, gspeed, head,
            sacc, headacc, pdop, tacc_ns=20, nano=0, valid=0x37):
    y, mo, d, hh, mi, ss = utc
    p = struct.pack('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH6xihH',
                    itow_ms, y, mo, d, hh, mi, ss, valid, tacc_ns, nano, fix_type, flags, flags2, num_sv,
                    int(round(lon * 1e7)), int(round(lat * 1e7)), int(round(h * 1e3)), int(round(hmsl * 1e3)),
                    int(min(hacc * 1e3, 4e9)), int(min(vacc * 1e3, 4e9)),
                    *[int(round(v * 1e3)) for v in vel_ned], int(round(gspeed * 1e3)), int(round(head * 1e5)),
                    int(sacc * 1e3), int(headacc * 1e5), int(min(pdop * 100, 65535)), 0, 0, 0)
    return frame(NAV, NAV_PVT, p)


def nav_status(itow_ms, gps_fix, flags, fix_stat, flags2, ttff_ms, msss_ms):
    return frame(NAV, NAV_STATUS, struct.pack('<IBBBBII', itow_ms, gps_fix, flags, fix_stat, flags2, ttff_ms, msss_ms))


def nav_cov(itow_ms, pos_ned, vel_ned):
    """pos_ned, vel_ned: 3x3 covariance in NED [m^2], [m^2/s^2]."""
    P, V = pos_ned, vel_ned
    vals = [P[0][0], P[0][1], P[0][2], P[1][1], P[1][2], P[2][2], V[0][0], V[0][1], V[0][2], V[1][1], V[1][2], V[2][2]]
    return frame(NAV, NAV_COV, struct.pack('<IBBB9x12f', itow_ms, 0, 1, 1, *[float(v) for v in vals]))


def nav_sat(itow_ms, sats):
    """sats: list of dict(sys, prn, cno, elev, azim, pr_res, quality, used, health=1, diff=False, smoothed=False)."""
    p = struct.pack('<IBBxx', itow_ms, 1, len(sats))
    for s in sats:
        flags = (s['quality'] & 7) | (bool(s['used']) << 3) | ((s.get('health', 1) & 3) << 4) | \
            (bool(s.get('diff')) << 6) | (bool(s.get('smoothed')) << 7) | (1 << 8) | (1 << 11)
        p += struct.pack('<BBBbhhI', GNSS_ID[s['sys']], s['prn'], int(max(0, min(255, s['cno']))),
                         int(max(-90, min(90, s['elev']))), int(s['azim']) % 360,
                         int(max(-32768, min(32767, round(s['pr_res'] * 10)))), flags)
    return frame(NAV, NAV_SAT, p)


def nav_clock(itow_ms, clk_b_ns, clk_d_nss, tacc_ns, facc_pss):
    return frame(NAV, NAV_CLOCK, struct.pack('<IiiII', itow_ms, int(clk_b_ns), int(clk_d_nss), int(tacc_ns),
                                             int(facc_pss)))


def nav_hpposllh(itow_ms, lat, lon, h, hmsl, hacc, vacc, invalid=False):
    def split(v, scale_main, scale_hp):
        main = int(v * scale_main)
        hp = int(round((v * scale_main - main) * scale_hp))
        return main, hp
    lon_m, lon_hp = split(lon, 1e7, 100)
    lat_m, lat_hp = split(lat, 1e7, 100)
    h_m, h_hp = split(h, 1e3, 10)
    hm_m, hm_hp = split(hmsl, 1e3, 10)
    p = struct.pack('<BxxBIiiiibbbbII', 0, 1 if invalid else 0, itow_ms, lon_m, lat_m, h_m, hm_m, lon_hp, lat_hp,
                    h_hp, hm_hp, int(min(hacc * 1e4, 4e9)), int(min(vacc * 1e4, 4e9)))
    return frame(NAV, NAV_HPPOSLLH, p)


def nav_relposned(itow_ms, ref_id, rel_ned, acc_ned, flags):
    """F9 version 1 (64 bytes). rel_ned [m], acc_ned [m] (1-sigma)."""
    def cm_hp(v):
        cm = int(v * 100)
        return cm, int(round((v * 100 - cm) * 100))
    n, nh = cm_hp(rel_ned[0])
    e, eh = cm_hp(rel_ned[1])
    d, dh = cm_hp(rel_ned[2])
    L = float((rel_ned[0] ** 2 + rel_ned[1] ** 2 + rel_ned[2] ** 2) ** 0.5)
    ln, lh = cm_hp(L)
    acc_len = float(sum(a * a for a in acc_ned) ** 0.5)
    p = struct.pack('<BBHIiiiii4xbbbbIIIII4xI', 1, 0, ref_id, itow_ms, n, e, d, ln, 0, nh, eh, dh, lh,
                    *[int(min(a * 1e4, 4e9)) for a in acc_ned], int(min(acc_len * 1e4, 4e9)), 0, flags)
    return frame(NAV, NAV_RELPOSNED, p)


# ------------------------------------------------------------------ parsing of configuration input
def parse_cfg(mid, payload):
    """-> dict of the settings this message carries (only the ones the simulator uses)."""
    out = {}
    if mid == CFG_NAV5 and len(payload) >= 36:
        mask, dyn, fix_mode = struct.unpack_from('<HBB', payload, 0)
        min_elev = struct.unpack_from('<b', payload, 12)[0]
        cno_thresh_num, cno_thresh = struct.unpack_from('<BB', payload, 24)
        if mask & 0x01:
            out['dynamic_model'] = DYN_MODELS.get(dyn, 'portable')
        if mask & 0x02:
            out['min_elev_deg'] = float(min_elev)
        if mask & 0x04:
            out['fix_mode'] = fix_mode
        if mask & 0x80:
            out['cno_thresh_num_svs'] = cno_thresh_num
            out['cno_thresh_dbhz'] = float(cno_thresh)
    elif mid == CFG_RATE and len(payload) >= 6:
        meas, nav, _ = struct.unpack_from('<HHH', payload, 0)
        out['meas_rate_ms'] = meas
        out['nav_rate'] = nav
    elif mid == CFG_GNSS and len(payload) >= 4:
        n = payload[3]
        en = {}
        for k in range(n):
            gid, _, _, _, flags = struct.unpack_from('<BBBBI', payload, 4 + 8 * k)
            en[gid] = bool(flags & 1)
        out['gnss_enabled'] = en
    elif mid == CFG_MSG and len(payload) >= 3:
        cls, msg = payload[0], payload[1]
        rate = payload[2] if len(payload) == 3 else payload[3]       # 3 bytes: current port; 8: per port (UART1)
        out['msg_rate'] = ((cls, msg), rate)
    elif mid == CFG_DGNSS and len(payload) >= 1:
        out['dgnss_mode'] = payload[0]
    elif mid == CFG_VALSET and len(payload) >= 4:
        out['valset'] = parse_valset(payload[4:])
    elif mid == CFG_SBAS and len(payload) >= 1:
        out['sbas_enabled'] = bool(payload[0] & 1)
    return out


# CFG-VALSET keys (F9 HPG 1.32) used by the simulator: key -> (name, size in bytes)
VALSET_KEYS = {
    0x1031001F: ('GPS_ENA', 1), 0x10310001: ('GPS_L1CA_ENA', 1), 0x10310003: ('GPS_L2C_ENA', 1),
    0x10310020: ('SBAS_ENA', 1), 0x10310005: ('SBAS_L1CA_ENA', 1),
    0x10310021: ('GAL_ENA', 1), 0x10310007: ('GAL_E1_ENA', 1), 0x1031000A: ('GAL_E5B_ENA', 1),
    0x10310022: ('BDS_ENA', 1), 0x1031000D: ('BDS_B1_ENA', 1), 0x1031000E: ('BDS_B2_ENA', 1),
    0x10310024: ('QZSS_ENA', 1), 0x10310012: ('QZSS_L1CA_ENA', 1), 0x10310015: ('QZSS_L2C_ENA', 1),
    0x10310025: ('GLO_ENA', 1), 0x10310018: ('GLO_L1_ENA', 1), 0x1031001A: ('GLO_L2_ENA', 1),
}


def parse_valset(data):
    out = {}
    i = 0
    while i + 4 <= len(data):
        key = struct.unpack_from('<I', data, i)[0]
        i += 4
        size = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}[(key >> 28) & 0x7]
        val = int.from_bytes(data[i:i + size], 'little')
        i += size
        name = VALSET_KEYS.get(key, (hex(key), size))[0]
        out[name] = val
    return out
