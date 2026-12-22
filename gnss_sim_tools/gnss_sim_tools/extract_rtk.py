"""Extract the RTK data of a ZED-F9P bag into a small npz (the bags are GBs of lidar).

    python -m gnss_sim_tools.extract_rtk <bag dir> <out.npz>

Content (one array per message type, rt = bag log time [s]):
  pvt       rt, utc, iTOW, lat, lon, h_ell, h_msl, hAcc, vAcc, numSV, pDOP, fixType, flags, carrSoln (0 none, 1 float,
            2 fixed), diffSoln, velN, velE, velD, gSpeed
  relpos    rt, iTOW, relN, relE, relD [m, with the 0.1 mm part], length, accN, accE, accD, flags, carrSoln,
            refStationId, refPosMiss, refObsMiss
  cov       rt, iTOW, NN, NE, ND, EE, ED, DD
  rxm       rt, msgType, refStation, crcFailed, msgUsed (0 unknown, 1 not used, 2 used)
  rtcm      rt, header stamp, msgType, stationId, length [bytes]   (/rtcm: what the driver forwarded to the receiver)
  arp       msgType, stationId, X, Y, Z [m ECEF] of the RTCM 1005/1006 messages (unique)
  gga       rt, header stamp, quality, numSat, hdop, age [s, nan when empty], stationId
  sat_*     NAV-SAT: sat_epoch (rt, iTOW, n) and per satellite rows (epoch index, gnssId, svId, cno, elev, azim, prRes,
            flags)
  status    rt, iTOW, gpsFix, flags, fixStat, flags2, ttff, msss
  hw        rt, jamInd, agcCnt, noisePerMS, flags
  odom      rt, x, y, yaw, v, w          (/robotnik_base_control/odom)
  imu       rt, yaw, wz                  (/imu/data, every 5th message: 20 Hz)
  lever     base_link -> gps_link translation from /tf_static (nan if absent)
"""
import calendar
import math
import sys

import numpy as np

from .bagio import read_messages

TOPICS = ['/gps/navpvt', '/navrelposned', '/navcov', '/rxmrtcm', '/rtcm', '/nmea', '/navstate', '/navstatus',
          '/monhw', '/robotnik_base_control/odom', '/tf_static', '/imu/data']


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class _Bits:
    def __init__(self, data):
        self.v = int.from_bytes(bytes(data), 'big')
        self.n = 8 * len(data)
        self.pos = 0

    def u(self, k):
        out = (self.v >> (self.n - self.pos - k)) & ((1 << k) - 1)
        self.pos += k
        return out

    def s(self, k):
        x = self.u(k)
        return x - (1 << k) if x >> (k - 1) else x


def rtcm_header(frame):
    """RTCM3 frame (0xD3, 10 bits length, payload, CRC) -> (type, station, length, ARP ECEF or None)."""
    frame = bytes(frame)
    if len(frame) < 6 or frame[0] != 0xD3:
        return None
    length = ((frame[1] & 0x03) << 8) | frame[2]
    payload = frame[3:3 + length]
    if len(payload) < 3:
        return None
    b = _Bits(payload)
    mtype = b.u(12)
    station = b.u(12)
    arp = None
    if mtype in (1005, 1006) and len(payload) >= 19:
        b.u(6)                       # ITRF realization year
        b.u(4)                       # GPS, GLONASS, Galileo, reference station indicators
        x = b.s(38) * 1e-4
        b.u(2)
        y = b.s(38) * 1e-4
        b.u(2)
        z = b.s(38) * 1e-4
        arp = (x, y, z)              # the ARP (1006 adds the antenna height above the marker: not needed)
    return mtype, station, length, arp


def _gga(sentence):
    f = sentence.split('*')[0].split(',')
    if len(f) < 15 or not f[0].endswith('GGA'):
        return None
    num = lambda s: float(s) if s not in ('', None) else math.nan  # noqa: E731
    return [num(f[6]), num(f[7]), num(f[8]), num(f[13]), num(f[14])]


def extract(bag):
    pvt, rel, cov, rxm, rtcm, gga, sat_ep, sat, status, hw, odom, imu = ([] for _ in range(12))
    n_imu = 0
    arp = {}
    lever = [math.nan] * 3
    for topic, t, m in read_messages(bag, TOPICS):
        rt = t * 1e-9
        if topic == '/gps/navpvt':
            utc = calendar.timegm((m.year, m.month, m.day, m.hour, m.min, m.sec)) + m.nano * 1e-9
            pvt.append([rt, utc, m.i_tow * 1e-3, m.lat * 1e-7, m.lon * 1e-7, m.height * 1e-3, m.h_msl * 1e-3,
                        m.h_acc * 1e-3, m.v_acc * 1e-3, m.num_sv, m.p_dop * 0.01, m.fix_type, m.flags,
                        (m.flags >> 6) & 3, (m.flags >> 1) & 1, m.vel_n * 1e-3, m.vel_e * 1e-3, m.vel_d * 1e-3,
                        m.g_speed * 1e-3])
        elif topic == '/navrelposned':
            rel.append([rt, m.i_tow * 1e-3,
                        m.rel_pos_n * 1e-2 + m.rel_pos_hpn * 1e-4, m.rel_pos_e * 1e-2 + m.rel_pos_hpe * 1e-4,
                        m.rel_pos_d * 1e-2 + m.rel_pos_hpd * 1e-4, m.rel_pos_length * 1e-2 + m.rel_pos_hp_length * 1e-4,
                        m.acc_n * 1e-4, m.acc_e * 1e-4, m.acc_d * 1e-4, m.flags, (m.flags >> 3) & 3,
                        m.ref_station_id, (m.flags >> 6) & 1, (m.flags >> 7) & 1])
        elif topic == '/navcov':
            cov.append([rt, m.i_tow * 1e-3, m.pos_cov_nn, m.pos_cov_ne, m.pos_cov_nd, m.pos_cov_ee, m.pos_cov_ed,
                        m.pos_cov_dd])
        elif topic == '/rxmrtcm':
            rxm.append([rt, m.msg_type, m.ref_station, m.flags & 1, (m.flags >> 1) & 3])
        elif topic == '/rtcm':
            h = rtcm_header(m.message)
            if h is not None:
                rtcm.append([rt, stamp(m.header), h[0], h[1], h[2]])
                if h[3] is not None:
                    arp[(h[0], h[1], h[3])] = 1
        elif topic == '/nmea':
            g = _gga(m.sentence.strip())
            if g is not None:
                gga.append([rt, stamp(m.header)] + g)
        elif topic == '/navstate':
            k = len(sat_ep)
            sat_ep.append([rt, m.i_tow * 1e-3, m.num_svs])
            for s in m.sv:
                sat.append([k, s.gnss_id, s.sv_id, s.cno, s.elev, s.azim, s.pr_res * 0.1, s.flags])
        elif topic == '/navstatus':
            status.append([rt, m.i_tow * 1e-3, m.gps_fix, m.flags, m.fix_stat, m.flags2, m.ttff * 1e-3,
                           m.msss * 1e-3])
        elif topic == '/monhw':
            hw.append([rt, m.jam_ind, m.agc_cnt, m.noise_per_ms, m.flags])
        elif topic == '/robotnik_base_control/odom':
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            odom.append([rt, m.pose.pose.position.x, m.pose.pose.position.y, yaw, m.twist.twist.linear.x,
                         m.twist.twist.angular.z])
        elif topic == '/imu/data':
            n_imu += 1
            if n_imu % 5 == 0:
                q = m.orientation
                imu.append([rt, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                            m.angular_velocity.z])
        elif topic == '/tf_static':
            for tr in m.transforms:
                if tr.child_frame_id.endswith('gps_link'):
                    v = tr.transform.translation
                    lever = [v.x, v.y, v.z]
    a = lambda x, n: np.array(x, float).reshape(-1, n)  # noqa: E731
    return dict(pvt=a(pvt, 19), relpos=a(rel, 14), cov=a(cov, 8), rxm=a(rxm, 5), rtcm=a(rtcm, 5),
                arp=a([(k[0], k[1], *k[2]) for k in arp], 5), gga=a(gga, 7), sat_epoch=a(sat_ep, 3),
                sat=a(sat, 8), status=a(status, 8), hw=a(hw, 5), odom=a(odom, 6), imu=a(imu, 3),
                lever=np.array(lever, float))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print(__doc__)
        return 2
    d = extract(argv[0])
    np.savez_compressed(argv[1], **d)
    print(argv[1], {k: v.shape for k, v in d.items()})
    return 0


if __name__ == '__main__':
    sys.exit(main())
