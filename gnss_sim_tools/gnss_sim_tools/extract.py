"""Extract the GNSS data of a bag into a small npz (so that validation does not need the 10-20 GB bags).

    python -m gnss_sim_tools.extract <bag dir> <out.npz>

Content: NAV-PVT (receiver time and solution), NavSatFix, NAV-COV, every NMEA sentence with its stamp, the
antenna lever arm from /tf_static and the stamp of the first lidar scan (time base of the reference trajectory).
"""
import calendar
import sys

import numpy as np

from .bagio import read_messages

TOPICS = ['/gps/navpvt', '/gps/fix', '/navcov', '/nmea', '/tf_static', '/front_laser/points']


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def extract(bag):
    pvt, fix, cov, nmea = [], [], [], []
    lever = None
    first_scan = None
    for topic, t, m in read_messages(bag, TOPICS):
        rt = t * 1e-9
        if topic == '/gps/navpvt':
            utc = calendar.timegm((m.year, m.month, m.day, m.hour, m.min, m.sec)) + m.nano * 1e-9
            pvt.append([rt, utc, m.i_tow * 1e-3, m.lat * 1e-7, m.lon * 1e-7, m.height * 1e-3, m.h_msl * 1e-3,
                        m.h_acc * 1e-3, m.v_acc * 1e-3, m.num_sv, m.p_dop * 0.01, m.fix_type, m.flags, m.valid,
                        m.t_acc * 1e-9, m.vel_n * 1e-3, m.vel_e * 1e-3, m.g_speed * 1e-3])
        elif topic == '/gps/fix':
            fix.append([rt, stamp(m.header), m.status.status, m.latitude, m.longitude, m.altitude,
                        *m.position_covariance])
        elif topic == '/navcov':
            cov.append([rt, m.i_tow * 1e-3, m.pos_cov_nn, m.pos_cov_ne, m.pos_cov_nd, m.pos_cov_ee, m.pos_cov_ed,
                        m.pos_cov_dd])
        elif topic == '/nmea':
            nmea.append((rt, stamp(m.header), m.sentence.strip()))
        elif topic == '/tf_static' and lever is None:
            tf = {tr.child_frame_id: (tr.header.frame_id, tr.transform.translation) for tr in m.transforms}
            if 'gps_link' in tf and 'base_link' in tf:
                g, b = tf['gps_link'][1], tf['base_link'][1]
                lever = [g.x + b.x, g.y + b.y, g.z + b.z]          # gps_link in base_footprint (no rotations)
        elif topic == '/front_laser/points' and first_scan is None:
            first_scan = stamp(m.header)
    return dict(
        pvt=np.array(pvt), pvt_cols=np.array('recv utc itow lat lon height hmsl hacc vacc numsv pdop fix flags '
                                             'valid tacc veln vele gspeed'.split()),
        fix=np.array(fix), cov=np.array(cov), nmea_t=np.array([n[0] for n in nmea]),
        nmea_stamp=np.array([n[1] for n in nmea]), nmea=np.array([n[2] for n in nmea]),
        lever=np.array(lever if lever else [np.nan] * 3), first_scan=np.array(first_scan or np.nan))


def main(argv=None):
    argv = argv or sys.argv[1:]
    d = extract(argv[0])
    np.savez_compressed(argv[1], **d)
    print('%s: %d PVT, %d fix, %d NMEA, lever %s, first scan %.3f' % (argv[0], len(d['pvt']), len(d['fix']),
                                                                       len(d['nmea']), d['lever'], d['first_scan']))


if __name__ == '__main__':
    main()
