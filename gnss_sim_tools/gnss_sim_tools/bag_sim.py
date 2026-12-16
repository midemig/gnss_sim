"""Write a new bag with the simulated GNSS added to (or replacing) the recorded one.

    python -m gnss_sim_tools.bag_sim <in bag> <out bag dir> --gt urjc:gi1 [--replace /gps/fix] [--exclude '/zed2/.*']
    python -m gnss_sim_tools.bag_sim <in bag> <out> --gt traj.tum --lever -0.24 0.095 0.383 --t0 <POSIX of t=0>

Ground truth: 'urjc:<seq>' (reference trajectory of the URJC recordings) or a TUM file (t x y z qx qy qz qw of the
robot base in the scene frame; t + --t0 = POSIX time). Simulated epochs: the stamps of the original fix topic
(--fix-topic) when present, else --rate Hz along the trajectory. Output (mcap): every input topic not excluded,
plus /gnss_sim/fix (sensor_msgs/NavSatFix, covariance as configured), /gnss_sim/satellites
(diagnostic_msgs/DiagnosticArray) and /gnss_sim/truth (geometry_msgs/PointStamped, scene frame). With --replace
TOPIC the simulated fix is written on TOPIC instead and the recorded one is dropped.
"""
import argparse
import os

import numpy as np

from gnss_sim_core.config import load_config
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.receiver import PATH_NAMES
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator

from . import phase1, urjc
from .bagio import _register, _typestore, read_raw


def load_truth(spec, lever, t0):
    if spec.startswith('urjc:'):
        seq = spec[5:]
        gn = urjc.load_gnss(seq)
        gt = urjc.load_gt(seq, float(gn['first_scan']))
        return gt['t'], gt['xy_world'], np.unwrap(gt['yaw_world']), gn['lever'] if lever is None else lever
    a = np.loadtxt(spec)
    qx, qy, qz, qw = a[:, 4:8].T
    yaw = np.unwrap(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return a[:, 0] + t0, a[:, 1:3], yaw, np.asarray(lever if lever is not None else [0, 0, 0], float)


def to_msgs(store, m, stamp_ns, frame_id, rx, scene_frame, fo=None):
    from rosbags.typesys.stores.ros2_jazzy import (builtin_interfaces__msg__Time as Time,
                                                   diagnostic_msgs__msg__DiagnosticArray as DA,
                                                   diagnostic_msgs__msg__DiagnosticStatus as DS,
                                                   diagnostic_msgs__msg__KeyValue as KV,
                                                   geometry_msgs__msg__Point as Pt,
                                                   geometry_msgs__msg__PointStamped as PS,
                                                   sensor_msgs__msg__NavSatFix as Fix,
                                                   sensor_msgs__msg__NavSatStatus as St,
                                                   std_msgs__msg__Header as H)
    t = Time(sec=int(stamp_ns // 10 ** 9), nanosec=int(stamp_ns % 10 ** 9))
    s = m.solution
    ok, enu, cov = (fo.ok, fo.enu, fo.cov_enu) if fo is not None else (s.ok, s.enu, s.cov_reported)
    if ok:
        lat, lon, h = m_frame.enu2geodetic(enu)
        cov = np.asarray(cov, float).ravel()
        status = St(status=0, service=3)
    else:
        lat = lon = h = np.nan
        cov = np.zeros(9)
        status = St(status=-1, service=3)
    fix = Fix(header=H(stamp=t, frame_id=frame_id), status=status, latitude=float(lat), longitude=float(lon),
              altitude=float(h), position_covariance=cov.astype(np.float64), position_covariance_type=3)
    sts = [DS(level=0, name='gnss_sim/summary', message='%d used' % s.n_used, hardware_id='gnss_sim',
              values=[KV(key='n_used', value=str(s.n_used))])]
    for i in np.flatnonzero(m.epoch.el > 0):
        sts.append(DS(level=0 if m.used[i] else 1, name='gnss_sim/%s' % m.epoch.prn[i],
                      message=PATH_NAMES[int(m.path[i])], hardware_id='gnss_sim',
                      values=[KV(key='azimuth_deg', value='%.2f' % m.epoch.az[i]),
                              KV(key='elevation_deg', value='%.2f' % m.epoch.el[i]),
                              KV(key='cn0_dbhz', value='%.1f' % m.cn0[i]),
                              KV(key='code_error_m', value='%.3f' % m.code_error_m[i]),
                              KV(key='used', value=str(bool(m.used[i])).lower())]))
    diag = DA(header=H(stamp=t, frame_id=scene_frame), status=sts)
    truth = PS(header=H(stamp=t, frame_id=scene_frame), point=Pt(x=float(rx[0]), y=float(rx[1]), z=float(rx[2])))
    return fix, diag, truth


m_frame = None


def main(argv=None):
    global m_frame
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--gt', required=True)
    ap.add_argument('--config', default=os.path.join(urjc.REPO, 'config', 'urjc_validation.yaml'))
    ap.add_argument('--scene', default=os.path.join(urjc.DATA, 'urjc_scene_v2.npz'))
    ap.add_argument('--lever', nargs=3, type=float)
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--fix-topic', default='/gps/fix')
    ap.add_argument('--replace')
    ap.add_argument('--exclude', default=None, help="regex of topics not copied, e.g. '/zed2/.*'")
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--scene-frame', default='world')
    a = ap.parse_args(argv)
    from rosbags.rosbag2 import Writer
    from rosbags.rosbag2.enums import StoragePlugin
    cfg = load_config(a.config)
    scene = Scene.load_npz(a.scene)
    be = make_backend(scene, cfg['visibility']['ray_backend'])
    sim = GnssSimulator(cfg, scene=scene, backend=be)
    m_frame = sim.frame
    tt, xy, yaw, lever = load_truth(a.gt, a.lever, a.t0)
    store = _typestore()
    # pass 1: epochs = stamps of the recorded fixes (header stamp, log time)
    epochs = []
    from .bagio import read_messages
    for topic, log, msg in read_messages(a.bag, [a.fix_topic]):
        epochs.append((msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec, log, msg.header.frame_id))
    if not epochs:
        ts = np.arange(tt[0], tt[-1], 1.0 / a.rate)
        epochs = [(int(t * 1e9), int(t * 1e9), 'gps_link') for t in ts]
    sims = []
    from gnss_sim_core.navfilter import ReceiverFilter
    rf = ReceiverFilter(sim) if cfg['receiver']['navigation_filter']['enabled'] else None

    def antenna(t):
        g = dict(xy_world=np.c_[np.interp(t, tt, xy[:, 0]), np.interp(t, tt, xy[:, 1])],
                 yaw_world=np.atleast_1d(np.interp(t, tt, yaw)))
        return urjc.antenna_xy(g, lever)
    for st, log, fid in epochs:
        t = st * 1e-9
        if t < tt[0] or t > tt[-1]:
            continue
        g = dict(xy_world=np.c_[np.interp(t, tt, xy[:, 0]), np.interp(t, tt, xy[:, 1])],
                 yaw_world=np.array([np.interp(t, tt, yaw)]))
        axy = urjc.antenna_xy(g, lever)
        z = phase1.ground_height(be, scene, axy)
        rx = np.r_[axy[0], z[0] + lever[2]]
        if rf is not None:
            v = np.r_[(antenna(t + 0.25) - antenna(t - 0.25))[0] / 0.5, 0.0]
            m, fo = rf.step(t, rx, v, ground_z=z[0])
        else:
            m, fo = sim.measure(t, rx, ground_z=z[0]), None
        sims.append((log, st, fid, rx, m, fo))
    print('%d simulated epochs, fix in %d' % (len(sims), sum((s[5].ok if s[5] is not None else s[4].solution.ok)
                                                             for s in sims)))
    out_fix = a.replace or '/gnss_sim/fix'
    with Writer(a.out, version=9, storage_plugin=StoragePlugin.MCAP) as w:
        conns = {}
        for topic, mtype, mdef, log, data in read_raw(a.bag, exclude=a.exclude):
            if a.replace and topic == a.replace:
                continue
            if topic not in conns:
                _register(store, mtype, mdef)
                conns[topic] = w.add_connection(topic, mtype, typestore=store)
            w.write(conns[topic], log, data)
        cf = w.add_connection(out_fix, 'sensor_msgs/msg/NavSatFix', typestore=store)
        cd = w.add_connection('/gnss_sim/satellites', 'diagnostic_msgs/msg/DiagnosticArray', typestore=store)
        ct = w.add_connection('/gnss_sim/truth', 'geometry_msgs/msg/PointStamped', typestore=store)
        for log, st, fid, rx, m, fo in sims:
            fix, diag, truth = to_msgs(store, m, st, fid, rx, a.scene_frame, fo)
            w.write(cf, log, store.serialize_cdr(fix, 'sensor_msgs/msg/NavSatFix'))
            w.write(cd, log, store.serialize_cdr(diag, 'diagnostic_msgs/msg/DiagnosticArray'))
            w.write(ct, log, store.serialize_cdr(truth, 'geometry_msgs/msg/PointStamped'))
    print('written', a.out)


if __name__ == '__main__':
    main()
