"""gnss_sim_node: simulated GNSS from the robot pose, for any simulator or bag replay (no Gazebo dependency).

Input (parameter ``pose_source``):
  - 'tf': looks up ``antenna_frame`` in ``scene_frame`` at ``rate`` Hz (stamp: the TF's)
  - 'pose': subscribes to ``~/pose`` (geometry_msgs/PoseStamped in ``scene_frame``); the antenna is the pose's
    position plus ``antenna_offset`` rotated by its orientation
  - 'odometry': subscribes to ``~/odom`` (nav_msgs/Odometry in ``scene_frame``, e.g. Gazebo's ground truth),
    antenna as for 'pose', at most ``rate`` Hz (by the message stamps)
seed (>= 0) replaces the configuration's seed and atmosphere.session_seed (one session per seed).
Time: the message/TF stamp (sim time when use_sim_time) is the UTC epoch; time_offset_s shifts it, and a clock
that is not a date (Gazebo starts at 0) is mapped to now (simtime.py). Ephemerides of that date are downloaded
automatically unless the configuration lists RINEX files.

Output:
  ~/fix         sensor_msgs/NavSatFix: the simulated receiver's fix. With receiver.navigation_filter.enabled (default)
                the output of its navigation filter (code smoothing, Doppler, EKF; covariance per
                navigation_filter.reported_covariance), else the epoch WLS (covariance per receiver.covariance);
                STATUS_NO_FIX when there is no valid solution. The antenna velocity for the Doppler is the finite
                difference of consecutive poses.
  ~/satellites  diagnostic_msgs/DiagnosticArray: one status per satellite above the horizon (az, el, visibility,
                path type, C/N0, code error, used) and a summary (used count, DOPs, solution error)
  ~/truth       geometry_msgs/PointStamped: the antenna position used (scene frame), for debugging
"""

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from rclpy.node import Node

from gnss_sim_core.config import load_config
from gnss_sim_core.navfilter import ReceiverFilter
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator
from gnss_sim_core.receiver import PATH_NAMES
from gnss_sim_core.visibility import STATE_NAMES

from .simtime import SimClock


def quat_rotate(q, v):
    x, y, z, w = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


class GnssSimNode(Node):
    def __init__(self):
        super().__init__('gnss_sim')
        p = self.declare_parameter
        p('config', '')
        p('scene', '')
        p('pose_source', 'tf')
        p('scene_frame', 'world')
        p('antenna_frame', 'gps_link')
        p('antenna_offset', [0.0, 0.0, 0.0])
        p('rate', 1.0)
        p('time_offset_s', 0.0)
        p('seed', -1)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        seed = int(g('seed'))
        cfg = load_config(g('config') or None,
                          {'seed': seed, 'atmosphere': {'session_seed': seed}} if seed >= 0 else None)
        scene = Scene.load_npz(g('scene')) if g('scene') else None
        self.sim = GnssSimulator(cfg, scene=scene)
        self.scene_frame = g('scene_frame')
        self.antenna_frame = g('antenna_frame')
        self.offset = np.array(g('antenna_offset'), float)
        self.clock = SimClock(self, g('time_offset_s'), cfg['session'].get('start_utc'))
        self.rf = ReceiverFilter(self.sim) if cfg['receiver']['navigation_filter']['enabled'] else None
        self.prev = None
        self.period = 1.0 / float(g('rate'))
        self.last_odom = None
        p('fix_frame', 'gps_link')
        self.fix_frame = self.get_parameter('fix_frame').value
        self.pub_fix = self.create_publisher(NavSatFix, '~/fix', 10)
        self.pub_sats = self.create_publisher(DiagnosticArray, '~/satellites', 10)
        self.pub_truth = self.create_publisher(PointStamped, '~/truth', 10)
        if g('pose_source') == 'pose':
            self.create_subscription(PoseStamped, '~/pose', self.on_pose, 10)
        elif g('pose_source') == 'odometry':
            self.create_subscription(Odometry, '~/odom', self.on_odom, 10)
        else:
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(1.0 / float(g('rate')), self.on_timer)
        self.get_logger().info('gnss_sim: %d satellites in the ephemerides, scene %s triangles' %
                               (len(self.sim.prns), len(scene) if scene is not None else 'none'))

    def on_timer(self):
        from rclpy.time import Time
        try:
            tf = self.tf_buffer.lookup_transform(self.scene_frame, self.antenna_frame, Time())
        except Exception as e:  # noqa: BLE001  (tf2 raises several exception types)
            self.get_logger().warn('no TF %s -> %s: %s' % (self.scene_frame, self.antenna_frame, e),
                                   throttle_duration_sec=5.0)
            return
        t = tf.transform.translation
        self.process(tf.header.stamp, np.array([t.x, t.y, t.z]))

    def on_pose(self, msg):
        q = msg.pose.orientation
        pos = msg.pose.position
        rx = np.array([pos.x, pos.y, pos.z]) + quat_rotate((q.x, q.y, q.z, q.w), self.offset)
        self.process(msg.header.stamp, rx)

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom is not None and self.last_odom <= t < self.last_odom + self.period - 1e-3:
            return
        self.last_odom = t
        q = msg.pose.pose.orientation
        pos = msg.pose.pose.position
        rx = np.array([pos.x, pos.y, pos.z]) + quat_rotate((q.x, q.y, q.z, q.w), self.offset)
        self.process(msg.header.stamp, rx)

    def process(self, stamp, rx):
        t_unix = self.clock.unix(stamp.sec + stamp.nanosec * 1e-9)
        if self.rf is not None:
            vel = np.zeros(3)
            if self.prev is not None and 0 < t_unix - self.prev[0] < 5.0:
                vel = (rx - self.prev[1]) / (t_unix - self.prev[0])
            elif self.prev is not None and t_unix <= self.prev[0]:
                self.rf = ReceiverFilter(self.sim)             # time jumped back (bag loop): restart
            self.prev = (t_unix, np.asarray(rx, float))
            m, fo = self.rf.step(t_unix, rx, vel)
            sol = m.solution
            ok, enu, cov, err = fo.ok, fo.enu, fo.cov_enu, fo.error_enu
        else:
            m = self.sim.measure(t_unix, rx)
            sol = m.solution
            ok, enu, cov, err = sol.ok, sol.enu, sol.cov_reported, sol.error_enu
        r = m.epoch
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = self.fix_frame
        fix.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS | NavSatStatus.SERVICE_GALILEO
        if ok:
            lat, lon, h = self.sim.frame.enu2geodetic(enu)
            fix.latitude, fix.longitude, fix.altitude = float(lat), float(lon), float(h)
            fix.position_covariance = [float(v) for v in np.asarray(cov).ravel()]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN
            fix.status.status = NavSatStatus.STATUS_FIX
        else:
            fix.latitude = fix.longitude = fix.altitude = float('nan')
            fix.status.status = NavSatStatus.STATUS_NO_FIX
        self.pub_fix.publish(fix)
        arr = DiagnosticArray()
        arr.header.stamp = stamp
        arr.header.frame_id = self.scene_frame
        summ = DiagnosticStatus(name='gnss_sim/summary', hardware_id='gnss_sim',
                                level=DiagnosticStatus.OK if ok else DiagnosticStatus.WARN,
                                message='%d satellites used' % sol.n_used)
        summ.values = [KeyValue(key=k, value='%.3f' % v) for k, v in r.dop.items() if k != 'n'] + \
            [KeyValue(key='used', value=str(sol.n_used)),
             KeyValue(key='error_east_m', value='%.3f' % err[0]),
             KeyValue(key='error_north_m', value='%.3f' % err[1]),
             KeyValue(key='error_up_m', value='%.3f' % err[2])]
        arr.status.append(summ)
        for i in np.flatnonzero(r.el > 0):
            st = DiagnosticStatus(name='gnss_sim/%s' % r.prn[i], hardware_id='gnss_sim',
                                  level=DiagnosticStatus.OK if m.used[i] else DiagnosticStatus.WARN,
                                  message=PATH_NAMES[int(m.path[i])])
            st.values = [KeyValue(key='azimuth_deg', value='%.2f' % r.az[i]),
                         KeyValue(key='elevation_deg', value='%.2f' % r.el[i]),
                         KeyValue(key='visibility', value=STATE_NAMES[int(r.state[i])]),
                         KeyValue(key='foliage_m', value='%.2f' % r.foliage_m[i]),
                         KeyValue(key='cn0_dbhz', value='%.1f' % m.cn0[i]),
                         KeyValue(key='code_error_m', value='%.3f' % m.code_error_m[i]),
                         KeyValue(key='used', value=str(bool(m.used[i])).lower())]
            arr.status.append(st)
        self.pub_sats.publish(arr)
        pt = PointStamped()
        pt.header = arr.header
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in rx)
        self.pub_truth.publish(pt)


def main(args=None):
    rclpy.init(args=args)
    node = GnssSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001  (context already shut down by the launch's SIGINT)
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
