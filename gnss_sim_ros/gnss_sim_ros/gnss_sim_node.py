"""gnss_sim_node: simulated GNSS from the robot pose, for any simulator or bag replay (no Gazebo dependency).

Input (parameter ``pose_source``):
  - 'tf': looks up ``antenna_frame`` in ``scene_frame`` at ``rate`` Hz (stamp: the TF's)
  - 'pose': subscribes to ``~/pose`` (geometry_msgs/PoseStamped in ``scene_frame``); the antenna is the pose's
    position plus ``antenna_offset`` rotated by its orientation
Time: the message/TF stamp (sim time when use_sim_time) + ``time_offset_s`` (e.g. to replay at the recording's
date) is taken as UTC and converted to GPS time with the leap second table.

Output (phase 1):
  ~/satellites  diagnostic_msgs/DiagnosticArray: one status per satellite above min_elevation (az, el, state,
                foliage length, nominal C/N0, usable) and a summary status (usable count, GDOP/PDOP/HDOP/VDOP)
  ~/truth       geometry_msgs/PointStamped: the antenna position used (scene frame), for debugging
The NavSatFix with the simulated receiver's solution and covariance comes with phase 2 (receiver model).
"""

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node

from gnss_sim_core.config import load_config
from gnss_sim_core.scene import Scene
from gnss_sim_core.simulator import GnssSimulator
from gnss_sim_core.visibility import STATE_NAMES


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
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = load_config(g('config') or None)
        scene = Scene.load_npz(g('scene')) if g('scene') else None
        self.sim = GnssSimulator(cfg, scene=scene)
        self.scene_frame = g('scene_frame')
        self.antenna_frame = g('antenna_frame')
        self.offset = np.array(g('antenna_offset'), float)
        self.time_offset = float(g('time_offset_s'))
        self.pub_sats = self.create_publisher(DiagnosticArray, '~/satellites', 10)
        self.pub_truth = self.create_publisher(PointStamped, '~/truth', 10)
        if g('pose_source') == 'pose':
            self.create_subscription(PoseStamped, '~/pose', self.on_pose, 10)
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

    def process(self, stamp, rx):
        t_unix = stamp.sec + stamp.nanosec * 1e-9 + self.time_offset
        r = self.sim.epoch(t_unix, rx)
        arr = DiagnosticArray()
        arr.header.stamp = stamp
        arr.header.frame_id = self.scene_frame
        summ = DiagnosticStatus(name='gnss_sim/summary', hardware_id='gnss_sim',
                                level=DiagnosticStatus.OK if r.n_usable >= 4 else DiagnosticStatus.WARN,
                                message='%d usable satellites' % r.n_usable)
        summ.values = [KeyValue(key=k, value='%.3f' % v) for k, v in r.dop.items() if k != 'n'] + \
            [KeyValue(key='usable', value=str(r.n_usable))]
        arr.status.append(summ)
        for row in r.table():
            st = DiagnosticStatus(name='gnss_sim/%s' % row['prn'], hardware_id='gnss_sim',
                                  level=DiagnosticStatus.OK if row['usable'] else DiagnosticStatus.WARN,
                                  message=STATE_NAMES[row['state']])
            st.values = [KeyValue(key='azimuth_deg', value='%.2f' % row['az']),
                         KeyValue(key='elevation_deg', value='%.2f' % row['el']),
                         KeyValue(key='foliage_m', value='%.2f' % row['foliage_m']),
                         KeyValue(key='cn0_nominal_dbhz', value='%.1f' % row['cn0_nominal']),
                         KeyValue(key='usable', value=str(row['usable']).lower())]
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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
