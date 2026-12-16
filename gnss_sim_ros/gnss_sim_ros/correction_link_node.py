"""correction_link: the path of the RTCM corrections from the base to the rover, between the source (ntrip_client
or the simulated base's ~/rtcm) and the receiver driver's /rtcm. Each message is delivered, delayed or lost
according to the link model and the rover position (TF scene_frame -> antenna_frame).

mode 'internet' (NTRIP over a mobile network):
  latency_mean_s + |N(0, latency_jitter_s)|, random loss loss_probability, and no coverage inside the
  outage zones (polygons in the scene frame, outage_polygons: [x1, y1, x2, y2, ...] per zone) or, with
  indoor_outage, wherever the scene roofs the antenna (a crude stand-in for indoor / tunnel loss of signal);
mode 'radio' (UHF/ISM modem from the base, e.g. 433/868/915 MHz):
  received power = tx_power + tx_gain + rx_gain - (FSPL(1 m) + 10 n log10(d)) - obstruction - foliage
  obstruction: the straight base->rover path ray cast in the scene, each opaque surface with its ITU-R P.2040 slab
  loss at freq_mhz; foliage with Weissberger at freq_mhz; a message is received when power + N(0, shadowing_db)
  >= sensitivity_dbm; d is the 3D base-rover distance;
mode 'none': pass-through.
outage_windows: [t1, t2, ...] pairs of seconds since start with the link cut (tests: a tunnel at a known time).
Publishes ~/status (diagnostic_msgs/DiagnosticArray): mode, distance, received power / margin, delivered, lost.
"""
import heapq

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from gnss_sim_core.config import load_config
from gnss_sim_core.frames import LocalFrame
from gnss_sim_core.links import InternetLink, PassLink, RadioLink
from gnss_sim_core.raycast import make_backend
from gnss_sim_core.scene import Scene


class CorrectionLinkNode(Node):
    def __init__(self):
        super().__init__('correction_link')
        p = self.declare_parameter
        p('mode', 'internet')
        p('input_topic', '/ntrip_client/rtcm')
        p('input_type', 'rtcm_msgs')           # rtcm_msgs | mavros_msgs
        p('output_topic', '/rtcm')
        p('config', '')
        p('scene', '')
        p('scene_frame', 'world')
        p('antenna_frame', 'gps_link')
        p('seed', 0)
        # internet
        p('latency_mean_s', 0.3)
        p('latency_jitter_s', 0.1)
        p('loss_probability', 0.01)
        p('outage_polygons', [0.0])
        p('indoor_outage', True)
        # radio
        p('base_lat', 40.2889)
        p('base_lon', -3.8195)
        p('base_h', 735.0)
        p('base_antenna_height_m', 2.0)
        p('freq_mhz', 868.0)
        p('tx_power_dbm', 27.0)
        p('tx_gain_dbi', 2.0)
        p('rx_gain_dbi', 2.0)
        p('path_loss_exponent', 2.7)
        p('sensitivity_dbm', -110.0)
        p('shadowing_db', 4.0)
        p('radio_latency_s', 0.05)
        p('outage_windows', [0.0])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.par = {k: g(k) for k in ('mode', 'latency_mean_s', 'latency_jitter_s', 'loss_probability',
                                      'indoor_outage', 'base_antenna_height_m', 'freq_mhz', 'tx_power_dbm',
                                      'tx_gain_dbi', 'rx_gain_dbi', 'path_loss_exponent', 'sensitivity_dbm',
                                      'shadowing_db', 'radio_latency_s')}
        self.rng = np.random.default_rng(g('seed'))
        poly = list(g('outage_polygons'))
        self.polys = [np.array(z, float).reshape(-1, 2) for z in self._split(poly)] if len(poly) >= 6 else []
        w = list(g('outage_windows'))
        self.windows = [(w[i], w[i + 1]) for i in range(0, len(w) - 1, 2)] if len(w) >= 2 else []
        cfg = load_config(g('config') or None)
        self.frame = LocalFrame(cfg['origin']['lat'], cfg['origin']['lon'], cfg['origin']['h'])
        self.base = self.frame.geodetic2enu(g('base_lat'), g('base_lon'), g('base_h')) + \
            np.array([0, 0, self.par['base_antenna_height_m']])
        self.scene = Scene.load_npz(g('scene')) if g('scene') else None
        self.backend = make_backend(self.scene) if self.scene is not None else None
        p_ = self.par
        if p_['mode'] == 'internet':
            self.link = InternetLink(p_['latency_mean_s'], p_['latency_jitter_s'], p_['loss_probability'], self.polys,
                                     p_['indoor_outage'], self.backend, outage_windows=self.windows, seed=g('seed'))
        elif p_['mode'] == 'radio':
            self.link = RadioLink(self.base, p_['freq_mhz'], p_['tx_power_dbm'], p_['tx_gain_dbi'], p_['rx_gain_dbi'],
                                  p_['path_loss_exponent'], p_['sensitivity_dbm'], p_['shadowing_db'],
                                  p_['radio_latency_s'], self.backend, cfg['materials'], outage_windows=self.windows,
                                  seed=g('seed'))
        else:
            self.link = PassLink(outage_windows=self.windows, seed=g('seed'))
        if g('input_type') == 'mavros_msgs':
            from mavros_msgs.msg import RTCM as InMsg
        else:
            from rtcm_msgs.msg import Message as InMsg
        from rtcm_msgs.msg import Message
        self.Out = Message
        self.in_type = g('input_type')
        self.pub = self.create_publisher(Message, g('output_topic'), 10)
        self.create_subscription(InMsg, g('input_topic'), self.on_msg, 50)
        self.pub_status = self.create_publisher(DiagnosticArray, '~/status', 10)
        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scene_frame, self.antenna_frame = g('scene_frame'), g('antenna_frame')
        self.queue = []
        self.seq = 0
        self.stats = dict(delivered=0, lost=0)
        self.last = {}
        self.create_timer(0.01, self.flush)
        self.get_logger().info('correction link mode %s: %s -> %s' % (self.par['mode'], g('input_topic'),
                                                                     g('output_topic')))

    @staticmethod
    def _split(flat):
        # zones separated by NaN
        out, cur = [], []
        for v in flat:
            if v != v:
                if cur:
                    out.append(cur)
                cur = []
            else:
                cur.append(v)
        if cur:
            out.append(cur)
        return out

    def rover(self):
        from rclpy.time import Time
        try:
            tf = self.tf_buffer.lookup_transform(self.scene_frame, self.antenna_frame, Time())
        except Exception:  # noqa: BLE001
            return None
        t = tf.transform.translation
        return np.array([t.x, t.y, t.z])

    def on_msg(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        data = list(msg.data if self.in_type == 'mavros_msgs' else msg.message)
        rx = self.rover()
        ok, delay, info = self.link.decide(now, rx)
        if ok:
            self.seq += 1
            heapq.heappush(self.queue, (now + delay, self.seq, data))
            self.stats['delivered'] += 1
        else:
            self.stats['lost'] += 1
        self.last = info
        self.publish_status(rx)

    def flush(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and self.queue[0][0] <= now:
            _, _, data = heapq.heappop(self.queue)
            m = self.Out()
            m.header.stamp = self.get_clock().now().to_msg()
            m.message = data
            self.pub.publish(m)

    def publish_status(self, rx):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus(name='correction_link', hardware_id=self.par['mode'],
                              level=DiagnosticStatus.WARN if 'cause' in self.last else DiagnosticStatus.OK,
                              message=self.last.get('cause', 'delivered'))
        vals = dict(self.stats)
        vals.update({k: round(v, 2) for k, v in self.last.items() if isinstance(v, float)})
        if rx is not None:
            vals['distance_to_base_m'] = round(float(np.linalg.norm(rx - self.base)), 1)
        st.values = [KeyValue(key=k, value=str(v)) for k, v in vals.items()]
        arr.status.append(st)
        self.pub_status.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CorrectionLinkNode()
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
