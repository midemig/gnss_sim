"""ublox_emulator: the simulated receiver as a u-blox ZED-F9P on a (pseudo) serial port, so that the real ROS
driver (KumarRobotics ublox_gps) and the robot's own launch file can be used unchanged.

  ros2 run gnss_sim_ros ublox_emulator --ros-args -p config:=<yaml> -p scene:=<npz> -p device_link:=/tmp/ttyGNSS_SIM
  ros2 launch robot_bringup ardusimple.launch.py device:=/tmp/ttyGNSS_SIM          # the robot's driver launch

- creates a pseudo terminal and a symlink at device_link (a TCP server instead with tcp_port > 0: driver
  device tcp://localhost:<port>);
- answers the driver (MON-VER, CFG-PRT, CFG-GNSS polls, ACK of every configuration message) and applies what the
  driver configures (rate, dynamic model, elevation mask, constellations, DGNSS mode, output messages);
- RTCM3 written by the driver (/rtcm from an NTRIP client or the correction link) feeds the RTK model;
- the antenna pose comes from TF (scene_frame -> antenna_frame) or ~/pose (PoseStamped, + antenna_offset);
  epochs follow the ROS clock (use_sim_time with Gazebo or bag replay) at the configured navigation rate; a ROS
  clock that is not a date (Gazebo starts at 0) is mapped to now (simtime.py), and the ephemerides of the simulated
  date are downloaded automatically unless the configuration lists RINEX files.
Debug outputs: ~/truth (antenna position), ~/state (RTK state, error, correction age, baseline) as
diagnostic_msgs/DiagnosticArray.
"""
import os
import pty
import select
import socket
import termios
import threading
import tty

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node

from gnss_sim_core.config import load_config
from gnss_sim_core.receiver_emulator import ZedF9pEmulator
from gnss_sim_core.rtk import STATE_NAMES
from gnss_sim_core.scene import Scene

from .gnss_sim_node import quat_rotate
from .simtime import SimClock


class Transport:
    def write(self, data):
        raise NotImplementedError


class PtyTransport(Transport):
    def __init__(self, link):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        attrs = termios.tcgetattr(slave)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        self.slave_name = os.ttyname(slave)
        self._slave = slave                     # keep it open: the master stays valid while the driver reconnects
        os.set_blocking(self.master, False)
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(self.slave_name, link)
        self.link = link

    def read(self, timeout):
        r, _, _ = select.select([self.master], [], [], timeout)
        if r:
            try:
                return os.read(self.master, 4096)
            except OSError:
                return b''
        return b''

    def write(self, data):
        try:
            os.write(self.master, data)
        except (BlockingIOError, OSError):
            pass

    def close(self):
        if os.path.islink(self.link):
            os.remove(self.link)


class TcpTransport(Transport):
    def __init__(self, port):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('0.0.0.0', port))
        self.srv.listen(1)
        self.conn = None

    def read(self, timeout):
        socks = [self.srv] + ([self.conn] if self.conn else [])
        r, _, _ = select.select(socks, [], [], timeout)
        if self.srv in r:
            self.conn, _ = self.srv.accept()
            return b''
        if self.conn in r:
            d = self.conn.recv(4096)
            if not d:
                self.conn = None
            return d
        return b''

    def write(self, data):
        if self.conn:
            try:
                self.conn.sendall(data)
            except OSError:
                self.conn = None

    def close(self):
        self.srv.close()


class UbloxEmulatorNode(Node):
    def __init__(self):
        super().__init__('ublox_emulator')
        p = self.declare_parameter
        p('config', '')
        p('scene', '')
        p('device_link', '/tmp/ttyGNSS_SIM')
        p('tcp_port', 0)
        p('pose_source', 'tf')
        p('scene_frame', 'world')
        p('antenna_frame', 'gps_link')
        p('antenna_offset', [0.0, 0.0, 0.0])
        p('time_offset_s', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = load_config(g('config') or None)
        cfg['constellations'] = ['G', 'R', 'E', 'C', 'J']       # what a ZED-F9P can track; the driver selects
        scene = Scene.load_npz(g('scene')) if g('scene') else None
        self.emu = ZedF9pEmulator(cfg, scene=scene)
        self.scene_frame, self.antenna_frame = g('scene_frame'), g('antenna_frame')
        self.offset = np.array(g('antenna_offset'), float)
        self.clock = SimClock(self, g('time_offset_s'), cfg['session'].get('start_utc'))
        self.tr = TcpTransport(g('tcp_port')) if g('tcp_port') > 0 else PtyTransport(g('device_link'))
        self.pose = None
        self.prev = None
        self.next_epoch = None
        self.pub_truth = self.create_publisher(PointStamped, '~/truth', 10)
        self.pub_state = self.create_publisher(DiagnosticArray, '~/state', 10)
        from rclpy.qos import DurabilityPolicy, QoSProfile
        self.create_subscription(DiagnosticArray, '/ntrip_caster/truth', self.on_base_truth,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if g('pose_source') == 'pose':
            self.create_subscription(PoseStamped, '~/pose', self.on_pose, 10)
        else:
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.create_timer(0.02, self.tick)
        where = 'tcp port %d' % g('tcp_port') if g('tcp_port') > 0 else '%s -> %s' % (self.tr.link, self.tr.slave_name)
        self.get_logger().info('ZED-F9P emulator on %s' % where)

    def read_loop(self):
        while self.running:
            data = self.tr.read(0.05)
            if data:
                now = self.get_clock().now().nanoseconds * 1e-9
                ans = self.emu.handle_input(data, now)
                if ans:
                    self.tr.write(ans)
                while self.emu.log:
                    self.get_logger().info('driver configured: %s' % self.emu.log.pop(0))

    def on_base_truth(self, msg):
        v = {kv.key: float(kv.value) for kv in msg.status[0].values}
        with self.emu.lock:
            self.emu.base_offset_enu = np.array([v['offset_e_m'], v['offset_n_m'], v['offset_u_m']])
            self.emu.base_code_sigma_m = v['code_sigma_m']

    def on_pose(self, msg):
        q = msg.pose.orientation
        pos = msg.pose.position
        self.pose = np.array([pos.x, pos.y, pos.z]) + quat_rotate((q.x, q.y, q.z, q.w), self.offset)

    def current_pose(self):
        if hasattr(self, 'tf_buffer'):
            from rclpy.time import Time
            try:
                tf = self.tf_buffer.lookup_transform(self.scene_frame, self.antenna_frame, Time())
            except Exception:  # noqa: BLE001
                return None
            t = tf.transform.translation
            return np.array([t.x, t.y, t.z])
        return self.pose

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0:
            return
        per = self.emu.period_s()
        if self.next_epoch is None or now < self.next_epoch - 10 * per:          # start or clock jumped back
            self.next_epoch = np.ceil(now / per) * per
        if now < self.next_epoch:
            return
        t_epoch = self.next_epoch
        self.next_epoch += per
        rx = self.current_pose()
        if rx is None:
            return
        vel = np.zeros(3)
        if self.prev is not None and 0 < t_epoch - self.prev[0] < 5:
            vel = (rx - self.prev[1]) / (t_epoch - self.prev[0])
        self.prev = (t_epoch, rx)
        data, info = self.emu.epoch(self.clock.unix(t_epoch), rx, vel, now)
        self.tr.write(data)
        stamp = self.get_clock().now().to_msg()
        pt = PointStamped()
        pt.header.stamp = stamp
        pt.header.frame_id = self.scene_frame
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in rx)
        self.pub_truth.publish(pt)
        arr = DiagnosticArray()
        arr.header.stamp = stamp
        st = DiagnosticStatus(name='ublox_emulator', hardware_id='ZED-F9P (simulated)',
                              level=DiagnosticStatus.OK if info['ok'] else DiagnosticStatus.WARN,
                              message=STATE_NAMES[info['state']])
        st.values = [KeyValue(key='error_h_m', value='%.3f' % np.hypot(*info['error'][:2])),
                     KeyValue(key='sigma_h_m', value='%.3f' % np.hypot(*info['sigma'][:2])),
                     KeyValue(key='correction_age_s', value='%.1f' % info['age'] if info['age'] is not None else '-'),
                     KeyValue(key='baseline_km', value='%.3f' % info['baseline_km']),
                     KeyValue(key='used', value=str(info['n_used'])),
                     KeyValue(key='clean_carriers', value=str(info['n_clean']))]
        arr.status.append(st)
        self.pub_state.publish(arr)

    def destroy_node(self):
        self.running = False
        self.tr.close()
        try:
            super().destroy_node()
        except Exception:  # noqa: BLE001  (context already shut down by the launch's SIGINT)
            pass


def main(args=None):
    rclpy.init(args=args)
    node = UbloxEmulatorNode()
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
