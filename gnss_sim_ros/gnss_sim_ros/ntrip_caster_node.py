"""ntrip_caster: a simulated GNSS reference station and NTRIP caster.

The base observes the same satellites as the simulator (open sky at its position unless use_scene) and broadcasts
RTCM3 (1005 station position, MSM4 1074/1084/1094/1124, 1230) through:
  - an NTRIP v1/v2 caster on port (default 2101, mountpoint SIM_RTCM3, any user/password): for an ntrip_client;
  - the topic ~/rtcm (rtcm_msgs/Message): the radio path (through correction_link).
Correction quality parameters: code_sigma_m, phase_sigma_m (observation noise), position_error_m (the 1005
position differs from the true antenna by this, in a fixed random direction), rate_hz, station_position_every_s,
drop_probability (messages the base fails to send), latency_s (added before sending).
"""
import queue
import socket
import threading

import numpy as np
import rclpy
from rclpy.node import Node

from gnss_sim_core.basestation import BaseStation
from gnss_sim_core.config import load_config
from gnss_sim_core.simulator import GnssSimulator

from .simtime import SimClock


class Caster:
    def __init__(self, port, mountpoint, logger):
        self.mount = mountpoint
        self.log = logger
        self.clients = []
        self.lock = threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('0.0.0.0', port))
        self.srv.listen(4)
        threading.Thread(target=self.accept_loop, daemon=True).start()

    def accept_loop(self):
        while True:
            try:
                c, addr = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=self.handshake, args=(c, addr), daemon=True).start()

    def handshake(self, c, addr):
        try:
            c.settimeout(5)
            req = b''
            while b'\r\n\r\n' not in req and len(req) < 8192:
                d = c.recv(1024)
                if not d:
                    break
                req += d
            line = req.split(b'\r\n')[0].decode(errors='replace')
            path = line.split(' ')[1] if len(line.split(' ')) > 1 else '/'
            if path.strip('/') == self.mount:
                v2 = b'Ntrip-Version: Ntrip/2.0' in req
                c.sendall(b'HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/data\r\n\r\n'
                          if v2 else b'ICY 200 OK\r\n\r\n')
                c.settimeout(None)
                with self.lock:
                    self.clients.append(c)
                self.log.info('NTRIP client %s:%d connected to /%s' % (addr[0], addr[1], self.mount))
                threading.Thread(target=self.drain, args=(c,), daemon=True).start()      # GGA from the client
            else:
                table = 'STR;%s;%s;RTCM 3.3;1005(10),1074(1),1084(1),1230(10);2;GPS+GLO;SIM;ESP;0;0;gnss_sim;none;N;N;0;\r\n' \
                    'ENDSOURCETABLE\r\n' % (self.mount, self.mount)
                c.sendall(('SOURCETABLE 200 OK\r\nContent-Type: text/plain\r\nContent-Length: %d\r\n\r\n%s' %
                           (len(table), table)).encode())
                c.close()
        except OSError:
            c.close()

    def drain(self, c):
        try:
            while c.recv(1024):
                pass
        except OSError:
            pass

    def send(self, data):
        with self.lock:
            for c in list(self.clients):
                try:
                    c.sendall(data)
                except OSError:
                    self.clients.remove(c)
                    c.close()


class NtripCasterNode(Node):
    def __init__(self):
        super().__init__('ntrip_caster')
        p = self.declare_parameter
        p('config', '')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = load_config(g('config') or None)
        # the defaults of the parameters are the configuration's corrections.base / corrections.base_station
        # (config.py: ~600 m north of URJC building 3 unless the YAML says otherwise); a parameter overrides them
        b, bs = cfg['corrections']['base'], cfg['corrections']['base_station']
        p('base_lat', float(b['lat']))
        p('base_lon', float(b['lon']))
        p('base_h', float(b['h']))
        p('station_id', int(bs['station_id']))
        p('port', 2101)
        p('mountpoint', 'SIM_RTCM3')
        p('rate_hz', float(bs['rate_hz']))
        p('station_position_every_s', float(bs['station_position_every_s']))
        p('constellations', [str(x) for x in bs['constellations']])
        p('code_sigma_m', float(bs['code_sigma_m']))
        p('phase_sigma_m', float(bs['phase_sigma_m']))
        p('position_error_m', float(bs['position_error_m']))
        p('drop_probability', float(bs['drop_probability']))
        p('latency_s', float(bs['latency_s']))
        p('time_offset_s', 0.0)
        p('elevation_mask_deg', float(bs['elevation_mask_deg']))
        cfg['constellations'] = list(g('constellations'))
        self.base = BaseStation(GnssSimulator(cfg), g('base_lat'), g('base_lon'), g('base_h'), g('station_id'),
                                g('constellations'), g('code_sigma_m'), g('phase_sigma_m'), g('position_error_m'),
                                g('elevation_mask_deg'), cfg['seed'],
                                datum=cfg['corrections']['base'].get('datum', 'ITRF'))
        self.rng = np.random.default_rng([int(cfg['seed']), 6])
        self.par = {k: g(k) for k in ('rate_hz', 'station_position_every_s', 'drop_probability', 'latency_s')}
        self.clock = SimClock(self, g('time_offset_s'), cfg['session'].get('start_utc'))
        self.caster = Caster(g('port'), g('mountpoint'), self.get_logger())
        from rtcm_msgs.msg import Message
        self.Msg = Message
        self.pub = self.create_publisher(Message, '~/rtcm', 10)
        # simulation side channel for the emulator (not part of RTCM): base position error and code noise
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        self._diag = (DiagnosticArray, DiagnosticStatus, KeyValue)
        from rclpy.qos import DurabilityPolicy, QoSProfile
        self.pub_truth = self.create_publisher(DiagnosticArray, '~/truth',
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self.publish_truth)
        self.delayed = queue.Queue()
        self.last_1005 = -1e9
        self.next_t = None
        self.create_timer(0.02, self.tick)
        self.get_logger().info('NTRIP caster on port %d /%s, base at %.6f %.6f %.1f' % (
            g('port'), g('mountpoint'), g('base_lat'), g('base_lon'), g('base_h')))

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while not self.delayed.empty() and self.delayed.queue[0][0] <= now:
            _, data = self.delayed.get()
            self.emit(data)
        per = 1.0 / self.par['rate_hz']
        if self.next_t is None or now < self.next_t - 10 * per:
            self.next_t = np.ceil(now / per) * per
        if now < self.next_t:
            return
        t = self.next_t
        self.next_t += per
        if self.rng.random() < self.par['drop_probability']:
            return
        station = t - self.last_1005 >= self.par['station_position_every_s']
        if station:
            self.last_1005 = t
        frames = self.base.frames(self.clock.unix(t), with_station=station)
        if self.par['latency_s'] > 0:
            self.delayed.put((now + self.par['latency_s'], frames))
        else:
            self.emit(frames)

    def publish_truth(self):
        DA, DS, KV = self._diag
        e = self.base.pos_err @ self.base.sim.frame.R.T
        st = DS(name='ntrip_caster/truth', message='base truth (simulation only)')
        st.values = [KV(key='offset_e_m', value='%.4f' % e[0]), KV(key='offset_n_m', value='%.4f' % e[1]),
                     KV(key='offset_u_m', value='%.4f' % e[2]),
                     KV(key='code_sigma_m', value='%.4f' % self.base.code_sigma)]
        arr = DA()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.pub_truth.publish(arr)

    def emit(self, frames):
        self.caster.send(frames)
        m = self.Msg()
        m.header.stamp = self.get_clock().now().to_msg()
        m.message = list(frames)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = NtripCasterNode()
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
