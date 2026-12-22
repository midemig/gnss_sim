"""Emulation of a u-blox ZED-F9P on its UART: answers the host driver's polls and configuration (MON-VER, CFG-PRT,
CFG-GNSS, ACK of every CFG), applies the settings the simulator models (navigation rate, dynamic model, elevation
mask, C/N0 threshold, enabled constellations, DGNSS mode, enabled output messages), consumes the RTCM3 corrections
written to the port, and outputs every epoch the enabled UBX messages (NAV-PVT, NAV-STATUS, NAV-COV, NAV-SAT,
NAV-CLOCK, NAV-HPPOSLLH, NAV-RELPOSNED) and NMEA sentences computed by the simulator (receiver model, navigation
filter and RTK behaviour model). Transport-free: the ROS node moves the bytes (pseudo terminal or socket).
"""
import copy
import threading
import time as _time

import numpy as np

from . import nmea_out, rtcm, ubx
from .dop import dop
from .frames import unit_from_az_el
from .navfilter import ReceiverFilter
from .rtk import DGNSS, FIXED, FLOAT, SPP, RtkModel
from .simulator import GnssSimulator, _solve
from .timeconv import gps_to_week_tow, unix_to_gps

# default UART1 output of a ZED-F9P out of the box: the six NMEA sentences at 1 Hz, no UBX
NMEA_IDS = {'GGA': 0x00, 'GLL': 0x01, 'GSA': 0x02, 'GSV': 0x03, 'RMC': 0x04, 'VTG': 0x05}
SYS_GNSS = {'G': 0, 'E': 2, 'C': 3, 'J': 5, 'R': 6}


class ZedF9pEmulator:
    def __init__(self, cfg, scene=None, backend=None, profile=None):
        self.cfg = copy.deepcopy(cfg)
        self.prof = dict(dict(geoid_undulation_m=50.2, station_id_default=0, l2_cn0_offset_db=-4.0,
                              l2_systems=['G', 'R', 'E', 'C', 'J'], output_l2_gsv=True), **(profile or {}))
        self.sim = GnssSimulator(self.cfg, scene=scene, backend=backend)
        self.filter = ReceiverFilter(self.sim)
        self.rtk = RtkModel(self.cfg['receiver']['rtk'], self.cfg['seed'])
        self.lock = threading.Lock()
        self.parser = ubx.StreamParser()
        self.rates = {(0xF0, v): 1 for v in NMEA_IDS.values()}
        self.meas_rate_ms, self.nav_rate = 1000, 1
        self.gnss_enabled = {0: True, 1: True, 2: True, 3: True, 5: True, 6: True}
        self.dgnss_mode = 3
        self.base_ecef = None
        self.base_station = None
        self.base_sats = {}            # sys -> set of prn in the latest MSM
        self.last_corr_time = None     # host clock time of the latest observation message
        # simulation side channel (not in RTCM): broadcast - true base position (ENU) and base code noise; set by the
        # caller (offline) or from the caster's ~/truth topic (ROS)
        self.base_offset_enu = np.zeros(3)
        self.base_code_sigma_m = None
        self.rtk_out = None            # latest RTK (float/fixed) output, until the receiver leaves RTK
        self.release = None            # (time, offset): the output relaxing from the last RTK position
        self.log = []
        self.t0 = None
        self.ttff = None
        self.epochs = 0

    # ------------------------------------------------------------------ input from the host
    def handle_input(self, data, now):
        """bytes written by the driver -> bytes to answer (polls, ACKs)."""
        out = b''
        for item in self.parser.feed(data):
            if item[0] == 'rtcm':
                self._rtcm(item[1], now)
                continue
            _, cls, mid, payload = item
            if cls == ubx.MON and mid == ubx.MON_VER and not payload:
                out += ubx.mon_ver()
            elif cls == ubx.CFG:
                out += self._cfg(mid, payload)
            elif cls == 0x09 and mid == 0x14:                    # UPD-SOS (clear backup / save on shutdown)
                out += ubx.frame(0x09, 0x14, bytes([2, 0, 0, 0, 1, 0, 0, 0]))
        return out

    def _cfg(self, mid, payload):
        if mid == ubx.CFG_PRT and len(payload) <= 1:
            return ubx.cfg_prt(payload[0] if payload else 1) + ubx.ack(ubx.CFG, mid)
        if mid == ubx.CFG_GNSS and not payload:
            return ubx.cfg_gnss(self.gnss_enabled) + ubx.ack(ubx.CFG, mid)
        if not payload:                                          # other polls: not modelled, NAK
            return ubx.ack(ubx.CFG, mid, ok=False)
        s = ubx.parse_cfg(mid, payload)
        with self.lock:
            self._apply(s)
        return ubx.ack(ubx.CFG, mid)

    def _apply(self, s):
        nf = self.sim.cfg['receiver']['navigation_filter']
        if 'dynamic_model' in s:
            dm = s['dynamic_model']
            nf['dynamic_model'] = dm if dm in nf['dynamic_models'] else 'automotive'
            self.log.append('dynamic model %s' % dm)
        if 'min_elev_deg' in s:
            self.sim.cfg['elevation_mask_deg'] = s['min_elev_deg']
            self.log.append('elevation mask %.0f deg' % s['min_elev_deg'])
        if 'cno_thresh_dbhz' in s:
            nf['cno_thresh_dbhz'] = s['cno_thresh_dbhz']
            nf['cno_thresh_num_svs'] = s['cno_thresh_num_svs']
        if 'meas_rate_ms' in s:
            self.meas_rate_ms, self.nav_rate = max(25, s['meas_rate_ms']), max(1, s['nav_rate'])
            self.log.append('rate %d ms x %d' % (self.meas_rate_ms, self.nav_rate))
        if 'gnss_enabled' in s:
            self.gnss_enabled.update(s['gnss_enabled'])
        if 'valset' in s:
            v = s['valset']
            for name, gid in (('GPS_ENA', 0), ('SBAS_ENA', 1), ('GAL_ENA', 2), ('BDS_ENA', 3), ('QZSS_ENA', 5),
                              ('GLO_ENA', 6)):
                if name in v:
                    self.gnss_enabled[gid] = bool(v[name])
            self.log.append('constellations %s' % sorted(k for k, e in self.gnss_enabled.items() if e))
        if 'msg_rate' in s:
            key, rate = s['msg_rate']
            self.rates[key] = rate
        if 'dgnss_mode' in s:
            self.dgnss_mode = s['dgnss_mode']

    def _rtcm(self, fr, now):
        mt = rtcm.msg_type(fr)
        try:
            if mt in (1005, 1006):
                self.base_station, self.base_ecef = rtcm.decode_1005(fr)
            elif mt in rtcm.MSM4_SYS:
                d = rtcm.decode_msm4(fr)
                with self.lock:
                    self.base_sats[d['sys']] = set(d['obs'])
                    self.base_station = d['station']
                    self.last_corr_time = now
        except (AssertionError, IndexError, KeyError):
            pass

    # ------------------------------------------------------------------ one navigation epoch
    def period_s(self):
        return self.meas_rate_ms * self.nav_rate / 1000.0

    def epoch(self, t_unix, rx_enu, vel_enu, now, ground_z=None):
        """-> (bytes to send, info dict)"""
        with self.lock:
            return self._epoch(t_unix, np.asarray(rx_enu, float), np.asarray(vel_enu, float), now, ground_z)

    def _enabled_sys(self):
        return {s for s, g in SYS_GNSS.items() if self.gnss_enabled.get(g, False)}

    def _epoch(self, t_unix, rx, vel, now, ground_z):
        sim = self.sim
        if self.t0 is None:
            self.t0 = t_unix
        m = sim.measure(t_unix, rx, ground_z=ground_z)
        en = self._enabled_sys()
        sysv = np.array([p[0] for p in m.epoch.prn])
        off = ~np.isin(sysv, list(en))
        m.used[off] = False
        m.tracked[off] = False
        m.cn0[off] = np.nan
        sat, _ = sim.sky(m.epoch.t_gps)
        sat = sat[np.all(np.isfinite(sat), axis=1)]
        m.solution = _solve(sim, m, sat, rx)
        # corrections
        age = None if self.last_corr_time is None else now - self.last_corr_time
        rx_ecef = sim.frame.enu2ecef(rx)
        base_km = np.linalg.norm(rx_ecef - self.base_ecef) / 1e3 if self.base_ecef is not None else 0.0
        rc = sim.cfg['receiver']['rtk']
        corr = None
        if age is not None and age <= rc['max_correction_age_s'] and self.base_ecef is not None:
            noise = rc['base_noise_m'] if self.base_code_sigma_m is None else self.base_code_sigma_m
            corr = dict(atm_scale=min(1.0, base_km / rc['atmosphere_decorrelation_km']),
                        sisre_scale=min(1.0, base_km / rc['orbit_decorrelation_km']), extra_sigma_m=noise)
        m, fo = self.filter.step(t_unix, rx, vel, ground_z=ground_z, corrections=corr, measurement=m)
        lock_db = sim.cfg['receiver']['navigation_filter']['code_smoothing']['carrier_lock_dbhz']
        base_set = {(s, p) for s, ps in self.base_sats.items() for p in ps}
        clean, nlos = set(), 0
        for i, prn in enumerate(m.epoch.prn):
            if m.used[i] and np.nan_to_num(m.cn0[i]) >= lock_db and (prn[0], int(prn[1:])) in base_set:
                if int(m.path[i]) in rc['carrier_clean_paths']:
                    clean.add(prn)
                elif int(m.path[i]) == 2:
                    clean.add(prn)
                    nlos += 1
        code_err = fo.enu - rx if fo.ok and fo.initialised else None
        state, err, sg = self.rtk.step(t_unix, age if self.base_ecef is not None else None, base_km, clean, nlos,
                                       self.dgnss_mode, code_err=code_err)
        if state in (FLOAT, FIXED):
            enu = rx + err + self.base_offset_enu        # relative to a wrongly broadcast base: shifted by its error
            cov = np.diag(sg ** 2)
            if state == FLOAT and code_err is not None and np.all(np.isfinite(fo.cov_enu)):
                cov = cov + self.rtk.code_weight(t_unix) ** 2 * fo.cov_enu
            ok = True
            self.rtk_out = enu
            self.release = None
        else:
            enu, cov, ok = fo.enu, fo.cov_enu, fo.ok and fo.initialised
            if state == DGNSS:
                enu = enu + self.base_offset_enu
            if not np.all(np.isfinite(cov)):
                ok = False
            if self.rtk_out is not None and ok:          # just left RTK: start from the RTK position
                self.release = (t_unix, self.rtk_out - enu)
                self.rtk_out = None
            if self.release is not None and ok:          # the receiver's filter relaxes to the code solution
                enu = enu + self.release[1] * np.exp(-(t_unix - self.release[0]) / rc['release_tau_s'])
        if ok and self.ttff is None:
            self.ttff = t_unix - self.t0
        self.epochs += 1
        out = self._messages(t_unix, m, state, enu, fo.vel_enu if fo.initialised else vel, cov, ok, age, base_km)
        info = dict(state=state, ok=ok, enu=enu, error=enu - rx if ok else np.full(3, np.nan), age=age,
                    baseline_km=base_km, n_used=int(m.used.sum()), n_clean=len(clean), sigma=np.sqrt(np.diag(cov)))
        return out, info

    def _messages(self, t_unix, m, state, enu, vel, cov, ok, age, base_km):
        sim = self.sim
        t_gps = float(unix_to_gps(t_unix))
        _, tow = gps_to_week_tow(t_gps)
        itow = int(round(tow * 1000))
        tt = _time.gmtime(int(np.floor(t_unix)))
        frac = t_unix - np.floor(t_unix)
        utc = (tt.tm_year, tt.tm_mon, tt.tm_mday, tt.tm_hour, tt.tm_min, tt.tm_sec)
        lat, lon, h = sim.frame.enu2geodetic(enu) if ok else (0.0, 0.0, 0.0)
        geoid = self.prof['geoid_undulation_m']
        R = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]])       # ENU -> NED
        cov_ned = R @ cov @ R.T if ok else np.eye(3) * 1e6
        vel = np.nan_to_num(vel)
        vel_ned = R @ vel
        hacc = float(np.sqrt(max(cov_ned[0, 0], cov_ned[1, 1]))) if ok else 1e4
        vacc = float(np.sqrt(cov_ned[2, 2])) if ok else 1e4
        used = np.flatnonzero(m.used)
        sysv = np.array([p[0] for p in m.epoch.prn])
        dd = dop(unit_from_az_el(m.epoch.az[used], m.epoch.el[used]), sysv[used]) if len(used) >= 4 else \
            dict(pdop=99.99, hdop=99.99, vdop=99.99)
        diff = state >= DGNSS
        carr = {FLOAT: 1, FIXED: 2}.get(state, 0)
        fix_type = 3 if ok else 0
        flags = (1 if ok else 0) | (2 if diff and ok else 0) | (carr << 6 if ok else 0)
        gspeed = float(np.hypot(vel[0], vel[1]))
        head = float(np.degrees(np.arctan2(vel[0], vel[1])) % 360) if gspeed > 0.1 else 0.0
        out = b''
        r = self.rates
        if r.get((ubx.NAV, ubx.NAV_PVT)):
            out += ubx.nav_pvt(itow, utc, fix_type, flags, 0xEB, len(used), lat, lon, h, h - geoid, hacc, vacc,
                               vel_ned, gspeed, head, 0.1, 5.0, dd['pdop'], nano=int(frac * 1e9))
        if r.get((ubx.NAV, ubx.NAV_STATUS)):
            st_flags = 0xDC | (1 if ok else 0) | (2 if diff and ok else 0)
            out += ubx.nav_status(itow, fix_type, st_flags, 1 if diff else 0, (carr << 6) | 0x08,
                                  int((self.ttff or 0) * 1000), int((t_unix - self.t0) * 1000))
        if r.get((ubx.NAV, ubx.NAV_COV)):
            out += ubx.nav_cov(itow, cov_ned, np.eye(3) * 0.01)
        if r.get((ubx.NAV, ubx.NAV_HPPOSLLH)):
            out += ubx.nav_hpposllh(itow, lat, lon, h, h - geoid, hacc, vacc, invalid=not ok)
        if r.get((ubx.NAV, ubx.NAV_CLOCK)):
            out += ubx.nav_clock(itow, 0, 0, 20, 100)
        if r.get((ubx.NAV, ubx.NAV_RELPOSNED)) and self.base_ecef is not None:
            rel = R @ (enu - sim.frame.ecef2enu(self.base_ecef)) if ok else \
                np.zeros(3)
            rflags = (1 if ok else 0) | (2 if diff else 0) | (4 if ok and diff else 0) | (carr << 3)
            out += ubx.nav_relposned(itow, self.base_station or 0, rel, np.sqrt(np.diag(cov_ned)), rflags)
        sats_ubx, by_signal, used_by = [], {}, {}
        en = self._enabled_sys()
        for i in np.flatnonzero(m.epoch.el > 0):
            prn = m.epoch.prn[i]
            s, n = prn[0], int(prn[1:])
            if s not in en:
                continue
            cn0 = m.cn0[i]
            tracked = bool(m.tracked[i])
            q = 7 if tracked and cn0 >= 20 else (4 if tracked else 1)
            sats_ubx.append(dict(sys=s, prn=n, cno=0 if not tracked else cn0, elev=m.epoch.el[i], azim=m.epoch.az[i],
                                 pr_res=0.0, quality=q, used=m.used[i], diff=diff and m.used[i]))
            by_signal.setdefault((s, 'L1'), []).append((n, m.epoch.el[i], m.epoch.az[i], cn0 if tracked else None))
            if self.prof['output_l2_gsv'] and s in self.prof['l2_systems'] and tracked:
                by_signal.setdefault((s, 'L2'), []).append((n, m.epoch.el[i], m.epoch.az[i],
                                                            cn0 + self.prof['l2_cn0_offset_db']))
            if m.used[i]:
                used_by.setdefault(s, []).append(n)
        if r.get((ubx.NAV, ubx.NAV_SAT)):
            out += ubx.nav_sat(itow, sats_ubx)
        gga_q = {SPP: 1, DGNSS: 2, FLOAT: 5, FIXED: 4}[state]
        sents = nmea_out.epoch_sentences(utc[:5] + (utc[5] + frac,), ok, lat, lon, h - geoid, geoid, gspeed, head,
                                         gga_q, len(used), dd['hdop'], dd['pdop'], dd['vdop'], used_by, by_signal,
                                         age_s=age, station=self.base_station)
        keep = {k for k, v in NMEA_IDS.items() if r.get((0xF0, v))}
        for snt in sents:
            if snt[3:6] in keep:
                out += snt.encode()
        return out
