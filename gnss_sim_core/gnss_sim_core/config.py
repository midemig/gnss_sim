"""YAML configuration with defaults. Every physical value that is an assumption is marked so in DEFAULTS and in
config/default.yaml (the documented copy)."""
import copy
import os

import yaml

DEFAULTS = {
    'seed': 0,
    'origin': {'lat': 40.283644, 'lon': -3.821479, 'h': 729.5},     # ENU origin of the scene (WGS-84)
    'constellations': ['G', 'R', 'E'],
    # rinex: [] or 'auto' -> the broadcast file of the simulated date, downloaded from BKG and cached (ephemeris_provider)
    'ephemeris': {'rinex': [], 'max_age_s': {}, 'cache_dir': None, 'refresh_s': 300.0,
                  # automatic mode, simulated epoch later than now: repeat the latest broadcast orbits with the ground
                  # track repeat period of each constellation (ephemeris_provider.py; ~1 deg, sky geometry only)
                  'extrapolate_future': True,
                  # broadcast orbit/clock error of each satellite: 'random' (receiver.sisre_m draw) or 'precise' (the true
                  # error: broadcast vs IGS rapid SP3 + CLK of the date, GPS; others fall back to random)
                  'truth': 'random', 'precise_cache_dir': None},
    # the atmosphere of the session (truth); the receiver corrects with receiver.atmosphere (atmosphere_state.py)
    'atmosphere': {
        'troposphere': {'source': 'random', 'cache_dir': None,
                        # open_meteo without data for the date (future beyond the forecast, offline with no cache):
                        # raise (default) | random | standard
                        'on_error': 'raise',
                        'values': {'pressure_hpa': 1013.25, 'temperature_c': 15.0, 'rel_humidity': 0.5},
                        # ASSUMPTION: generic mid-latitude climatology spreads for the per-session draw
                        'random': {'pressure_sigma_hpa': 8.0, 'temperature_mean_c': 15.0, 'temperature_sigma_c': 8.0,
                                   'rh_min': 0.2, 'rh_max': 0.95}},
        # ASSUMPTION: true/Klobuchar ratio log-normal, sigma 0.3 (Klobuchar corrects ~50 % rms)
        'ionosphere': {'source': 'klobuchar_scaled', 'scale_mean': 1.0, 'scale_sigma': 0.3, 'ionex_file': None},
        'session_seed': None,               # None: the global seed; change it per sequence for different weather
        'geoid_undulation_m': 0.0,          # ellipsoidal -> orthometric height for the tropospheric models
    },
    'time': {'leap_seconds': None},                                   # None: table in timeconv.py
    # the simulated session (written by gnss_sim_tools.webconfig): start_utc 'YYYY-MM-DDTHH:MM:SSZ' or None (now /
    # the ROS clock, see gnss_sim_ros/simtime.py); duration_s is informative (previews, offline tools);
    # scene: the scene file the YAML was prepared for (the nodes and tools still take it as their own argument);
    # rover_xy / rover_antenna_height_m: the point of the previews (scene frame; height over the ground below)
    'session': {'start_utc': None, 'duration_s': 600.0, 'scene': None, 'rover_xy': None,
                'rover_antenna_height_m': 1.0},
    # RTK corrections: the base station, how its position was chosen and the link to the rover. The ROS nodes
    # (ntrip_caster, correction_link) take these values as the defaults of their parameters.
    'corrections': {
        'source': 'off',                # off | ntrip | radio   (rtk_sim.launch.py corrections:=)
        'link': 'internet',             # internet | radio | none  (rtk_sim.launch.py link:=)
        'base': {
            # placement: how lat/lon/h were chosen (informative): ign_station (a station of data/ign), cercana3
            # (the station nearest to the origin), custom (typed / clicked on the map), world (inside the scene)
            'placement': 'custom', 'station': None,
            'lat': 40.2889, 'lon': -3.8195, 'h': 735.0,          # ~600 m north of URJC building 3 (former default)
            'world_xy': None,                                    # placement world: [x, y] in the scene frame
            'datum': 'ITRF',             # of lat/lon/h: ITRF | ETRS89 (network stations in Europe; datum.py)
        },
        # the reference station (basestation.py): scenario parameters
        'base_station': {'station_id': 1, 'constellations': ['G', 'R'], 'code_sigma_m': 0.3, 'phase_sigma_m': 0.003,
                         'position_error_m': 0.0, 'elevation_mask_deg': 10.0, 'rate_hz': 1.0,
                         'station_position_every_s': 10.0, 'latency_s': 0.0, 'drop_probability': 0.0},
        'internet': {'latency_mean_s': 0.3, 'latency_jitter_s': 0.1, 'loss_probability': 0.01,
                     'indoor_outage': True, 'outage_polygons': []},
        'radio': {
            'freq_mhz': 868.0, 'tx_power_dbm': 27.0, 'tx_gain_dbi': 2.0, 'rx_gain_dbi': 2.0,
            'sensitivity_dbm': -110.0, 'shadowing_db': 4.0, 'latency_s': 0.05, 'base_antenna_height_m': 2.0,
            # log_distance: FSPL(1 m) + 10 n log10 d + losses of the straight path (the model of phase 4)
            # rays: free-space rays through the scene: direct + ground reflection + single bounce on walls (radio.py)
            'model': 'rays',
            'path_loss_exponent': 2.7,          # model log_distance only
            'rays': {                           # model rays only; ALL ASSUMPTIONS (radio.py docstring)
                'ground_reflection': True, 'wall_reflections': True,
                'polarization': 'vertical',     # vertical (whip antennas) | horizontal
                'max_reflection_path_m': 600.0, # reflected paths longer than this are not searched
                'min_plane_area_m2': 4.0,       # walls smaller than this do not reflect
                'roughness_loss_db': 0.0,       # extra loss per wall reflection (0: smooth Fresnel surface)
                'default_rover_height_m': 1.0,  # antenna height over the ground when no surface is found below
            },
        },
        'outage_windows': [],                   # [[t1, t2], ...] seconds since the first message with the link cut
    },
    'elevation_mask_deg': 10.0,     # navigation mask (u-blox M8 default CFG-NAV5 minElev = 10 deg; receiver setting)
    'visibility': {
        'ray_backend': 'open3d',
        'min_elevation_deg': 0.0,        # satellites are ray cast (and reported) from this elevation up
        'ray_origin_offset_m': 0.0,
        'cache': {'enabled': True, 'position_resolution_m': 0.05, 'direction_resolution_deg': 0.05},
        'attenuated_usable': True,       # phase 1: a satellite behind foliage still counts as usable
    },
    'materials': {
        # itu_p2040: ITU-R P.2040-3 Table 3 material (permittivity, conductivity); thickness_m: ASSUMPTION per crossing
        'concrete': {'id': 0, 'itu_p2040': 'concrete', 'thickness_m': 0.2},
        'glass': {'id': 1, 'itu_p2040': 'glass', 'thickness_m': 0.012},
        'metal': {'id': 2, 'itu_p2040': 'metal', 'opaque': True},
        # Weissberger (1982) modified exponential decay, d < 14 m: 0.45 f[GHz]^0.284 dB/m = 0.51 dB/m at L1
        # (cited in ITU-R P.833 as the in-leaf foliage model); 0 for leafless deciduous trees
        'vegetation': {'id': 3, 'attenuation_db_per_m': 0.51},
        'ground': {'id': 4, 'itu_p2040': 'ground', 'opaque': True},
        # building envelope of extruded footprints: concrete wall with a fraction of windows (unknown: 0 = blind wall)
        'facade': {'id': 5, 'itu_p2040': 'concrete', 'thickness_m': 0.2, 'window_fraction': 0.0,
                   'window_material': 'glass'},
    },
    'receiver': {
        # nominal (unobstructed) C/N0 vs elevation. ASSUMPTION: generic open-sky values of a patch antenna and a
        # mass-market receiver (mid 40s dB-Hz near zenith, low 30s near the horizon); not a datasheet value.
        # Calibrate on open-sky data (gnss_sim_tools fit_cn0, docs).
        'cn0_nominal': {'elevation_deg': [0, 10, 20, 30, 45, 60, 90],
                        'cn0_dbhz': [30.0, 36.0, 40.0, 42.0, 44.0, 45.0, 46.0]},
        'clock_per_system': True,
        # ---- phase 2
        'antenna': {        # ASSUMPTION: generic geodetic-grade-less patch: RHCP gain vs elevation, LHCP rejection
            'rhcp_gain_db': {'elevation_deg': [-90, -30, -10, 0, 10, 30, 60, 90],
                             'gain_db': [-25.0, -18.0, -12.0, -8.0, -4.0, 0.0, 2.0, 3.0]},
            'lhcp_rejection_db': 12.0,
        },
        'tracking_threshold_dbhz': 10.0,      # signals below are lost (data: 1st percentile tracked = 8 dB-Hz)
        'navigation_threshold_dbhz': 10.0,    # minimum C/N0 to enter the fix
        'dll': {'spacing_chips': 1.0, 'bl_hz': 1.0, 't_int_s': 0.02,      # ASSUMPTION (u-blox does not publish)
                'correlator': {'G': 'BPSK', 'R': 'BPSK', 'E': 'BOC11', 'C': 'BPSK', 'J': 'BPSK'}},
        'reflections': {'enabled': True, 'max_distance_m': 150.0, 'ground': False, 'min_plane_area_m2': 4.0},
        'sisre_m': 0.6,                       # ASSUMPTION: broadcast orbit + clock error (1 sigma), drawn per satellite
        'thermal_noise': True,
        # C/N0 weighting: the real receiver uses 10-15 dB-Hz signals and stays at 1-2 m outdoors (phase 2 report)
        'weighting': {'model': 'cn0', 'a_m': 0.3, 'b_m': 0.3, 'cn0_sigma0_m': 1.0, 'cn0_ref_dbhz': 45.0},
        'covariance': 'residuals',            # residuals | uere | honest
        'uere_m': 3.0,                        # used by covariance: uere (ASSUMPTION)
        # ---- phase 3: receiver navigation filter (navfilter.py). u-blox does not publish it: ALL ASSUMPTIONS,
        # to be replaced by the receiver model / firmware / driver configuration (CFG-NAV5/NAVX5) when known.
        'navigation_filter': {
            'enabled': True,
            'dynamic_model': 'portable',      # u-blox CFG-NAV5 dynModel name; mapped to accelerations below
            'dynamic_models': {               # white-acceleration PSD per model, horizontal / vertical [m/s^2]
                'stationary': {'accel_h': 0.05, 'accel_v': 0.05},
                'pedestrian': {'accel_h': 0.5, 'accel_v': 0.2},
                'portable': {'accel_h': 1.0, 'accel_v': 0.5},
                'automotive': {'accel_h': 2.0, 'accel_v': 0.3},
            },
            'clock': {'bias_psd': 0.1, 'drift_psd': 0.01},       # m^2/s, m^2/s^3 (TCXO class)
            'code_smoothing': {'enabled': True, 'time_s': 10.0, 'carrier_lock_dbhz': 20.0, 'variance_floor': 0.25},
            'doppler': {'enabled': True, 'sigma_mps_at_45': 0.05},
            'innovation_gate_sigma': 5.0,
            'cno_thresh_dbhz': 0.0,           # u-blox cnoThresh / cnoThreshNumSVs (0: off)
            'cno_thresh_num_svs': 0,
            'pacc_mask_m': 100.0,             # fix flagged invalid above this horizontal 1-sigma
            'reported_covariance': 'filter',  # filter | snapshot | max (u-blox hAcc model unknown)
            'init_min_svs': 5,
            'init_max_hsigma_m': 10.0,
            'reset_after_bad_epochs': 3,
            'init_velocity_sigma_mps': 2.0,
        },
        # ---- RTK / DGNSS behaviour model (rtk.py): ALL ASSUMPTIONS except where a source is given
        'rtk': {
            # CALIBRATED on the ZED-F9P recordings of 2026-12-22 (report_phase6.md): corrections_startup_s,
            # time_to_float_s, fixed_hold_s, hold_sigma_rate_m_s, min_sats_fix, time_to_fix_s, release_tau_s,
            # float_code_weight_*, float_convergence_s, sigma_float_floor_m; the rest are ASSUMPTIONS
            'max_correction_age_s': 60.0,     # u-blox F9 CFG-NAVSPG-CONSTR_DGNSSTO default
            'corrections_startup_s': 2.5,     # first corrections -> first DGNSS epoch
            'fixed_hold_s': 60.0, 'float_max_age_s': 30.0, 'hold_sigma_rate_m_s': 0.001,
            'min_sats_float': 5, 'min_sats_fix': 11, 'min_sats_fix_hold': 6,
            'time_to_float_s': 1.0, 'time_to_fix_s': 12.0, 'time_to_fix_spread': 0.25,
            'fix_time_baseline_km': 10.0, 'max_fix_baseline_km': 35.0,
            'sigma_fixed_m': 0.01, 'ppm_fixed': 1.0, 'vertical_factor': 1.5,   # ZED-F9P datasheet: 0.01 m + 1 ppm
            'sigma_float_floor_m': 0.1, 'ppm_float': 3.0,
            'float_code_weight_start': 1.0, 'float_code_weight_end': 0.2, 'float_convergence_s': 30.0,
            'release_tau_s': 12.0,
            'tau_fixed_s': 60.0, 'tau_float_s': 20.0,
            'slip_fraction': 0.5, 'p_wrong_fix_per_nlos': 0.1, 'wrong_fix_offset_m': 0.25,
            'carrier_clean_paths': [0, 1],    # path types whose carrier counts as clean (LOS, LOS+multipath)
            'atmosphere_decorrelation_km': 50.0, 'orbit_decorrelation_km': 2000.0, 'base_noise_m': 0.3,
        },
        'atmosphere': {
            'model': 'physical',             # physical: residual = session truth - receiver model; fraction: legacy
            'troposphere_model': 'standard', # Saastamoinen + standard atmosphere (ASSUMPTION: u-blox does not publish)
            'rel_humidity': 0.5,             # humidity of the receiver's standard atmosphere
            'ionosphere_model': 'klobuchar', # klobuchar (single frequency) | dual_frequency | none
            'dual_frequency_residual_fraction': 0.02,   # ASSUMPTION: higher-order terms, inter-frequency biases
            'iono_residual_fraction': 0.5,   # legacy model 'fraction' only
            'tropo_residual_fraction': 0.1,  # legacy model 'fraction' only
        },
    },
}


def _merge(a, b):
    out = copy.deepcopy(a)
    for k, v in (b or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config(path=None, overrides=None):
    cfg = copy.deepcopy(DEFAULTS)
    if path is not None:
        with open(path) as fh:
            user = yaml.safe_load(fh) or {}
        base = os.path.dirname(os.path.abspath(path))
        if user.get('include'):                 # include: other.yaml (relative to this file), merged first
            inc = user.pop('include')
            cfg = load_config(inc if os.path.isabs(inc) else os.path.join(base, inc))
        for sec, key in (('ephemeris', 'precise_cache_dir'), ('ephemeris', 'cache_dir')):
            v = user.get(sec, {}).get(key)
            if v and not os.path.isabs(v):
                user[sec][key] = os.path.join(base, v)
        tv = user.get('atmosphere', {}).get('troposphere', {}).get('cache_dir')
        if tv and not os.path.isabs(tv):
            user['atmosphere']['troposphere']['cache_dir'] = os.path.join(base, tv)
        iv = user.get('atmosphere', {}).get('ionosphere', {}).get('ionex_file')
        if iv and not os.path.isabs(iv):
            user['atmosphere']['ionosphere']['ionex_file'] = os.path.join(base, iv)
        sv = (user.get('session') or {}).get('scene')
        if sv and not os.path.isabs(sv):
            user['session']['scene'] = os.path.join(base, sv)
        rin = user.get('ephemeris', {}).get('rinex')
        if rin:
            user['ephemeris']['rinex'] = [r if os.path.isabs(r) else os.path.join(base, r)
                                          for r in ([rin] if isinstance(rin, str) else rin)]
        cfg = _merge(cfg, user)
    return _merge(cfg, overrides or {})
