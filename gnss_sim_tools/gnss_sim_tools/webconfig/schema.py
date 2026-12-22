"""The form of the web configurator: which configuration keys are exposed, with their Spanish labels and help texts
(from docs/parameters.md), and the conversions form <-> configuration <-> YAML.

A form is a flat dict {dotted configuration key: value}. build_config() applies it on top of a base configuration
(the full dict of load_config of the YAML the session started from, so keys that are not in the form are kept) and
resolves the position of the base station. dump_yaml() writes a standalone YAML that load_config reads back to the
same configuration.
"""
import copy

import numpy as np
import yaml

from gnss_sim_core.config import DEFAULTS, _merge

A = True      # marks an ASSUMPTION (not calibrated / not measured), as docs/parameters.md does


def F(key, label, help='', type='number', unit='', assumption=False, advanced=False, options=None, show_if=None,
      step=None, min=None, max=None):
    return dict(key=key, label=label, help=help, type=type, unit=unit, assumption=assumption, advanced=advanced,
                options=options, show_if=show_if, step=step, min=min, max=max)


RTK = 'receiver.rtk.'
BS = 'corrections.base_station.'
NET = 'corrections.internet.'
RAD = 'corrections.radio.'
RAYS = 'corrections.radio.rays.'
ON = {'corrections.source': ['ntrip', 'radio']}
NTRIP = {'corrections.source': ['ntrip']}
RADIO = {'corrections.source': ['radio']}
RAYMODEL = {'corrections.source': ['radio'], 'corrections.radio.model': ['rays']}

GROUPS = [
    dict(id='session', title='Fecha, hora y duración', fields=[
        F('session.start_utc', 'Inicio (UTC)', 'Fecha y hora de inicio de la sesión en UTC. Los nodos ROS la usan como '
          'origen de tiempo cuando el reloj de ROS no es una fecha (Gazebo) o se fija aquí.', type='datetime'),
        F('session.duration_s', 'Duración', 'Duración prevista de la sesión. Se usa en las previsualizaciones y en la '
          'comprobación sin ROS; los nodos ROS no se detienen al cumplirse.', unit='s', min=10, step=10),
    ]),
    dict(id='scene', title='Escena y antena del rover', fields=[
        F('session.scene', 'Escena', 'Malla 3D (npz) sobre la que se lanzan los rayos: la misma para los satélites y '
          'para el enlace de radio.', type='scene'),
        F('session.rover_antenna_height_m', 'Altura de la antena del rover', 'Altura sobre el suelo del modelo en el '
          'punto elegido (en el robot Summit XL la antena queda a 0,38 m sobre base_footprint).', unit='m', step=0.1,
          min=0),
        F('origin.lat', 'Origen de la escena: latitud', 'Origen ENU del frame de la escena (WGS-84). Va ligado a la '
          'escena: cámbielo solo si cambia de escena.', unit='°', advanced=True, step=1e-6),
        F('origin.lon', 'Origen de la escena: longitud', '', unit='°', advanced=True, step=1e-6),
        F('origin.h', 'Origen de la escena: altura elipsoidal', 'Altura elipsoidal del z = 0 de la escena.', unit='m',
          advanced=True, step=0.01),
    ]),
    dict(id='atmosphere', title='Meteorología y atmósfera', fields=[
        F('atmosphere.troposphere.source', 'Troposfera real de la sesión', 'Atmósfera que atraviesan las señales. El '
          'receptor corrige con su propio modelo y queda el residuo (verdad − modelo). Con un 81 % de humedad real el '
          'residuo medido en URJC fue de +8 a +29 cm.', type='select',
          options=[['open_meteo', 'Open-Meteo: meteorología real de la fecha y el lugar'],
                   ['values', 'Valores manuales (presión, temperatura, humedad)'],
                   ['random', 'Sorteo aleatorio por sesión (climatología)'],
                   ['standard', 'Atmósfera estándar (residuo nulo)']]),
        F('atmosphere.troposphere.values.pressure_hpa', 'Presión en superficie', 'Presión a la altura de la antena.',
          unit='hPa', step=0.5, show_if={'atmosphere.troposphere.source': ['values']}),
        F('atmosphere.troposphere.values.temperature_c', 'Temperatura', '', unit='°C', step=0.5,
          show_if={'atmosphere.troposphere.source': ['values']}),
        F('atmosphere.troposphere.values.rel_humidity', 'Humedad relativa', 'De 0 a 1.', step=0.05, min=0, max=1,
          show_if={'atmosphere.troposphere.source': ['values']}),
        F('atmosphere.troposphere.random.pressure_sigma_hpa', 'Sorteo: σ de la presión', 'Climatología genérica de '
          'latitudes medias para el sorteo por sesión.', unit='hPa', assumption=A, step=0.5,
          show_if={'atmosphere.troposphere.source': ['random']}),
        F('atmosphere.troposphere.random.temperature_mean_c', 'Sorteo: temperatura media', '', unit='°C', assumption=A,
          step=0.5, show_if={'atmosphere.troposphere.source': ['random']}),
        F('atmosphere.troposphere.random.temperature_sigma_c', 'Sorteo: σ de la temperatura', '', unit='°C',
          assumption=A, step=0.5, show_if={'atmosphere.troposphere.source': ['random']}),
        F('atmosphere.troposphere.random.rh_min', 'Sorteo: humedad mínima', '', assumption=A, step=0.05, min=0, max=1,
          show_if={'atmosphere.troposphere.source': ['random']}),
        F('atmosphere.troposphere.random.rh_max', 'Sorteo: humedad máxima', '', assumption=A, step=0.05, min=0, max=1,
          show_if={'atmosphere.troposphere.source': ['random']}),
        F('atmosphere.ionosphere.source', 'Ionosfera real de la sesión', 'Klobuchar del fichero de navegación por un '
          'factor de sesión, o un mapa IONEX (GIM de IGS/CODE de la fecha).', type='select',
          options=[['klobuchar_scaled', 'Klobuchar × factor de sesión'], ['ionex', 'Mapa IONEX (fichero)']]),
        F('atmosphere.ionosphere.scale_mean', 'Factor ionosférico: media', 'Cociente verdad / Klobuchar, log-normal.',
          assumption=A, step=0.05, min=0.05, show_if={'atmosphere.ionosphere.source': ['klobuchar_scaled']}),
        F('atmosphere.ionosphere.scale_sigma', 'Factor ionosférico: σ', 'Klobuchar corrige en torno al 50 % rms. '
          'Efecto alto en monofrecuencia y bajo en bifrecuencia.', assumption=A, step=0.05, min=0,
          show_if={'atmosphere.ionosphere.source': ['klobuchar_scaled']}),
        F('atmosphere.ionosphere.ionex_file', 'Fichero IONEX', 'Ruta absoluta del mapa ionosférico (CDDIS, requiere '
          'cuenta).', type='text', show_if={'atmosphere.ionosphere.source': ['ionex']}),
        F('atmosphere.session_seed', 'Semilla de la sesión (atmósfera)', 'Cámbiela en cada secuencia para tener otra '
          'meteorología y otro factor ionosférico. Vacía: se usa la semilla global.', type='int_or_null'),
        F('atmosphere.geoid_undulation_m', 'Ondulación del geoide', 'Altura elipsoidal − ortométrica para los modelos '
          'troposféricos (URJC: 50,2 m, del GGA del receptor). Efecto de ~1 cm en el retardo hidrostático.', unit='m',
          advanced=True, step=0.1),
    ]),
    dict(id='receiver', title='Receptor y constelaciones', fields=[
        F('constellations', 'Constelaciones', 'Las que sigue el receptor. El robot (rover.yaml) usa GPS y GLONASS.',
          type='multi', options=[['G', 'GPS'], ['R', 'GLONASS'], ['E', 'Galileo'], ['C', 'BeiDou'], ['J', 'QZSS']]),
        F('receiver.atmosphere.ionosphere_model', 'Tipo de receptor (corrección ionosférica)', 'Monofrecuencia: '
          'corrige con Klobuchar. Bifrecuencia (ZED-F9P, L1/L2): elimina el primer orden y deja un residuo del 2 %.',
          type='select', options=[['dual_frequency', 'Bifrecuencia L1/L2 (ZED-F9P)'],
                                  ['klobuchar', 'Monofrecuencia L1 (Klobuchar)'], ['none', 'Sin corrección']]),
        F('receiver.atmosphere.dual_frequency_residual_fraction', 'Residuo ionosférico en bifrecuencia', 'Fracción '
          'del retardo que queda (términos de orden superior, sesgos entre frecuencias).', assumption=A, step=0.01,
          min=0, max=1, advanced=True),
        F('receiver.atmosphere.troposphere_model', 'Modelo troposférico del receptor', 'Saastamoinen con atmósfera '
          'estándar. u-blox no publica el suyo.', type='select', assumption=A,
          options=[['standard', 'Saastamoinen + atmósfera estándar'], ['none', 'Sin corrección']], advanced=True),
        F('receiver.atmosphere.rel_humidity', 'Humedad del modelo del receptor', 'Humedad de la atmósfera estándar '
          'del receptor. Efecto: ±5 cm en el retardo húmedo.', assumption=A, step=0.05, min=0, max=1, advanced=True),
        F('elevation_mask_deg', 'Máscara de elevación', 'Máscara de navegación. Medida en los datos: ningún satélite '
          'usado por debajo de 10° (valor por defecto de u-blox). Sensibilidad alta en el número de satélites.',
          unit='°', step=1, min=0, max=60),
        F('ephemeris.truth', 'Error de órbita y reloj por satélite', 'Aleatorio (sorteo con σ = SISRE) o real: '
          'efemérides transmitidas frente a los productos rápidos de IGS de la fecha (solo GPS; disponibles unas 17 h '
          'después del día).', type='select',
          options=[['precise', 'Real (IGS rápido, GPS) si está disponible'], ['random', 'Sorteo aleatorio']]),
        F('receiver.sisre_m', 'SISRE de las efemérides transmitidas', 'σ del sorteo de error de órbita + reloj.',
          unit='m', assumption=A, step=0.1, min=0, advanced=True),
        F('receiver.tracking_threshold_dbhz', 'Umbral de seguimiento', 'Por debajo la señal se pierde. Datos: el '
          'percentil 1 del C/N0 seguido es 8 dB-Hz.', unit='dB-Hz', step=1, advanced=True),
        F('receiver.navigation_threshold_dbhz', 'Umbral de navegación', 'C/N0 mínimo para entrar en la solución.',
          unit='dB-Hz', step=1, advanced=True),
        F('receiver.reflections.enabled', 'Reflexiones de un rebote (multipath, NLOS)', 'Reflexiones especulares en '
          'las fachadas: sesgo NLOS y multipath de código.', type='bool', advanced=True),
        F('receiver.navigation_filter.dynamic_model', 'Modelo dinámico del filtro', 'Nombre de CFG-NAV5 dynModel; la '
          'aceleración asociada es supuesta.', type='select', assumption=A, advanced=True,
          options=[['stationary', 'stationary'], ['pedestrian', 'pedestrian'], ['portable', 'portable'],
                   ['automotive', 'automotive']]),
        F('seed', 'Semilla global', 'Ruido térmico, sorteos de efemérides, enlace y modelo RTK.', type='int'),
    ]),
    dict(id='rtk', title='Correcciones RTK', fields=[
        F('corrections.source', 'Estación base y enlace', 'Sin base el receptor trabaja en autónomo (SPP). Con base, '
          'las correcciones RTCM3 llegan por NTRIP (internet) o por un módem de radio.', type='select',
          options=[['off', 'Sin correcciones (autónomo)'], ['ntrip', 'Base + NTRIP por internet'],
                   ['radio', 'Base dentro del mundo + enlace de radio']]),
        # ---- base station
        F(BS + 'constellations', 'Constelaciones de la base', '', type='multi', show_if=ON,
          options=[['G', 'GPS'], ['R', 'GLONASS'], ['E', 'Galileo'], ['C', 'BeiDou']]),
        F(BS + 'rate_hz', 'Cadencia de las correcciones', '', unit='Hz', step=0.5, min=0.1, show_if=ON),
        F(BS + 'code_sigma_m', 'Base: ruido de código', 'Ruido de las observaciones de la base; entra en el DGNSS.',
          unit='m', step=0.05, min=0, show_if=ON, advanced=True),
        F(BS + 'phase_sigma_m', 'Base: ruido de fase', '', unit='m', step=0.001, min=0, show_if=ON, advanced=True),
        F(BS + 'position_error_m', 'Base: error de su posición', 'La posición transmitida (1005) difiere de la real '
          'en esta distancia; se traslada entera a la solución del rover.', unit='m', step=0.05, min=0, show_if=ON,
          advanced=True),
        F(BS + 'elevation_mask_deg', 'Base: máscara de elevación', '', unit='°', step=1, show_if=ON, advanced=True),
        F(BS + 'latency_s', 'Base: latencia de emisión', '', unit='s', step=0.05, min=0, show_if=ON, advanced=True),
        F(BS + 'drop_probability', 'Base: mensajes no emitidos', 'Probabilidad de que la base no emita un mensaje.',
          step=0.01, min=0, max=1, show_if=ON, advanced=True),
        # ---- internet link
        F(NET + 'latency_mean_s', 'Internet: latencia media', 'Red móvil.', unit='s', step=0.05, min=0, show_if=NTRIP),
        F(NET + 'latency_jitter_s', 'Internet: variación de la latencia', '', unit='s', step=0.05, min=0,
          show_if=NTRIP),
        F(NET + 'loss_probability', 'Internet: pérdida de mensajes', '', step=0.01, min=0, max=1, show_if=NTRIP),
        F(NET + 'indoor_outage', 'Internet: sin cobertura bajo techo', 'Aproximación tosca a la pérdida de señal móvil '
          'en interior o túnel: sin correcciones donde la escena cubre la antena.', type='bool', assumption=A,
          show_if=NTRIP),
        # ---- radio link
        F(RAD + 'base_antenna_height_m', 'Radio: altura de la antena de la base', 'Mástil sobre el suelo del punto '
          'elegido.', unit='m', step=0.5, min=0.1, show_if=RADIO),
        F(RAD + 'freq_mhz', 'Radio: frecuencia', 'Módem UHF/ISM (433, 868, 915 MHz; 2400 MHz).', unit='MHz', step=1,
          min=100, show_if=RADIO),
        F(RAD + 'tx_power_dbm', 'Radio: potencia de transmisión', '27 dBm = 500 mW.', unit='dBm', step=1,
          show_if=RADIO),
        F(RAD + 'tx_gain_dbi', 'Radio: ganancia de la antena de la base', '', unit='dBi', step=0.5, show_if=RADIO),
        F(RAD + 'rx_gain_dbi', 'Radio: ganancia de la antena del rover', '', unit='dBi', step=0.5, show_if=RADIO),
        F(RAD + 'sensitivity_dbm', 'Radio: sensibilidad del receptor', 'Un mensaje llega si la potencia recibida más '
          'el desvanecimiento supera este umbral.', unit='dBm', step=1, show_if=RADIO),
        F(RAD + 'shadowing_db', 'Radio: desvanecimiento (σ)', 'Término aleatorio por mensaje: representa lo que la '
          'geometría no modela (desvanecimiento rápido, difracción, objetos pequeños).', unit='dB', assumption=A,
          step=0.5, min=0, show_if=RADIO),
        F(RAD + 'latency_s', 'Radio: latencia', '', unit='s', step=0.01, min=0, show_if=RADIO, advanced=True),
        F(RAD + 'model', 'Radio: modelo de propagación', 'Rayos: trayecto directo con pérdidas por penetración, '
          'reflexión en el suelo (dos rayos) y un rebote en fachadas, sobre la escena. Log-distancia: el modelo de la '
          'fase 4 (exponente empírico + pérdidas del trayecto directo). Ninguno está calibrado con medidas.',
          type='select', assumption=A, show_if=RADIO,
          options=[['rays', 'Rayos sobre la escena (oclusión + reflexiones)'],
                   ['log_distance', 'Log-distancia + oclusión del trayecto directo']]),
        F(RAD + 'path_loss_exponent', 'Radio: exponente de pérdidas', 'Solo en el modelo log-distancia (2 = espacio '
          'libre; 2,7 = entorno con obstáculos).', assumption=A, step=0.1, min=1.5, max=5,
          show_if={'corrections.source': ['radio'], 'corrections.radio.model': ['log_distance']}),
        F(RAYS + 'ground_reflection', 'Rayos: reflexión en el suelo', 'Modelo de dos rayos, suma coherente con el '
          'directo. Con antenas bajas domina más allá de 4·h_base·h_rover/λ (caída con d⁴).', type='bool',
          assumption=A, show_if=RAYMODEL),
        F(RAYS + 'wall_reflections', 'Rayos: reflexiones en fachadas', 'Un rebote especular en los planos verticales '
          'de la escena (método de imágenes), sumadas en potencia.', type='bool', assumption=A, show_if=RAYMODEL),
        F(RAYS + 'polarization', 'Rayos: polarización de las antenas', 'Vertical (látigo) u horizontal: elige el '
          'coeficiente de Fresnel en suelo y fachadas.', type='select', assumption=A, show_if=RAYMODEL, advanced=True,
          options=[['vertical', 'Vertical'], ['horizontal', 'Horizontal']]),
        F(RAYS + 'roughness_loss_db', 'Rayos: pérdida extra por reflexión en fachada', '0 = superficie lisa (Fresnel), '
          'optimista para fachadas con ventanas y relieve.', unit='dB', assumption=A, step=0.5, min=0,
          show_if=RAYMODEL, advanced=True),
        F(RAYS + 'max_reflection_path_m', 'Rayos: longitud máxima de un trayecto reflejado', '', unit='m',
          assumption=A, step=50, min=10, show_if=RAYMODEL, advanced=True),
        F(RAYS + 'min_plane_area_m2', 'Rayos: área mínima de una fachada reflectora', '', unit='m²', assumption=A,
          step=1, min=0.5, show_if=RAYMODEL, advanced=True),
        # ---- RTK behaviour model
        F(RTK + 'max_correction_age_s', 'RTK: edad máxima de las correcciones', 'u-blox CFG-NAVSPG-CONSTR_DGNSSTO '
          '(valor por defecto). Define cuándo se cae a SPP en un corte.', unit='s', step=5, min=1, show_if=ON,
          advanced=True),
        F(RTK + 'time_to_fix_s', 'RTK: tiempo hasta fijar', 'Tiempo en float a distancia cero; crece con la línea '
          'base. Calibrado con las grabaciones del 2026-12-22 (41 s y 28 s de float a 17,9 km).', unit='s', step=1,
          min=0, show_if=ON, advanced=True),
        F(RTK + 'fixed_hold_s', 'RTK: fix mantenido sin correcciones', 'El ZED-F9P mantiene el fix hasta que las '
          'correcciones caducan (60 s medidos el 2026-12-22).', unit='s', step=5, min=0, show_if=ON, advanced=True),
        F(RTK + 'min_sats_fix', 'RTK: satélites con portadora limpia para fijar', 'Medido el 2026-12-22: sin fix '
          'con 8-10 en 115 s, fix con 14; mantenerlo pide menos (min_sats_fix_hold).', type='int', step=1, min=4,
          show_if=ON, advanced=True),
        F(RTK + 'fix_time_baseline_km', 'RTK: distancia que duplica el tiempo de fijado', 'Primer fix: 13 s a 1 km, '
          '47 s a 35 km con los valores por defecto.', unit='km', assumption=A, step=1, min=0.1, show_if=ON,
          advanced=True),
        F(RTK + 'max_fix_baseline_km', 'RTK: distancia máxima para fijar', 'Sin fix más allá (queda en float).',
          unit='km', assumption=A, step=1, min=0.1, show_if=ON, advanced=True),
        F(RTK + 'sigma_fixed_m', 'RTK: error en fixed (parte constante)', 'Datasheet del ZED-F9P: 0,01 m + 1 ppm.',
          unit='m', step=0.005, min=0, show_if=ON, advanced=True),
        F(RTK + 'ppm_fixed', 'RTK: error en fixed (ppm de la línea base)', 'Datasheet del ZED-F9P.', unit='ppm',
          step=0.5, min=0, show_if=ON, advanced=True),
        F(RTK + 'sigma_float_floor_m', 'RTK: error en float (suelo)', 'Se suma al error de la solución de código '
          'ponderado (float_code_weight_*): junto a edificios el float queda a metros.', unit='m', step=0.05, min=0,
          show_if=ON, advanced=True),
        F(RTK + 'ppm_float', 'RTK: error en float (ppm de la línea base)', '', unit='ppm', assumption=A, step=0.5,
          min=0, show_if=ON, advanced=True),
        F(RTK + 'atmosphere_decorrelation_km', 'DGNSS: decorrelación atmosférica', 'El residuo atmosférico tras la '
          'corrección diferencial crece linealmente hasta esta distancia.', unit='km', assumption=A, step=5, min=1,
          show_if=ON, advanced=True),
        F(RTK + 'p_wrong_fix_per_nlos', 'RTK: probabilidad de fijado erróneo por satélite NLOS', 'Domina el error en '
          'fixed junto a edificios.', assumption=A, step=0.01, min=0, max=1, show_if=ON, advanced=True),
    ]),
]

FIELDS = {f['key']: f for g in GROUPS for f in g['fields']}
# written by the page outside the generic fields (map widgets)
EXTRA_KEYS = ('session.rover_xy', 'corrections.base.placement', 'corrections.base.station', 'corrections.base.lat',
              'corrections.base.lon', 'corrections.base.h', 'corrections.base.world_xy')


def get(cfg, key, default=None):
    cur = cfg
    for k in key.split('.'):
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


def put(cfg, key, value):
    cur = cfg
    ks = key.split('.')
    for k in ks[:-1]:
        if not isinstance(cur.get(k), dict):
            cur[k] = {}
        cur = cur[k]
    cur[ks[-1]] = value


def _plain(v):
    """numpy scalars / arrays and tuples -> plain Python, so that yaml.safe_dump and json accept them."""
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_plain(x) for x in v]
    if isinstance(v, np.generic):
        return v.item()
    return v


def _coerce(field, v):
    t = field['type'] if field else None
    if t == 'number':
        return float(v)
    if t == 'int':
        return int(v)
    if t == 'int_or_null':
        return None if v in (None, '') else int(v)
    if t == 'bool':
        return bool(v)
    if t == 'multi':
        return [str(x) for x in v]
    if t in ('text', 'scene', 'datetime'):
        return None if v in (None, '') else str(v)
    if t == 'select':
        if v not in [o[0] for o in field['options']]:
            raise ValueError('%s: valor no admitido %r' % (field['key'], v))
        return v
    return v


def form_from_config(cfg):
    """the form values of a (full) configuration."""
    form = {k: _plain(get(cfg, k)) for k in FIELDS}
    form.update({k: _plain(get(cfg, k)) for k in EXTRA_KEYS})
    return form


def build_config(base_cfg, form, resolve_base=None):
    """base configuration + form -> full configuration. resolve_base(cfg) fills corrections.base lat/lon/h from the
    placement (station list, scene); raises ValueError with a Spanish message on invalid values."""
    cfg = _merge(DEFAULTS, _plain(base_cfg or {}))
    for k, v in (form or {}).items():
        if k in FIELDS:
            try:
                put(cfg, k, _coerce(FIELDS[k], v))
            except (TypeError, ValueError) as e:
                raise ValueError('%s: valor no válido (%s)' % (FIELDS[k]['label'], e))
        elif k in EXTRA_KEYS:
            put(cfg, k, _plain(v))
    tr = cfg['atmosphere']['troposphere']
    if tr['source'] == 'open_meteo' and tr.get('on_error', 'raise') == 'raise':
        tr['on_error'] = 'random'       # a session must not stop because the date has no weather (future, offline)
    if not cfg['constellations']:
        raise ValueError('Elija al menos una constelación.')
    c = cfg['corrections']
    c['link'] = {'ntrip': 'internet', 'radio': 'radio'}.get(c['source'], c.get('link', 'internet'))
    if c['source'] == 'radio':
        c['base']['placement'] = 'world'
    elif c['base'].get('placement') == 'world':
        c['base']['placement'] = 'cercana3'
    if resolve_base is not None and c['source'] != 'off':
        resolve_base(cfg)
    return cfg


def _diff(cfg, ref):
    out = {}
    for k, v in cfg.items():
        if k not in ref:
            out[k] = v
        elif isinstance(v, dict) and isinstance(ref[k], dict):
            d = _diff(v, ref[k])
            if d:
                out[k] = d
        elif v != ref[k]:
            out[k] = v
    return out


HEADER = """# gnss_sim session written by gnss_sim_tools.webconfig (%s).
# Standalone: every key not listed here keeps the default of gnss_sim_core/config.py (see config/default.yaml and
# docs/parameters.md; many values are ASSUMPTIONS, not calibrated).
"""


def dump_yaml(cfg, stamp=''):
    """YAML text of a configuration: the keys of the form, the session and the corrections always; of the rest, what
    differs from the defaults."""
    cfg = _plain(cfg)
    out = _diff(cfg, DEFAULTS)
    for k in list(FIELDS) + list(EXTRA_KEYS):
        put(out, k, copy.deepcopy(get(cfg, k)))
    for sec in ('session', 'corrections'):
        out[sec] = copy.deepcopy(cfg[sec])
    order = ['session', 'origin', 'constellations', 'elevation_mask_deg', 'seed', 'ephemeris', 'atmosphere',
             'receiver', 'corrections']
    out = {k: out[k] for k in order + [k for k in out if k not in order] if k in out}
    return HEADER % stamp + yaml.safe_dump(out, sort_keys=False, allow_unicode=True, default_flow_style=None, width=110)


def public_schema():
    return [dict(id=g['id'], title=g['title'], fields=g['fields']) for g in GROUPS]
