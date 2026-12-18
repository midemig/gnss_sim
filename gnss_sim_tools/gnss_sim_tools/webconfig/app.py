"""Flask application of the web configurator (see README.md, "Web configurator").

The server is stateless: the page keeps the base configuration (the full dict of the YAML it started from) and the
form, and sends both with every request. Endpoints return JSON ({'error': Spanish text} on failure) except the
scene top view (PNG).
"""
import glob
import os
import re
import tempfile
import time

from flask import Flask, Response, jsonify, request, send_from_directory

from gnss_sim_core.config import load_config

from . import schema
from .preview import Engine, format_utc, parse_utc
from .stations import IGN_NETWORK, REPO, nearest

HERE = os.path.dirname(os.path.abspath(__file__))


def shell_quote(p):
    return p if re.fullmatch(r'[\w@%+=:,./-]+', p) else "'" + p.replace("'", "'\\''") + "'"


def commands(cfg, yaml_path, python='python'):
    """command lines that use the saved YAML (shown in the page)."""
    y = shell_quote(yaml_path)
    scene = cfg['session'].get('scene')
    s = shell_quote(scene) if scene else '<escena.npz>'
    c = cfg['corrections']
    out = [dict(title='Comprobar la sesión sin ROS (cielo, enlace y cadena RTK con el rover parado)',
                cmd='%s -m gnss_sim_tools.webconfig --check %s' % (python, y)),
           dict(title='Nodo ROS 2 del simulador (NavSatFix + diagnóstico por satélite)',
                cmd='ros2 launch gnss_sim_ros gnss_sim.launch.py config:=%s scene:=%s pose_source:=tf '
                    'scene_frame:=world antenna_frame:=gps_link use_sim_time:=true' % (y, s))]
    corr = {'off': 'off', 'ntrip': 'ntrip', 'radio': 'radio'}[c['source']]
    link = c['link'] if c['source'] != 'off' else 'none'
    out.append(dict(title='Receptor ZED-F9P emulado con el driver del robot' +
                    ('' if corr == 'off' else ', base simulada y enlace de correcciones (%s)' %
                     ('NTRIP por internet' if corr == 'ntrip' else 'radio')),
                    cmd='ros2 launch gnss_sim_ros rtk_sim.launch.py config:=%s scene:=%s corrections:=%s link:=%s '
                        'use_sim_time:=true' % (y, s, corr, link)))
    out.append(dict(title='Reescribir un bag con el GNSS simulado (la fecha es la del bag, no la de la sesión)',
                    cmd='%s -m gnss_sim_tools.bag_sim <bag_entrada> <bag_salida> --gt <trayectoria.tum> --t0 <POSIX> '
                        '--lever x y z --config %s --scene %s' % (python, y, s)))
    out.append(dict(title='Desde Python (herramientas propias, banco INOUT)',
                    cmd="from gnss_sim_core import GnssSimulator, load_config; cfg = load_config('%s')" % yaml_path))
    return out


def create_app(default_config=None, default_scene=None, save_dir=None, extra_scenes=()):
    app = Flask(__name__, static_folder=os.path.join(HERE, 'static'), static_url_path='/static')
    app.json.sort_keys = False
    eng = Engine()
    default_config = os.path.abspath(default_config or os.path.join(REPO, 'config', 'urjc.yaml'))
    default_scene = os.path.abspath(default_scene or os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz'))
    save_dir = os.path.abspath(save_dir or os.path.join(REPO, 'config', 'sessions'))
    python = os.path.join(os.path.dirname(os.path.dirname(REPO)), '.venv', 'bin', 'python')
    python = python if os.path.exists(python) else 'python'

    def scenes():
        found = [p for p in sorted(glob.glob(os.path.join(REPO, 'data', '*', '*.npz'))) if not p.endswith('_gnss.npz')]
        for p in [default_scene] + [os.path.abspath(x) for x in extra_scenes]:
            if p not in found and os.path.exists(p):
                found.append(p)
        return found

    def configs():
        return sorted(glob.glob(os.path.join(REPO, 'config', '*.yaml'))) + \
            sorted(glob.glob(os.path.join(save_dir, '*.yaml')))

    def initial(path, text=None):
        """(base configuration, form) of a YAML file or text."""
        if text is not None:
            # relative paths of an uploaded file are resolved as if it were in config/
            fd, tmp = tempfile.mkstemp(suffix='.yaml', prefix='.webconfig_upload_', dir=os.path.join(REPO, 'config'))
            try:
                with os.fdopen(fd, 'w') as fh:
                    fh.write(text)
                cfg = load_config(tmp)
            finally:
                os.unlink(tmp)
        else:
            cfg = load_config(path)
        if not cfg['session'].get('scene') or not os.path.exists(cfg['session']['scene']):
            cfg['session']['scene'] = default_scene if os.path.exists(default_scene) else None
        if not cfg['session'].get('start_utc'):
            cfg['session']['start_utc'] = format_utc(int(time.time() // 60) * 60)
        if not cfg['session'].get('rover_xy'):
            sc = cfg['session'].get('scene')
            cfg['session']['rover_xy'] = eng.default_rover_xy(sc) if sc else [0.0, 0.0]
        if cfg['corrections']['base'].get('placement') == 'custom' and cfg['corrections']['source'] == 'off':
            cfg['corrections']['base']['placement'] = 'cercana3'       # what the page proposes when RTK is turned on
        cfg = schema._plain(cfg)
        return cfg, schema.form_from_config(cfg)

    def cfg_of_request(need_base=True):
        d = request.get_json(force=True, silent=True) or {}
        try:
            cfg = schema.build_config(d.get('base'), d.get('form'), eng.resolve_base)
        except ValueError:
            if need_base:
                raise
            cfg = schema.build_config(d.get('base'), d.get('form'), None)     # previews that do not use the base
        sc = cfg['session'].get('scene')
        if sc and os.path.abspath(sc) not in scenes():
            raise ValueError('Escena no admitida: %s' % sc)
        parse_utc(cfg['session'].get('start_utc'))
        return cfg, d

    def api(fn):
        def wrapped(*a, **kw):
            try:
                return jsonify(fn(*a, **kw))
            except ValueError as e:
                return jsonify(error=str(e))
            except Exception as e:  # noqa: BLE001  (shown in the page: no ephemerides offline, unreadable files...)
                app.logger.exception('webconfig')
                return jsonify(error='%s: %s' % (type(e).__name__, e))
        wrapped.__name__ = fn.__name__
        return wrapped

    @app.get('/')
    def index():
        return send_from_directory(app.static_folder, 'index.html')

    @app.get('/api/init')
    @api
    def init():
        base, form = initial(default_config)
        stn = eng.stations
        return dict(schema=schema.public_schema(), base=base, form=form, config_path=default_config,
                    scenes=[dict(path=p, name=os.path.relpath(p, REPO)) for p in scenes()],
                    configs=[dict(path=p, name=os.path.relpath(p, REPO)) for p in configs()],
                    save_dir=save_dir, now_utc=format_utc(time.time()),
                    stations=dict(source=stn.get('source'), retrieved_utc=stn.get('retrieved_utc'),
                                  note=stn.get('note'), networks=stn.get('networks'), ign_network=IGN_NETWORK,
                                  stations=stn.get('stations')))

    @app.post('/api/load')
    @api
    def load():
        d = request.get_json(force=True, silent=True) or {}
        if d.get('yaml') is not None:
            base, form = initial(None, d['yaml'])
            return dict(base=base, form=form, config_path=d.get('name') or 'fichero subido')
        path = os.path.abspath(d.get('path') or '')
        if path not in configs():
            raise ValueError('Solo se cargan los YAML de config/ y de %s (o súbalo desde su equipo).' % save_dir)
        base, form = initial(path)
        return dict(base=base, form=form, config_path=path)

    @app.get('/api/scene')
    @api
    def scene_meta():
        path = os.path.abspath(request.args.get('path', ''))
        if path not in scenes():
            raise ValueError('Escena no admitida.')
        return eng.topview(path)[1]

    @app.get('/api/scene/topview.png')
    def scene_png():
        path = os.path.abspath(request.args.get('path', ''))
        if path not in scenes():
            return Response('unknown scene', status=404)
        return Response(eng.topview(path)[0], mimetype='image/png', headers={'Cache-Control': 'max-age=3600'})

    @app.post('/api/preview/sky')
    @api
    def sky():
        return eng.sky(cfg_of_request(need_base=False)[0])

    @app.post('/api/preview/series')
    @api
    def series():
        return eng.series(cfg_of_request(need_base=False)[0])

    @app.post('/api/preview/coverage')
    @api
    def coverage():
        cfg, d = cfg_of_request()
        if cfg['corrections']['source'] != 'radio':
            raise ValueError('El mapa de cobertura es del enlace de radio.')
        out = dict(eng.coverage(cfg, float(d.get('resolution_m') or 3.0)))
        out['point'] = eng.link_point(cfg)
        return out

    @app.post('/api/preview/baseline')
    @api
    def baseline():
        cfg, _ = cfg_of_request()
        if cfg['corrections']['source'] == 'off':
            raise ValueError('Sin estación base.')
        out = eng.baseline(cfg)
        s, km = nearest(eng.stations['stations'], cfg['origin']['lat'], cfg['origin']['lon'])
        out['cercana3'] = dict(station=s, distance_km=km)
        return out

    @app.post('/api/preview/weather')
    @api
    def weather():
        return eng.weather(cfg_of_request(need_base=False)[0])

    @app.post('/api/preview/run')
    @api
    def run():
        return eng.static_run(cfg_of_request()[0])

    @app.post('/api/yaml')
    @api
    def yaml_text():
        cfg, d = cfg_of_request()
        name = safe_name(d.get('filename'))
        return dict(yaml=schema.dump_yaml(cfg, format_utc(time.time())), filename=name,
                    commands=commands(cfg, os.path.join(save_dir, name), python), base=cfg['corrections']['base'])

    @app.post('/api/save')
    @api
    def save():
        cfg, d = cfg_of_request()
        name = safe_name(d.get('filename'))
        os.makedirs(save_dir, exist_ok=True)
        path = os.path.join(save_dir, name)
        text = schema.dump_yaml(cfg, format_utc(time.time()))
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(text)
        load_config(path)                                        # must read back
        return dict(path=path, yaml=text, commands=commands(cfg, path, python),
                    configs=[dict(path=p, name=os.path.relpath(p, REPO)) for p in configs()])

    return app


def safe_name(name):
    name = os.path.basename(str(name or 'sesion.yaml')).strip() or 'sesion.yaml'
    name = re.sub(r'[^\w.+-]', '_', name)
    return name if name.endswith(('.yaml', '.yml')) else name + '.yaml'
