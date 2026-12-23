"""Web configurator: form <-> YAML <-> load_config round trip, station list, the preview endpoints on a small
synthetic scene (offline: the ephemerides committed in data/rinex) and the page's JavaScript in Qt's engine."""
import json
import os
import shutil
import subprocess
import threading

import numpy as np
import pytest

from gnss_sim_core.config import DEFAULTS, load_config
from gnss_sim_core.links import RadioLink, make_link
from gnss_sim_core.scene import CONCRETE, GROUND, Scene, box, quad
from gnss_sim_tools.webconfig import schema, stations
from gnss_sim_tools.webconfig.app import create_app
from gnss_sim_tools.webconfig.preview import Engine, parse_utc

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
NAV = os.path.join(REPO, 'data', 'rinex', 'BRDC00IGS_R_20263170000_01D_MN.rnx.gz')
START = '2026-11-13T10:20:00Z'


@pytest.fixture(scope='module')
def work(tmp_path_factory):
    """a synthetic scene (ground, one 12 m building) and a base YAML that needs no network."""
    d = tmp_path_factory.mktemp('webconfig')
    sc = Scene().add(*quad([-80, -80, 0], [80, -80, 0], [80, 80, 0], [-80, 80, 0]), GROUND)
    sc.add(*box([10, -30, 0], [30, 30, 12]), CONCRETE)
    scene = str(d / 'scene.npz')
    sc.save_npz(scene)
    cfg = str(d / 'base.yaml')
    with open(cfg, 'w') as fh:
        fh.write('origin: {lat: 40.283644, lon: -3.821479, h: 730.0}\nconstellations: [G, R, E]\n'
                 'ephemeris: {rinex: [%s]}\natmosphere: {troposphere: {source: standard}}\n'
                 'visibility: {ray_backend: numpy}\n'
                 'session: {start_utc: "%s", duration_s: 60.0, scene: %s, rover_xy: [-30.0, 0.0]}\n' % (NAV, START, scene))
    return dict(dir=str(d), scene=scene, config=cfg)


def _same(a, b):
    return json.dumps(schema._plain(a), sort_keys=True) == json.dumps(schema._plain(b), sort_keys=True)


# ------------------------------------------------------------------ form <-> YAML <-> load_config
def test_default_form_round_trip(tmp_path):
    form = schema.form_from_config(DEFAULTS)
    assert set(schema.FIELDS) <= set(form) and form['elevation_mask_deg'] == 10.0
    cfg = schema.build_config(DEFAULTS, form)
    assert _same(cfg, load_config())                     # an untouched form changes nothing
    p = tmp_path / 's.yaml'
    p.write_text(schema.dump_yaml(cfg, 'test'))
    assert _same(load_config(str(p)), cfg)


def test_edited_form_round_trip(tmp_path, work):
    eng = Engine()
    base = schema._plain(load_config(os.path.join(REPO, 'config', 'urjc.yaml')))
    form = schema.form_from_config(base)
    form.update({'session.start_utc': START, 'session.duration_s': 120, 'session.scene': work['scene'],
                 'session.rover_xy': [-30.0, 5.0], 'constellations': ['G', 'E'], 'elevation_mask_deg': 15,
                 'atmosphere.troposphere.source': 'values', 'atmosphere.troposphere.values.pressure_hpa': 940.0,
                 'atmosphere.session_seed': '', 'seed': 7, 'receiver.atmosphere.ionosphere_model': 'klobuchar',
                 'corrections.source': 'radio', 'corrections.base.world_xy': [50.0, 0.0],
                 'corrections.radio.freq_mhz': 433.0, 'corrections.radio.rays.wall_reflections': False})
    cfg = schema.build_config(base, form, eng.resolve_base)
    assert cfg['constellations'] == ['G', 'E'] and cfg['elevation_mask_deg'] == 15.0 and cfg['seed'] == 7
    assert cfg['atmosphere']['session_seed'] is None
    assert cfg['atmosphere']['geoid_undulation_m'] == 50.2          # a key of urjc.yaml outside the edits is kept
    c = cfg['corrections']
    assert (c['source'], c['link'], c['base']['placement']) == ('radio', 'radio', 'world')
    # the base of the world: the geodetic position of the clicked point on the scene's ground
    from gnss_sim_core.frames import LocalFrame
    fr = LocalFrame.from_origin(cfg['origin'])
    assert np.allclose(fr.geodetic2enu(c['base']['lat'], c['base']['lon'], c['base']['h']), [50, 0, 0], atol=1e-3)
    assert c['base']['datum'] == 'ITRF'
    p = tmp_path / 'radio.yaml'
    p.write_text(schema.dump_yaml(cfg, 'test'))
    back = load_config(str(p))
    assert _same(back, cfg)
    lk = make_link(back, fr, eng.scene(work['scene'])['backend'])
    assert isinstance(lk, RadioLink) and lk.model == 'rays' and lk.f == 433.0 and not lk.rays.walls
    assert np.allclose(lk.base, [50, 0, 2.0], atol=1e-3)


def test_base_placements():
    eng = Engine()
    assert len(eng.stations['stations']) > 100, 'data/ign/ergnss_stations.json missing'
    base = schema._plain(load_config())
    form = schema.form_from_config(base)
    form.update({'corrections.source': 'ntrip', 'corrections.base.placement': 'cercana3'})
    b = schema.build_config(base, form, eng.resolve_base)['corrections']['base']
    assert b['station'] == 'MAD13M' and (b['lat'], b['lon']) == (40.41, -3.69)     # nearest ERGNSS station to URJC
    form.update({'corrections.base.placement': 'ign_station', 'corrections.base.station': 'YEBE3M'})
    cfg = schema.build_config(base, form, eng.resolve_base)
    assert (cfg['corrections']['base']['lat'], cfg['corrections']['base']['lon']) == (40.52, -3.09)
    assert eng.baseline(cfg)['baseline_km'] == pytest.approx(67.4, abs=1.0) and not eng.baseline(cfg)['can_fix']
    form.update({'corrections.base.placement': 'custom', 'corrections.base.lat': 48.85, 'corrections.base.lon': 2.35,
                 'corrections.base.h': 80.0})
    b = schema.build_config(base, form, eng.resolve_base)['corrections']['base']
    assert (b['station'], b['lat'], b['lon'], b['h']) == (None, 48.85, 2.35, 80.0)
    form['corrections.base.lat'] = 123.0
    with pytest.raises(ValueError):
        schema.build_config(base, form, eng.resolve_base)
    form.update({'corrections.source': 'radio', 'corrections.base.world_xy': None})
    with pytest.raises(ValueError):                           # the base of the world must be clicked
        schema.build_config(base, form, eng.resolve_base)
    form['constellations'] = []
    with pytest.raises(ValueError):
        schema.build_config(base, form)


def test_sourcetable_parsing():
    text = ('SOURCETABLE 200 OK\r\n\r\nCAS;192.148.213.42;2102;2102;IGN;1;ESP;0.00;0.00;0.0.0.0;0;\r\n'
            'NET;ERGNSS;Instituto Geografico Nacional;B;N;x;y;z;\r\n'
            'STR;YEBE3M;Yebes - IGS;RTCM3.2;1006(10), 1075(1);2;GNSS;ERGNSS;ESP;40.52;-3.09;1;0;;;B;N;8000;\r\n'
            'STR;ABAN3M;Abanilla;RTCM3.2;1006(10);2;GNSS;REGAM;ESP;38.18;-1.05;1;0;;;B;N;8000;\r\n'
            'STR;EPHEM;Ephemeris;RTCM3.2;1019;2;GNSS;ERGNSS;ESP;0.00;0.00;1;0;;;B;N;8000;\r\nENDSOURCETABLE\r\n')
    st, nets = stations.parse_sourcetable(text)
    assert [s['mountpoint'] for s in st] == ['YEBE3M', 'ABAN3M'] and nets == {'ERGNSS': 'Instituto Geografico Nacional'}
    assert st[0] == dict(mountpoint='YEBE3M', station='YEBE', name='Yebes - IGS', network='ERGNSS', country='ESP',
                         lat=40.52, lon=-3.09, format='RTCM3.2', systems='GNSS')
    s, km = stations.nearest(st, 38.0, -1.0)
    assert s['mountpoint'] == 'YEBE3M' and km > 200                  # the regional station is not CERCANA3's
    assert stations.nearest(st, 38.0, -1.0, None)[0]['mountpoint'] == 'ABAN3M'
    assert stations.nearest([], 38.0, -1.0) == (None, None)
    assert parse_utc('2026-11-13T10:20:00Z') == 1794565200.0 and parse_utc('2026-11-13 10:20') == 1794565200.0


# ------------------------------------------------------------------ endpoints
@pytest.fixture(scope='module')
def client(work):
    app = create_app(work['config'], work['scene'], os.path.join(work['dir'], 'saved'))
    c = app.test_client()
    d = c.get('/api/init').get_json()
    return c, d


def _post(client, url, form, **kw):
    c, d = client
    return c.post(url, json=dict(base=d['base'], form=form, **kw)).get_json()


def test_endpoints_sky_and_series(client, work):
    c, d = client
    assert d['form']['session.scene'] == work['scene'] and len(d['schema']) == 5 and d['stations']['stations']
    form = dict(d['form'])
    sky = _post(client, '/api/preview/sky', form)
    assert 'error' not in sky, sky
    st = sky['stats']
    assert st['n_above'] > 15 and st['n_used'] >= 6 and st['fix'] and 0.3 < st['hdop'] < 5 and 0 < st['sigma_h_m'] < 50
    assert not sky['rover']['roofed'] and sky['time_utc'] == START and sky['notes'] == []
    assert {s['state'] for s in sky['sats']} >= {'los', 'blocked'}          # the building east of the rover blocks some
    inside = dict(form, **{'session.rover_xy': [20.0, 0.0]})
    s2 = _post(client, '/api/preview/sky', inside)
    assert s2['rover']['roofed'] and s2['stats']['n_blocked'] > st['n_blocked']
    ser = _post(client, '/api/preview/series', form)
    assert len(ser['rows']) == 13 and ser['rows'][-1]['t'] == 60.0 and all(r['n_tracked'] > 4 for r in ser['rows'])
    meta = c.get('/api/scene?path=' + work['scene']).get_json()
    assert meta['extent'][0] < -80 and meta['ground_extent'] == [-80.0, 80.0, -80.0, 80.0]
    png = c.get('/api/scene/topview.png?path=' + work['scene'])
    assert png.status_code == 200 and png.data[:8] == b'\x89PNG\r\n\x1a\n'
    assert c.get('/api/scene/topview.png?path=/etc/passwd').status_code == 404
    assert c.get('/').status_code == 200 and b'Configurador' in c.get('/').data


def test_endpoints_radio_and_save(client, work):
    c, d = client
    form = dict(d['form'], **{'corrections.source': 'radio'})
    assert 'Marque' in _post(client, '/api/preview/coverage', form)['error']
    assert 'error' not in _post(client, '/api/preview/sky', form)            # the sky does not need the base
    form['corrections.base.world_xy'] = [-60.0, 0.0]
    cov = _post(client, '/api/preview/coverage', form, resolution_m=8.0)
    assert 'error' not in cov, cov
    assert cov['model'] == 'rays' and cov['image'].startswith('data:image/png;base64,') and cov['nx'] * cov['ny'] > 300
    pt = cov['point']['models']
    assert pt['rays']['los'] and pt['rays']['margin_db'] > 30 and 'log_distance' in pt
    # behind the building the link is weaker than in front of it at a similar distance
    behind = _post(client, '/api/preview/coverage', dict(form, **{'session.rover_xy': [50.0, 0.0]}), resolution_m=8.0)
    front = _post(client, '/api/preview/coverage', dict(form, **{'session.rover_xy': [-60.0, 80.0]}), resolution_m=8.0)
    assert not behind['point']['models']['rays']['los']
    assert behind['point']['models']['rays']['power_dbm'] < front['point']['models']['rays']['power_dbm'] - 5
    bl = _post(client, '/api/preview/baseline', form)
    assert bl['baseline_km'] == pytest.approx(0.030, abs=0.002) and bl['can_fix'] and bl['cercana3']['station']
    y = _post(client, '/api/yaml', form, filename='mi sesión')
    assert y['filename'] == 'mi_sesión.yaml' and 'world_xy: [-60.0, 0.0]' in y['yaml'] and len(y['commands']) >= 4
    assert any('corrections:=radio link:=radio' in k['cmd'] for k in y['commands'])
    sv = _post(client, '/api/save', form, filename='../../evil.yaml')
    assert sv['path'] == os.path.join(work['dir'], 'saved', 'evil.yaml') and os.path.exists(sv['path'])
    back = load_config(sv['path'])
    assert back['corrections']['source'] == 'radio' and back['session']['scene'] == work['scene']
    ld = c.post('/api/load', json=dict(path=sv['path'])).get_json()
    assert ld['form']['corrections.base.world_xy'] == [-60.0, 0.0] and ld['form']['corrections.source'] == 'radio'
    up = c.post('/api/load', json=dict(yaml=open(sv['path']).read(), name='x.yaml')).get_json()
    assert up['form']['corrections.radio.freq_mhz'] == 868.0
    assert 'error' in c.post('/api/load', json=dict(path='/etc/passwd')).get_json()
    assert 'error' in _post(client, '/api/preview/sky', dict(form, **{'session.scene': '/etc/passwd'}))


def test_check_cli_and_static_run(work, tmp_path):
    from gnss_sim_tools.webconfig.__main__ import check
    eng = Engine()
    base = schema._plain(load_config(work['config']))
    form = schema.form_from_config(base)
    form.update({'corrections.source': 'radio', 'corrections.base.world_xy': [-60.0, 0.0], 'session.duration_s': 40,
                 'corrections.radio.shadowing_db': 0.0})
    p = tmp_path / 'run.yaml'
    p.write_text(schema.dump_yaml(schema.build_config(base, form, eng.resolve_base), 'test'))
    import io
    res = check(str(p), run=True, out=io.StringIO())
    assert res['sky']['n_used'] >= 6 and res['radio_coverage']['covered_fraction'] > 0.5
    r = res['static_rover_run']
    assert r['epochs'] == 40 and r['link_delivered'] == 1.0 and r['states']['RTK fixed'] > 0.3
    assert r['time_to_first_fix_s'] is not None and r['herr_fixed_median_m'] < 0.1


# ------------------------------------------------------------------ the page's JavaScript without a browser
def _build_jsrun(tmp):
    if not all(shutil.which(x) for x in ('g++', 'pkg-config', 'curl')):
        return None
    if subprocess.run(['pkg-config', '--exists', 'Qt6Qml']).returncode:
        return None
    src = os.path.join(HERE, 'js', 'jsrun.cpp')
    moc = next((m for m in ('/usr/lib/qt6/libexec/moc', shutil.which('moc') or '') if m and os.path.exists(m)), None)
    if moc is None:
        return None
    flags = subprocess.run(['pkg-config', '--cflags', '--libs', 'Qt6Qml'], capture_output=True, text=True).stdout.split()
    exe = os.path.join(tmp, 'jsrun')
    try:
        subprocess.run([moc, src, '-o', os.path.join(tmp, 'jsrun.moc')], check=True)
        subprocess.run(['g++', '-std=c++17', '-fPIC', '-I' + tmp, src, '-o', exe] + flags, check=True)
    except subprocess.CalledProcessError:
        return None
    return exe


def run_page_scenario(exe, url, out_json, date, workdir):
    """the page's app.js driven by tests/js/scenario.js in Qt's JavaScript engine against a running server."""
    static = os.path.join(REPO, 'gnss_sim_tools', 'gnss_sim_tools', 'webconfig', 'static')
    js = os.path.join(HERE, 'js')
    parts = [open(os.path.join(js, 'dom_stub.js')).read(),
             "__base = %s; var OUT = %s; var DATE = %s; __loadPage(%s, %s);" % tuple(json.dumps(x) for x in (
                 url, out_json, date, os.path.join(static, 'index.html'), os.path.join(static, 'style.css'))),
             open(os.path.join(static, 'app.js')).read(), open(os.path.join(js, 'scenario.js')).read()]
    allp = os.path.join(workdir, 'all.js')
    with open(allp, 'w') as fh:
        fh.write('\n'.join(parts))
    return subprocess.run([exe, allp], capture_output=True, text=True, timeout=900,
                          env=dict(os.environ, QT_QPA_PLATFORM='offscreen'))


def test_page_javascript(tmp_path):
    """default -> NTRIP (CERCANA3, an IGN station, a click on the schematic map) -> radio (base and rover clicked on
    the scene, coverage) -> save -> future date, on the URJC scene with the validation configuration (offline)."""
    exe = _build_jsrun(str(tmp_path))
    if exe is None:
        pytest.skip('needs g++, curl and the Qt 6 QML development files (QJSEngine)')
    from werkzeug.serving import make_server
    start = tmp_path / 'start.yaml'          # the validation configuration at the day of its committed data
    start.write_text('include: %s\nsession: {start_utc: "2026-11-13T11:00:00Z"}\n'
                     % os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    app = create_app(str(start), None, str(tmp_path / 'saved'))
    srv = make_server('127.0.0.1', 0, app, threaded=True)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        out = str(tmp_path / 'out.json')
        r = run_page_scenario(exe, 'http://127.0.0.1:%d' % srv.server_port, out, '2026-11-13', str(tmp_path))
        assert os.path.exists(out), r.stdout + r.stderr
        d = json.load(open(out))
    finally:
        srv.shutdown()
    assert d['errors'] == [] and r.returncode == 0, r.stdout + r.stderr
    assert len(d['checks']) >= 20 and all(c['ok'] for c in d['checks']), [c for c in d['checks'] if not c['ok']]
    assert os.path.exists(tmp_path / 'saved' / 'prueba_js.yaml')
    assert load_config(str(tmp_path / 'saved' / 'prueba_js.yaml'))['corrections']['source'] == 'radio'
