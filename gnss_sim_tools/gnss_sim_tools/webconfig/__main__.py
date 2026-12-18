"""Local web configurator of a gnss_sim session.

    python -m gnss_sim_tools.webconfig [--port 8765] [--config config/urjc.yaml] [--scene scene.npz]
    python -m gnss_sim_tools.webconfig --check session.yaml      # the same previews on the terminal, no server

Open http://127.0.0.1:8765 : choose the date, the weather, the receiver and the RTK base and link, look at the
previews computed by the simulator (sky plot, fix quality, radio coverage, baseline) and save a YAML for
load_config, the tools and the ROS nodes. The page is in Spanish.
"""
import argparse
import json
import sys


def check(path, run=True, out=sys.stdout):
    """print the previews of a saved session (sky and fix at the rover point, link, static-rover RTK run)."""
    from gnss_sim_core.config import load_config

    from . import schema
    from .preview import Engine
    cfg = schema._plain(load_config(path))
    eng = Engine()
    sky = eng.sky(cfg)
    res = dict(session=dict(start_utc=sky['time_utc'], duration_s=cfg['session']['duration_s'],
                            scene=cfg['session'].get('scene'), rover=sky['rover']),
               notes=[n['text'] for n in sky['notes']], weather=sky['met'], sky=sky['stats'],
               satellites=['%s az %5.1f el %4.1f %-8s %-13s %s' % (
                   s['prn'], s['az'], s['el'], s['state'], s['path'],
                   '%.0f dB-Hz%s' % (s['cn0'], ' used' if s['used'] else '') if s['tracked'] else '-')
                   for s in sky['sats']])
    if cfg['corrections']['source'] != 'off':
        res['baseline'] = {k: v for k, v in eng.baseline(cfg).items() if k not in ('origin',)}
    if cfg['corrections']['source'] == 'radio':
        res['radio_link_at_rover'] = eng.link_point(cfg)
        if cfg['session'].get('scene'):
            cov = eng.coverage(cfg)
            res['radio_coverage'] = dict(cov['stats'], resolution_m=cov['resolution_m'], model=cov['model'])
    if run:
        r = eng.static_run(cfg)
        res['static_rover_run'] = {k: v for k, v in r.items() if k != 'series'}
    json.dump(res, out, indent=1, ensure_ascii=False)
    out.write('\n')
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='127.0.0.1', help='interface to listen on (default: this machine only)')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--config', help='YAML the form starts from (default: config/urjc.yaml)')
    ap.add_argument('--scene', help='scene npz (default: data/urjc/urjc_scene_v2.npz)')
    ap.add_argument('--save-dir', help='where the page writes the YAML files (default: config/sessions)')
    ap.add_argument('--check', metavar='YAML', help='print the previews of a saved session and exit')
    ap.add_argument('--no-run', action='store_true', help='with --check: skip the static-rover RTK run')
    a = ap.parse_args(argv)
    if a.check:
        check(a.check, run=not a.no_run)
        return
    from .app import create_app
    app = create_app(a.config, a.scene, a.save_dir, extra_scenes=[a.scene] if a.scene else ())
    print('gnss_sim webconfig: http://%s:%d' % (a.host, a.port))
    app.run(host=a.host, port=a.port, threaded=True, debug=False)


if __name__ == '__main__':
    main()
