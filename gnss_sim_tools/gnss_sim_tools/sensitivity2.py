"""Phase 2 sensitivity: one parameter changed at a time (python -m gnss_sim_tools.sensitivity2)."""
import argparse
import json
import os
import subprocess
import sys
import time

from . import urjc

REPO = urjc.REPO
V2 = os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2.npz')
VARIANTS = [
    ('baseline', {}, V2),
    ('elevation weighting', {'receiver': {'weighting': {'model': 'elevation'}}}, V2),
    ('DLL B_L 0.25 Hz', {'receiver': {'dll': {'bl_hz': 0.25}}}, V2),
    ('correlator spacing 0.1 chip', {'receiver': {'dll': {'spacing_chips': 0.1}}}, V2),
    ('facade window fraction 0.3', {'materials': {'facade': {'window_fraction': 0.3}}}, V2),
    ('concrete 0.1 m per crossing', {'materials': {'concrete': {'thickness_m': 0.1}, 'facade': {'thickness_m': 0.1}}}, V2),
    ('foliage 0 dB/m', {'materials': {'vegetation': {'attenuation_db_per_m': 0.0}}}, V2),
    ('foliage 1.5 dB/m', {'materials': {'vegetation': {'attenuation_db_per_m': 1.5}}}, V2),
    ('vegetation from IGN MDSn', {}, os.path.join(REPO, 'data', 'urjc', 'urjc_scene_v2_ndsmveg.npz')),
    ('LHCP rejection 6 dB', {'receiver': {'antenna': {'lhcp_rejection_db': 6.0}}}, V2),
    ('no reflections', {'receiver': {'reflections': {'enabled': False}}}, V2),
    ('tracking threshold 15 dB-Hz', {'receiver': {'tracking_threshold_dbhz': 15.0, 'navigation_threshold_dbhz': 15.0}}, V2),
    ('reported covariance UERE 3 m', {'receiver': {'covariance': 'uere'}}, V2),
    ('Gazebo scene (v1)', {}, os.path.join(REPO, 'data', 'urjc', 'urjc_scene.npz')),
]
KEYS = [('open', 'sim_herr_med'), ('facade', 'sim_herr_med'), ('transition', 'sim_herr_med'), ('indoor', 'sim_fix_rate'),
        ('indoor', 'sim_herr_med'), ('facade', 'wasserstein_m'), ('all', 'sim_in_1sigma'), ('all', 'sim_nees_mean')]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'sensitivity2'))
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    rows = []
    procs = []
    for name, ov, scene in VARIANTS:
        d = os.path.join(a.out, name.replace(' ', '_').replace('/', ''))
        if not os.path.exists(os.path.join(d, 'metrics.json')):
            while sum(p.poll() is None for p in procs) >= a.jobs:
                time.sleep(2)
            procs.append(subprocess.Popen([sys.executable, '-m', 'gnss_sim_tools.phase2', '--no-figures', '--out', d,
                                           '--scene', scene, '--override', json.dumps(ov)], stdout=subprocess.DEVNULL))
    for p in procs:
        if p.wait() != 0:
            raise RuntimeError('a sensitivity run failed')
    for name, ov, scene in VARIANTS:
        d = os.path.join(a.out, name.replace(' ', '_').replace('/', ''))
        m = json.load(open(os.path.join(d, 'metrics.json')))
        r = [m['pooled'].get(g, {}).get(k) for g, k in KEYS]
        c = m['cn0_all']['all']
        rows.append((name, r + [c['rmse_db'], c['sim_lost_but_real_tracked']]))
    head = ['%s %s' % k for k in KEYS] + ['C/N0 RMSE', 'sim lost/real tracked']
    L = ['| variant | ' + ' | '.join(head) + ' |', '|' + '---|' * (len(head) + 1)]
    for name, r in rows:
        L.append('| %s | ' % name + ' | '.join('-' if v is None else '%.2f' % v for v in r) + ' |')
    open(os.path.join(a.out, 'sensitivity.md'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
