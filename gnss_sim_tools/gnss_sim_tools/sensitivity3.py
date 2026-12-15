"""Phase 3 sensitivity (receiver filter parameters; all are assumptions): python -m gnss_sim_tools.sensitivity3"""
import argparse
import json
import os
import subprocess
import sys
import time

from . import urjc

REPO = urjc.REPO
NF = 'navigation_filter'
VARIANTS = [
    ('baseline', {}),
    ('reported covariance: snapshot', {'receiver': {NF: {'reported_covariance': 'snapshot'}}}),
    ('reported covariance: max', {'receiver': {NF: {'reported_covariance': 'max'}}}),
    ('smoothing 20 s', {'receiver': {NF: {'code_smoothing': {'time_s': 20.0}}}}),
    ('no code smoothing', {'receiver': {NF: {'code_smoothing': {'enabled': False}}}}),
    ('no Doppler', {'receiver': {NF: {'doppler': {'enabled': False}}}}),
    ('dynamic model pedestrian', {'receiver': {NF: {'dynamic_model': 'pedestrian'}}}),
    ('dynamic model automotive', {'receiver': {NF: {'dynamic_model': 'automotive'}}}),
    ('innovation gate 3 sigma', {'receiver': {NF: {'innovation_gate_sigma': 3.0}}}),
    ('no innovation gate', {'receiver': {NF: {'innovation_gate_sigma': 0.0}}}),
    ('cnoThresh 4 SVs >= 30 dB-Hz', {'receiver': {NF: {'cno_thresh_dbhz': 30.0, 'cno_thresh_num_svs': 4}}}),
    ('spacing 0.1 chip', {'receiver': {'dll': {'spacing_chips': 0.1}}}),
    ('concrete 0.1 m per crossing', {'materials': {'concrete': {'thickness_m': 0.1}, 'facade': {'thickness_m': 0.1}}}),
]
KEYS = [('open', 'sim_herr_med'), ('facade', 'sim_herr_med'), ('transition', 'sim_herr_med'), ('indoor', 'sim_fix_rate'),
        ('indoor', 'sim_herr_med'), ('all', 'wasserstein_m'), ('all', 'ks_stat'), ('all', 'sim_in_1sigma'),
        ('all', 'sim_in_2sigma'), ('all', 'sim_nees_mean')]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'sensitivity3'))
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    procs = []
    dirs = []
    for name, ov in VARIANTS:
        d = os.path.join(a.out, name.replace(' ', '_').replace(':', '').replace('>=', 'ge'))
        dirs.append(d)
        if not os.path.exists(os.path.join(d, 'metrics.json')):
            while sum(p.poll() is None for p in procs) >= a.jobs:
                time.sleep(2)
            procs.append(subprocess.Popen([sys.executable, '-m', 'gnss_sim_tools.phase3', '--no-figures', '--out', d,
                                           '--override', json.dumps(ov)], stdout=subprocess.DEVNULL))
    for p in procs:
        if p.wait() != 0:
            raise RuntimeError('a sensitivity run failed')
    head = ['%s %s' % k for k in KEYS]
    L = ['| variant | ' + ' | '.join(head) + ' |', '|' + '---|' * (len(head) + 1)]
    for (name, _), d in zip(VARIANTS, dirs):
        m = json.load(open(os.path.join(d, 'metrics.json')))['pooled']
        L.append('| %s | ' % name + ' | '.join('-' if m.get(g, {}).get(k) is None else '%.2f' % m[g][k]
                                                for g, k in KEYS) + ' |')
    open(os.path.join(a.out, 'sensitivity.md'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
