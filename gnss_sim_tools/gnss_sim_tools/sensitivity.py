"""Phase 1 sensitivity: re-run the validation with one parameter changed at a time and tabulate the key metrics.

    python -m gnss_sim_tools.sensitivity [--out out/sensitivity]
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np

from . import urjc

REPO = urjc.REPO
VARIANTS = [
    ('baseline', {}, None),
    ('mask 5 deg', {'elevation_mask_deg': 5.0}, None),
    ('mask 15 deg', {'elevation_mask_deg': 15.0}, None),
    ('trees at the species mesh position', {}, {'tree_anchor': 'mesh'}),
    ('no trees', {}, {'exclude': ['birch|poplar|ficus']}),
]


def summarise(m):
    C = np.array(m['confusion_el10_all'])
    out = dict(blocked_but_used=float(C[2, 0] / max(C[2].sum(), 1)),
               los_used=float(C[0, 0] / max(C[0].sum(), 1)),
               att_cn0_minus_nom=m['cn0_all'].get('attenuated/all', {}).get('minus_nominal_mean'),
               los_cn0_minus_nom=m['cn0_all'].get('LOS/all', {}).get('minus_nominal_mean'))
    for seg in ('open', 'trees', 'facade', 'transition'):
        a = [m['sequences'][s]['nominal'][seg] for s in m['sequences'] if seg in m['sequences'][s]['nominal']]
        out['%s_sim_minus_real_used' % seg] = float(np.mean([r['sim_usable_mean'] - r['real_used_mean'] for r in a]))
        out['%s_sim_minus_real_hdop' % seg] = float(np.nanmean([r['sim_hdop_median'] - r['real_hdop_median'] for r in a]))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(REPO, 'out', 'sensitivity'))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    rows = []
    for name, ov, scene_cfg in VARIANTS:
        d = os.path.join(a.out, name.replace(' ', '_'))
        args = [sys.executable, '-m', 'gnss_sim_tools.phase1', '--no-figures', '--out', d, '--override', json.dumps(ov)]
        if scene_cfg is not None:
            import yaml
            cf = os.path.join(a.out, name.replace(' ', '_') + '_scene.yaml')
            yaml.safe_dump(scene_cfg, open(cf, 'w'))
            sc = os.path.join(a.out, name.replace(' ', '_') + '_scene.npz')
            W = os.environ.get('URJC_WORLD', os.path.expanduser('~/inout_ws/src/urjc_campus_world'))
            subprocess.run([sys.executable, '-m', 'gnss_sim_tools.gazebo_scene', W + '/worlds/urjc_campus_scan.world',
                            ':'.join([W + '/models', W + '/ThirdParty/urjc-building-3-world/models',
                                      W + '/ThirdParty/urjc-trains-world/models']), sc, '--config', cf],
                           check=True, stdout=subprocess.DEVNULL)
            args += ['--scene', sc]
        subprocess.run(args, check=True, stdout=subprocess.DEVNULL)
        rows.append((name, summarise(json.load(open(os.path.join(d, 'metrics.json'))))))
    keys = list(rows[0][1])
    L = ['| variant | ' + ' | '.join(keys) + ' |', '|' + '---|' * (len(keys) + 1)]
    for name, r in rows:
        L.append('| %s | ' % name + ' | '.join('-' if r[k] is None else '%.2f' % r[k] for k in keys) + ' |')
    open(os.path.join(a.out, 'sensitivity.md'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
