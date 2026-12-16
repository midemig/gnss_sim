import os

from gnss_sim_core.config import load_config
from gnss_sim_core.simulator import GnssSimulator

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def test_include_and_validation_config():
    live = load_config(os.path.join(REPO, 'config', 'urjc.yaml'))
    val = load_config(os.path.join(REPO, 'config', 'urjc_validation.yaml'))
    assert not live['ephemeris']['rinex']                       # live: automatic ephemerides of the simulated date
    assert val['ephemeris']['rinex'][0].endswith('BRDC00IGS_R_20263170000_01D_MN.rnx.gz')
    assert os.path.exists(val['ephemeris']['rinex'][0])
    assert val['constellations'] == live['constellations'] == ['G', 'R']
    assert val['receiver']['atmosphere']['ionosphere_model'] == 'dual_frequency'
    assert val['atmosphere']['troposphere']['source'] == 'open_meteo' and val['ephemeris']['truth'] == 'precise'
    assert val['atmosphere']['troposphere']['cache_dir'].endswith('data/meteo')


def test_automatic_ephemerides_are_lazy(tmp_path):
    cfg = load_config(overrides={'ephemeris': {'rinex': [], 'cache_dir': str(tmp_path)}})
    sim = GnssSimulator(cfg)                                    # no download at construction
    assert sim.auto_eph is not None and len(sim.prns) == 0 and not os.listdir(tmp_path)
