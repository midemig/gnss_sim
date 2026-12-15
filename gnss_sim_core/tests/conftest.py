import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
DATA = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'data')
NAV = os.path.join(DATA, 'rinex', 'BRDC00IGS_R_20263170000_01D_MN.rnx.gz')
SP3 = os.path.join(DATA, 'sp3', 'IGS0OPSRAP_20263170000_01D_15M_ORB.SP3.gz')


@pytest.fixture(scope='session')
def nav():
    from gnss_sim_core.rinex import NavData
    return NavData.from_files(NAV)
