import numpy as np

from gnss_sim_ros.gnss_sim_node import quat_rotate


def test_quat_rotate_yaw_90():
    s = np.sqrt(0.5)
    assert np.allclose(quat_rotate((0, 0, s, s), [1.0, 0, 0]), [0, 1.0, 0])
