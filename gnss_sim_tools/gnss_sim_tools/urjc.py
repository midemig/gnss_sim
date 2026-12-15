"""URJC dataset glue: reference trajectories (ground truth), frames and the extracted GNSS data.

Ground truth: inout_sim/config/urjc_<seq>_trajectory.txt, base_footprint in the map frame (t from the first lidar
scan stamp), made before the 2026-12-04 GT fix; old2new() (frozen in data/urjc/frames.yaml) moves it to the fixed
map frame and map2world_xy() to the Gazebo world frame, the frame of the 3D model.
"""
import os

import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(REPO, 'data', 'urjc')
TRAJ_DIR = os.environ.get('GNSS_SIM_URJC_TRAJ', os.path.expanduser('~/inout_ws/src/inout_sim/config'))
SEQS = ('gi1', 'gi2', 'gb1')


def frames():
    with open(os.path.join(DATA, 'frames.yaml')) as fh:
        return yaml.safe_load(fh)


def old2new(P, fr=None):
    fr = fr or frames()
    P = np.asarray(P, float)
    A = np.c_[P[:, :2], np.ones(len(P))]
    return np.c_[P[:, :2] + A @ np.array(fr['old2new_cxy']), P[:, 2] + A @ np.array(fr['old2new_cz'])]


def map2world_xy(xy, fr=None):
    fr = fr or frames()
    d = np.atleast_2d(xy) - np.array(fr['map2world_t0'])
    c, s = np.cos(-fr['map2world_conv_rad']), np.sin(-fr['map2world_conv_rad'])
    return np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]]


def map_yaw_to_world(yaw, fr=None):
    fr = fr or frames()
    return yaw - fr['map2world_conv_rad']


def load_gt(seq, first_scan_stamp):
    """-> dict(t (POSIX), xy_world (n,2), z_map (n,), yaw_world (n,), xyz_map (n,3))."""
    a = np.loadtxt(os.path.join(TRAJ_DIR, 'urjc_%s_trajectory.txt' % seq))
    fr = frames()
    p = old2new(a[:, 1:4], fr)
    qx, qy, qz, qw = a[:, 4:8].T
    yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    # old2new is affine: its linear part also rotates headings slightly; apply its rotation to the yaw
    J = np.eye(2) + np.array(fr['old2new_cxy'])[:2].T
    yaw = yaw + np.arctan2(J[1, 0], J[0, 0])
    return dict(t=a[:, 0] + first_scan_stamp, xy_world=map2world_xy(p[:, :2], fr), z_map=p[:, 2],
                yaw_world=map_yaw_to_world(yaw, fr), xyz_map=p)


def load_gnss(seq):
    return dict(np.load(os.path.join(DATA, '%s_gnss.npz' % seq)))


def antenna_xy(gt, lever):
    """antenna position (n, 2) in the world frame from base_footprint pose and the lever arm."""
    c, s = np.cos(gt['yaw_world']), np.sin(gt['yaw_world'])
    return gt['xy_world'] + np.c_[c * lever[0] - s * lever[1], s * lever[0] + c * lever[1]]
