"""Map (world) frame -> ENU georeferencing from GNSS fixes: robust 2D rigid fit (Umeyama 1991) with RANSAC.

The 3D model and the ground truth are in a local metric frame. The fit takes pairs (GT antenna position, GNSS
fix converted to ENU) on open-sky epochs with a good fix and estimates the rotation + translation (no scale: both
frames are metric) that best maps the first onto the second. It also absorbs the mean GNSS error of the
selected epochs, which for single-point positioning is ~1 m: that is reported, not hidden.
"""
import numpy as np


def umeyama_2d(src, dst, weights=None):
    """R (2x2), t (2,) minimising sum w |dst - (R src + t)|^2."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    w = np.ones(len(src)) if weights is None else np.asarray(weights, float)
    w = w / w.sum()
    ms, md = w @ src, w @ dst
    S = ((dst - md) * w[:, None]).T @ (src - ms)
    U, _, Vt = np.linalg.svd(S)
    D = np.diag([1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    return R, md - R @ ms


def ransac_rigid_2d(src, dst, thresh=2.5, iters=2000, seed=0, min_sep=10.0):
    rng = np.random.default_rng(seed)
    n = len(src)
    best = None
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        if np.linalg.norm(src[i] - src[j]) < min_sep:
            continue
        R, t = umeyama_2d(src[[i, j]], dst[[i, j]])
        r = np.linalg.norm(dst - (src @ R.T + t), axis=1)
        inl = r < thresh
        if best is None or inl.sum() > best.sum() or (inl.sum() == best.sum() and r[inl].mean() < best_r):
            best, best_r = inl, r[inl].mean()
    R, t = umeyama_2d(src[best], dst[best])
    for _ in range(3):                       # refit on the consensus with the final threshold
        r = np.linalg.norm(dst - (src @ R.T + t), axis=1)
        best = r < thresh
        R, t = umeyama_2d(src[best], dst[best])
    r = np.linalg.norm(dst - (src @ R.T + t), axis=1)
    return R, t, best, r


def summary(R, t, inliers, resid):
    return dict(rotation_deg=float(np.rad2deg(np.arctan2(R[1, 0], R[0, 0]))), translation_m=[float(x) for x in t],
                n=int(len(resid)), n_inliers=int(inliers.sum()),
                resid_rms_m=float(np.sqrt(np.mean(resid[inliers] ** 2))),
                resid_median_m=float(np.median(resid[inliers])),
                resid_p95_all_m=float(np.percentile(resid, 95)))
