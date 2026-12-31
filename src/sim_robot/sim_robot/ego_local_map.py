"""Short-lived point evidence for the EGO odom-frame grid."""
import numpy as np


def nearest_pose(history, stamp_ns, tolerance_ns):
    if not history:
        return None
    t, pos, rot = min(history, key=lambda sample: abs(sample[0] - stamp_ns))
    if abs(t - stamp_ns) > tolerance_ns:
        return None
    return pos, rot


def transform_registered(points, lio, odom):
    """camera_init -> body -> odom at the corresponding pose sample."""
    src, r_src = lio
    dst, r_dst = odom
    return (points - src) @ r_src @ r_dst.T + dst


def swept_returns(points, movers, target=None):
    """Sweep measured geometry, not full-height columns, over the next 0.8 s."""
    future = []
    for center, velocity in movers:
        if target is not None and np.linalg.norm(center - target) < .55:
            continue
        delta = points[:, :2] - center
        group = points[(np.einsum('ij,ij->i', delta, delta) < .36**2)
                       & (points[:, 2] > .12)]
        if len(group) < 4:
            continue
        group = group[::max(1, len(group) // 96)]
        for dt in (.2, .4, .6, .8):
            future.append(group + np.array([*velocity, 0.]) * dt)
    return np.vstack(future) if future else np.empty((0, 3))
