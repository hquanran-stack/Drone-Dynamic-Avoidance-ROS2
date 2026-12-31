"""Pick a temporary overflight height from measured depth in the forward corridor."""
import numpy as np


def crossing_height(clearance, rotation, altitude, ceiling, *, with_center=False):
    if clearance.rays is None or clearance.depth is None:
        return None
    depth = clearance.depth[::3,::3]
    row, col = np.nonzero((depth > .22) & (depth < 2.65))
    if len(row) < 12:
        return None
    d = depth[row, col]
    y = d*clearance.rays[0][0,3*col]
    z = d*clearance.rays[1][3*row,0]
    xyz = np.stack((d,y,z),axis=1) + clearance.mount
    heights = altitude + xyz @ rotation[2]
    # Require a lower part as well as a top. Do not choose a flying target
    # or a lintel as a low obstacle. Reject shapes cut off by the top edge.
    inside = (np.abs(xyz[:,1]) < .65) & (heights > .19)
    base = inside & (heights < .76)
    if base.sum() < 8:
        return None
    front = np.percentile(d[base], 8)
    slab = inside & (np.abs(d-front) < .38)
    if not np.any(slab):
        return None
    if np.any(slab & (row <= 1)):
        return None
    top = np.percentile(heights[slab], 99.5)
    if top < .52 or top+.35 > ceiling:
        return None
    height = min(ceiling, top+.46)
    if with_center:
        center = rotation @ np.median(xyz[slab], axis=0)
        return height, center[:2]
    return height


def visible_height(target_z, horizontal_range, camera_mount, intrinsics):
    """Upper reference for keeping the target above the bottom of a level image.

    Allow margin for attitude, target extent, and the delay between observations.
    The down-facing range guard always has priority over this view preference.
    """
    _, fy, _, cy = intrinsics
    runway = max(0., horizontal_range-camera_mount[0])
    return target_z-camera_mount[2]+max(0., cy/fy-.15)*runway


def approach_floor(history, now, position, velocity, ceiling):
    """Height required by recent front depth hits under a descending trajectory.

    Keep a short spatial memory through the blind gap between the forward and
    downward cameras. Only use this as a floor when already above a surface.
    """
    floor = 0.
    for stamp, center, height in history:
        age = now-stamp
        # Only protect a drone that is already above the surface top with body
        # clearance.  A drone passing through a gate opening below the top is
        # left alone, while one descending toward the top (including a target
        # recovery descent over a gate beam) is held at the overflight height.
        # A stale obstacle top above the drone was previously kept for up to
        # 2.6 s and injected a climb command while the gate wanted to descend.
        if not 0 <= age < 2.6 or position[2] < height - .34:
            continue
        # Reserve the displacement until the downward sensor sees the surface.
        delta = center-position[:2]
        ahead = delta-.48*velocity[:2]
        radius = .78+min(.36,age*.26)
        if min(delta@delta,ahead@ahead) < radius**2:
            floor = max(floor,height)
    return min(floor,ceiling)


def recovery_descent(age, altitude, last_target_z, below):
    """Return a temporary descent request only while the down range is clear."""
    if not .4 <= age <= 8.0 or below is None or not np.isfinite(below) or below <= .65:
        return None
    excess = altitude - max(.90, last_target_z + .18)
    if excess <= .08:
        return None
    return -min(.48, .9 * excess, .75 * (below - .65))
