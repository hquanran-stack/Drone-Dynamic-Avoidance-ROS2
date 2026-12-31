"""Estimate compact moving clusters and penalize crossing ahead of them."""
import numpy as np

LOOKAHEAD = 2.4
WIDTH = 1.15


def clusters(hits, origin):
    """Adjacent angular sectors form surfaces. Join the seam at +/- pi."""
    if len(hits) < 3:
        return []
    groups = np.split(hits, np.flatnonzero(np.linalg.norm(np.diff(hits, axis=0), axis=1) > .19)+1)
    if len(groups) > 1 and np.linalg.norm(groups[0][0]-groups[-1][-1]) < .19:
        groups[0] = np.vstack((groups.pop(), groups[0]))
    result = []
    for group in groups:
        if len(group) < 3:
            continue
        width = np.linalg.norm(np.ptp(group, axis=0))
        if not .14 < width < .88:
            continue
        center = (group.min(axis=0)+group.max(axis=0))*.5
        ray = center-origin
        radius = min(.22, width*.44)
        result.append((center+radius*ray/max(.1,np.linalg.norm(ray)), width))
    return result


def movers(history):
    if len(history) < 4:
        return []
    now, current = history[-1]
    result = []
    for center, width in current:
        offsets, times = [], []
        for t, previous in history:
            dt = now-t
            if not .05 <= dt <= .56 or not previous:
                continue
            point, size = min(previous, key=lambda g: np.linalg.norm(g[0]-center))
            if abs(width-size) <= .16 and np.linalg.norm(point-center) < .10+.84*dt:
                offsets.append(center-point)
                times.append(dt)
        if len(times) < 3 or max(times) < .29:
            continue
        dt = np.asarray(times)
        motion = (dt @ np.asarray(offsets))/(dt @ dt)
        error = np.linalg.norm(np.asarray(offsets)-dt[:,None]*motion,axis=1)
        if .14 <= np.linalg.norm(motion) <= .78 and np.median(error) < .055:
            result.append((center, motion))
    return result


def front_cost(path, times, center, velocity):
    """Asymmetric extra cost in the swept region ahead, in the local odom axes."""
    speed = np.linalg.norm(velocity)
    direction = velocity/max(.001, speed)
    delta = path-center
    along = delta @ direction
    across = np.abs(delta @ np.array([-direction[1], direction[0]]))
    # The front region follows the predicted center. Passing behind never
    # discounts the hard body clearance in the main trajectory check.
    lead = along-speed*times
    length = speed*LOOKAHEAD+.52
    front = np.clip((lead+.15)/.28,0,1) * np.clip((length-lead)/.42,0,1)
    side = np.clip((WIDTH-across)/.40,0,1)
    return 5.2*(front*side).max(axis=1) + .85*(front*side).sum(axis=1)
