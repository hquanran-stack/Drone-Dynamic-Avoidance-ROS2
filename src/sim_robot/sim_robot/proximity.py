"""Short-horizon velocity selection for the dynamic Office drone demo.

The planner sees only lidar returns, odometry and the requested velocity.
Coordinates in history are in odom, so a yaw sweep isn't obstacle motion.
"""
from collections import deque
import numpy as np

from .motion_cost import clusters, movers, front_cost

RADIUS = .38  # projected tracker body including corners, tilt and a safety margin
BUFFER = .20
MAX_AGE = .32
ANGLES = np.arange(16) * np.pi/8
UNIT = np.stack((np.cos(ANGLES), np.sin(ANGLES)), axis=1)
TIMES = np.array([.18, .36, .58, .86, 1.18, 1.48])
# Integrated first-order response to a velocity step (3.5/s velocity loop).
INERTIA = (1.-np.exp(-3.5*TIMES))/3.5


class LocalAvoidance:
    def __init__(self):
        self.history = deque(maxlen=5)
        self.groups = deque(maxlen=7)
        self.moving = []
        self.front_changed = False
        self.last = None
        self.hits = None
        self.stamp = None

    def observe(self, stamp, cloud, offset, position, rotation):
        self.stamp = stamp
        if len(cloud) < 30:
            self.hits = None
            return
        hits = (cloud + offset) @ rotation.T
        keep = ((hits[:, 2] >= -.21) & (hits[:, 2] <= .24)
                & (np.abs(hits[:, 0]) < 4.) & (np.abs(hits[:, 1]) < 4.))
        hits = hits[keep, :2]
        # Keep nearest return per 2 degree sector, independent of point density.
        bins = ((np.arctan2(hits[:, 1], hits[:, 0])+np.pi)*(90./np.pi)).astype(int) % 180
        ranges = np.hypot(hits[:, 0], hits[:, 1])
        nearest = np.full(180, np.inf)
        np.minimum.at(nearest, bins, ranges)
        _, idx = np.unique(bins[ranges == nearest[bins]], return_index=True)
        self.hits = hits[ranges == nearest[bins]][idx] + position[:2]
        self.flow = np.zeros_like(self.hits)
        if self.history and stamp <= self.history[-1][0]:
            self.history.clear()
            self.groups.clear()
            self.last = None
        # Nearest-surface displacement estimates the normal component of motion.
        # Ignore changes at occlusion boundaries and small odometry/scan noise.
        for t, old in self.history:
            dt = stamp-t
            if not .23 <= dt <= .43 or not len(old):
                continue
            delta = self.hits[:, None, :] - old[None, :, :]
            index = np.argmin(np.einsum('ijk,ijk->ij', delta, delta), axis=1)
            vel = (self.hits-old[index])/dt
            speed = np.linalg.norm(vel, axis=1)
            ok = (speed > .16) & (speed < .78)
            self.flow[ok] = vel[ok]
            break
        self.history.append((stamp, self.hits))
        self.groups.append((stamp, clusters(self.hits, position[:2])))
        self.moving = movers(self.groups)
        for center, motion in self.moving:
            # Coherent motion captures transverse crossings that surface
            # normals alone miss. Never erase the rest of the scene.
            group = np.linalg.norm(self.hits-center, axis=1) < .36
            self.flow[group] = motion

    def select(self, now, position, velocity, body_xy, yaw, gate=False, cruise=None, exclude=None):
        self.front_changed = False
        if self.hits is None or not -.10 <= now-self.stamp <= MAX_AGE:
            self.last = None
            return 0., 0., 'NO_SCAN'
        c, s = np.cos(yaw), np.sin(yaw)
        rot = np.array([[c, -s], [s, c]])
        wish = rot @ body_xy
        speed = float(np.linalg.norm(wish))
        pts = self.hits-position[:2]
        if not len(pts):
            self.last = wish
            return float(body_xy[0]), float(body_xy[1]), 'CLEAR'
        vel = np.clip(velocity[:2], -2.5, 2.5)
        nearest = np.linalg.norm(pts, axis=1).min()
        # The tracked target is excluded so normal following is not boosted.
        relevant = [c for c, _ in self.moving
                    if exclude is None or np.linalg.norm(c[:2] - exclude[:2]) > .6]
        moving_near = any(np.linalg.norm(c[:2] - position[:2]) < 2.4 for c in relevant)
        # A close moving obstacle can make the learned tracker brake nearly to a
        # stop while waiting for it to clear.  When that happens, restore the
        # cruise speed along the same direction so the lidar guard can choose a
        # fast safe detour instead of inheriting the crawl.
        if cruise is not None and not gate and moving_near and cruise > speed + .25:
            if speed > .05:
                wish = wish / speed * cruise
            elif exclude is not None:
                delta = exclude[:2] - position[:2]
                distance = np.linalg.norm(delta)
                if distance > .05:
                    wish = delta / distance * cruise
            speed = float(np.linalg.norm(wish))
        # Candidate set includes hover, full braking, sidesteps and retreats.
        candidates = [wish, .65*wish, .35*wish, np.zeros(2)]
        if not gate and speed > .08:
            # Fast detours around the requested heading keep most of the forward
            # speed.  The old fixed 0.88 m/s sweep made the drone brake and creep
            # around a crossing pedestrian; these let it pass behind at speed.
            wish_unit = wish / max(speed, .01)
            left = np.array([-wish_unit[1], wish_unit[0]])
            detour_speed = min(speed, 2.5)
            for angle in (0.30, 0.55, 0.80, 1.05, -0.30, -0.55, -0.80, -1.05):
                ca, sa = np.cos(angle), np.sin(angle)
                candidates.append(detour_speed * (wish_unit * ca + left * sa))
            candidates.extend(UNIT * min(.88, speed))
        if not gate and moving_near:
            # Fast escapes remain available even when the tracker's wish has
            # collapsed (e.g. while reacquiring), so a nearby pedestrian cannot
            # overtake a drone that is only allowed to crawl away.
            candidates.extend(UNIT * min(2.5, max(speed, 1.4)))
        if not gate or nearest < .63:
            candidates.extend(UNIT * .42)
        if gate:
            # Allow recentering if the nominal cut through the gate grazes a post.
            candidates.extend([rot @ [0., .26], rot @ [0., -.26]])
        choices = np.asarray(candidates)
        # Roll out the whole trajectory. A command away from the closest hit
        # is rejected if a different obstacle blocks its escape corridor.
        path = (choices[:,None,:]*(TIMES-INERTIA)[None,:,None] + vel*INERTIA[:,None])
        horizon = np.minimum(TIMES+max(0., now-self.stamp), 1.0)
        future = pts + self.flow[None,:,:]*horizon[:,None,None]
        dx = path[:,:,0,None]-future[None,:,:,0]
        dy = path[:,:,1,None]-future[None,:,:,1]
        gaps = np.sqrt((dx*dx+dy*dy).min(axis=2)) - RADIUS
        # Do not demand instant clearance when a pedestrian is already close.
        # Reward increasing separation over the next second instead.
        required = np.minimum(BUFFER, max(.0, nearest-RADIUS-.02)+.24*TIMES)
        violation = np.maximum(0., required-gaps)
        cost = 45*violation.max(axis=1) + 16*violation.sum(axis=1)
        cost += 2.8*np.maximum(0., .28-gaps).sum(axis=1)
        cost += 1.3*np.linalg.norm(choices-wish, axis=1)
        if self.last is not None:
            cost += .28*np.linalg.norm(choices-self.last, axis=1)
        if speed > .08:
            cost += .45*np.maximum(0., -(choices @ wish)/speed)
        # Never issue a collision course when a non-intersecting path exists.
        safe = gaps.min(axis=1) >= .08
        if safe.any():
            cost[~safe] = np.inf
        initial = int(np.argmin(cost))
        for center, motion in self.moving:
            cost += front_cost(path, TIMES+max(0., now-self.stamp), center-position[:2], motion)
        best = int(np.argmin(cost))
        self.front_changed = best != initial
        self.last = choices[best]
        vx, vy = rot.T @ self.last
        state = ('CLEAR' if best == 0 else 'BRAKE' if best == 3 else
                 'RETREAT' if self.last @ wish < -.01 else
                 'SIDESTEP' if abs(vy*body_xy[0]-vx*body_xy[1]) > .08*speed or speed < .01 else 'SLOW')
        return float(vx), float(vy), ('YIELD_'+state if self.front_changed else state)
