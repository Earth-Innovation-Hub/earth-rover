"""Ground evidence and stopping envelopes for waypoint-driven Ackermann rovers."""
import math

import numpy as np
from scipy import ndimage


class GroundEvidence:
    """Remember no-return observations; approaching an older observation cannot erase it."""

    BINS = 120                        # bearing sectors of 3 deg

    def __init__(self, blind, reach, min_gap, look=None, drop=0.5, slope=math.tan(math.radians(20.))):
        self.blind, self.reach, self.min_gap = blind, reach, min_gap
        self.look = 2.5 * reach if look is None else look
        self.drop, self.slope = drop, slope
        self.void = self.geometry = None

    def update(self, raw, org, res, observers, blocked=None):
        """A cell without a ground return is a drop-off when, seen from somewhere the rover has been, it lies
        between ``blind`` and ``reach``, nothing stands in front of it, and the ground does not resume
        farther out on the same bearing (within ``look``, no lower than ``drop`` plus ``slope`` per metre).
        A 16-ring lidar leaves metres between its rings on flat ground, and its first ring lands well past
        the nominal blind radius on a tilted rover: no return alone marked a ring of drop-offs round the
        rover where it stood. ``blocked``: cells holding an obstacle (they shadow what is behind them)."""
        geometry = (raw.shape, tuple(org), res)
        if self.geometry != geometry:
            self.geometry = geometry
            self.void = np.zeros(raw.shape, bool)
        known = np.isfinite(raw)
        self.void &= ~known
        if not len(observers) or self.reach <= self.blind or not known.any():
            return self.void
        gaps = ~known & (ndimage.distance_transform_edt(~known) * res > self.min_gap)
        solid = np.zeros(raw.shape, bool) if blocked is None else np.asarray(blocked, bool)
        nr = math.ceil(max(self.look, self.reach) / res)
        h, w = raw.shape
        for x, y in observers:
            i = math.floor((y - org[1]) / res)
            j = math.floor((x - org[0]) / res)
            a, b = max(0, i - nr), min(h, i + nr + 1)
            c, d = max(0, j - nr), min(w, j + nr + 1)
            if a >= b or c >= d:
                continue
            dy = (org[1] + (np.arange(a, b) + .5) * res - y)[:, None]
            dx = (org[0] + (np.arange(c, d) + .5) * res - x)[None, :]
            r = np.hypot(dy, dx)
            kn, z = known[a:b, c:d], raw[a:b, c:d]
            near = kn & (r <= self.reach)
            if not near.any():
                continue                              # no ground seen from here: nothing to compare with
            z0 = float(np.median(z[near]))
            sector = (np.floor((np.arctan2(dy, dx) + math.pi) / (2 * math.pi) * self.BINS).astype(np.int64)
                      % self.BINS)
            wall = solid[a:b, c:d]
            with np.errstate(invalid='ignore'):
                ground = (kn & (z >= z0 - self.drop - self.slope * r)) | wall
            far = np.zeros(self.BINS)
            np.maximum.at(far, sector[ground], r[ground])
            far = np.maximum(far, np.maximum(np.roll(far, 1), np.roll(far, -1)))
            front = np.full(self.BINS, np.inf)
            np.minimum.at(front, sector[wall], r[wall])
            front = np.minimum(front, np.minimum(np.roll(front, 1), np.roll(front, -1)))
            self.void[a:b, c:d] |= (gaps[a:b, c:d] & (r >= self.blind) & (r <= self.reach)
                                    & (r > far[sector]) & (r < front[sector]))
        return self.void


class MeshBoundary:
    """Projected collision-mesh support, sampled in the rover map frame."""

    def __init__(self, file):
        with np.load(file, allow_pickle=False) as data:
            self.clearance = np.array(data['clearance'], dtype=float)
            self.org = np.array(data['origin'], dtype=float)
            self.res = float(data['resolution'])
        if (self.clearance.ndim != 2 or not self.clearance.size or self.org.shape != (2,)
                or not np.isfinite(self.org).all() or not math.isfinite(self.res) or self.res <= 0
                or not np.isfinite(self.clearance).all() or (self.clearance < 0).any()):
            raise ValueError(f'invalid mesh clearance raster: {file}')

    def sample(self, x, y):
        j = np.floor((x - self.org[0]) / self.res).astype(np.int64)
        i = np.floor((y - self.org[1]) / self.res).astype(np.int64)
        h, w = self.clearance.shape
        valid = (i >= 0) & (j >= 0) & (i < h) & (j < w)
        return np.where(valid, self.clearance[np.clip(i, 0, h - 1), np.clip(j, 0, w - 1)], 0.)


def stop_fan(pose, distance, radius, ds=0.15):
    """Sample straight and curved braking paths through the steering limits."""
    x, y, yaw = pose
    s = np.linspace(0., distance, max(2, math.ceil(distance / ds) + 1))
    k = np.linspace(-1 / radius, 1 / radius, 9)
    h = k[:, None] * s
    fwd = s * np.sinc(h / math.pi)
    lat = s * np.sin(h / 2) * np.sinc(h / (2 * math.pi))
    c, t = math.cos(yaw), math.sin(yaw)
    return np.stack((x + c * fwd - t * lat, y + t * fwd + c * lat, yaw + h), axis=-1)
