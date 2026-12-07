"""Object-level 3D shape for the rover mapper's new objects: per-scan ground, the points standing on it,
trunk fits, shape categories and a promotion gate. No ROS; rover_mapper.py feeds it keyframes.

Heights: each keyframe's levelled points get their height above that scan's own ground, a plane fitted
to its lowest returns within ground_range_m ('plane', flat sites) or the lowest return in the 3x3 m around
each point ('local', terrain). Merged across keyframes in the map frame, raw heights carry every scan's
levelling error (1 deg is 0.26 m at 15 m) and stretch a 0.9 m barrier to 2 m; against the scan's own
ground the object and the ground under it tilt together.

ObjectCloud keeps the points between min_h and max_h, within keep_range_m of the rover, in the map frame
with the keyframe they came from; reset() and add() follow the mapper's grid rebuilds. describe() takes
the occupancy grid's object labels and returns, per label, from the points over that footprint:
  top        97th-percentile height
  bands      footprint area (m2) in height bands: low 0.2-0.9, mid 0.9-1.7, up 1.7-2.6, high above 2.6
  looks      keyframes that saw it
  trunk      circle fit to the largest cluster of points under the crown (0.4-1.6 m): algebraic (Kasa)
             start, Gauss-Newton on the geometric distance. A tree's trunk as a cylinder with a vertical
             axis, the 2D case of Vishwanatha's branch cylinders (ASU 2022)
classify() turns those and the footprint into tree / container / car / barrier / unknown.

Promoter (two-phase gate after Prashar, ASU 2026): an object is 'tentative' until its centre, size and
top held still (within the thresholds) over promote_window updates that each had new keyframes behind
them, then 'confirmed' for good; its category is the vote over its updates."""
import math
from collections import Counter, deque

import numpy as np
from scipy import ndimage

BANDS = (('low', 0.2, 0.9), ('mid', 0.9, 1.7), ('up', 1.7, 2.6), ('high', 2.6, 99.0))
TRUNK_SLICE = (0.4, 1.6)


def ground_plane(body, rng=25.0, cell=2.0, tol=0.2):
    """(a, b, c) of z = a x + b y + c through the scan's lowest returns per cell within rng, robustly;
    (0, 0, 0) if too few cells see the ground."""
    r = np.hypot(body[:, 0], body[:, 1])
    p = body[(r < rng) & (r > 1.0)]
    if len(p) < 50:
        return 0.0, 0.0, 0.0
    ij = np.floor(p[:, :2] / cell).astype(np.int64)
    key = ij[:, 0] * 100003 + ij[:, 1]
    order = np.lexsort((p[:, 2], key))
    first = np.r_[True, key[order][1:] != key[order][:-1]]
    g = p[order][first]
    g = g[g[:, 2] < 0.5]                              # a cell whose lowest return is that high saw no ground
    if len(g) < 6:
        return 0.0, 0.0, 0.0
    keep = np.ones(len(g), bool)
    coef = np.zeros(3)
    for _ in range(4):
        A = np.c_[g[keep, 0], g[keep, 1], np.ones(keep.sum())]
        coef = np.linalg.lstsq(A, g[keep, 2], rcond=None)[0]
        res = g[:, 2] - (g[:, 0] * coef[0] + g[:, 1] * coef[1] + coef[2])
        new = np.abs(res) < tol
        if new.sum() < 6 or (new == keep).all():
            break
        keep = new
    return float(coef[0]), float(coef[1]), float(coef[2])


def local_ground(body, half=64):
    """Ground under each point: the lowest return in its 1 m cell and the 8 around it."""
    ij = np.floor(body[:, :2]).astype(np.int64) + half
    ok = (ij >= 0).all(1) & (ij < 2 * half).all(1)
    g = np.full((2 * half, 2 * half), np.inf)
    np.minimum.at(g, (ij[ok, 1], ij[ok, 0]), body[ok, 2])
    g = ndimage.minimum_filter(g, size=3, mode='constant', cval=np.inf)
    out = np.full(len(body), np.nan)
    out[ok] = g[ij[ok, 1], ij[ok, 0]]
    return out


def heights(body, mode='plane'):
    if mode == 'plane':
        a, b, c = ground_plane(body)
        return body[:, 2] - (a * body[:, 0] + b * body[:, 1] + c)
    return body[:, 2] - local_ground(body)


def fit_circle(xy, iters=15):
    """(cx, cy, r, rms) of the circle nearest the points in the geometric sense, or None."""
    if len(xy) < 8:
        return None
    m = xy.mean(0)
    q = xy - m
    A = np.c_[2 * q, np.ones(len(q))]
    try:
        sol = np.linalg.lstsq(A, (q ** 2).sum(1), rcond=None)[0]
    except np.linalg.LinAlgError:
        return None
    c = sol[:2]
    r = math.sqrt(max(sol[2] + c @ c, 1e-6))
    for _ in range(iters):
        d = q - c
        dist = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
        res = dist - r
        J = np.c_[-d / dist[:, None], -np.ones(len(q))]
        try:
            step = np.linalg.lstsq(J, -res, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None
        c, r = c + step[:2], r + step[2]
        if np.abs(step).max() < 1e-5:
            break
    if not (np.isfinite(c).all() and np.isfinite(r)) or r <= 0:
        return None
    rms = float(np.sqrt(np.mean((np.linalg.norm(q - c, axis=1) - r) ** 2)))
    return float(c[0] + m[0]), float(c[1] + m[1]), float(r), rms


def trunk(xy, h, res=0.25, max_r=0.5):
    """Trunk circle from the points under the crown: the largest connected cluster in the slice, if it is
    narrow, well fitted and seen from enough of its sides to pin the centre."""
    s = (h >= TRUNK_SLICE[0]) & (h <= TRUNK_SLICE[1])
    if s.sum() < 15:
        return None
    p = xy[s]
    ij = np.floor((p - p.min(0)) / res).astype(np.int64)
    img = np.zeros(ij.max(0) + 1, bool)
    img[ij[:, 0], ij[:, 1]] = True
    lab, n = ndimage.label(img, np.ones((3, 3)))
    if n == 0:
        return None
    pl = lab[ij[:, 0], ij[:, 1]]
    big = np.bincount(pl)[1:].argmax() + 1
    q = p[pl == big]
    if len(q) < 15 or np.ptp(q, axis=0).max() > 2 * max_r + 2 * res:
        return None
    f = fit_circle(q)
    if f is None:
        return None
    cx, cy, r, rms = f
    if not (0.04 <= r <= max_r) or rms > 0.05 + 0.15 * r:
        return None
    ang = np.arctan2(q[:, 1] - cy, q[:, 0] - cx)
    arc = len(np.unique(np.floor((ang + math.pi) / (math.pi / 6)).astype(int)))   # 30 deg sectors seen
    if arc < 3:
        return None
    return {'e': round(cx, 3), 'n': round(cy, 3), 'r': round(r, 3), 'rms': round(rms, 3), 'points': int(len(q)), 'arc_deg': arc * 30}


def classify(L, W, top, bands, tr):
    """Category from the footprint (L >= W, m), the robust top (m), band areas (m2) and the trunk fit."""
    if tr is not None and top >= 2.5:
        return 'tree'
    if top >= 3.5 and L <= 8.0 and bands['high'] >= 1.5:
        return 'tree'
    if 2.1 <= top <= 3.4 and 4.0 <= L <= 8.0 and 1.6 <= W <= 3.6 and bands['up'] >= 0.5 * max(bands['low'], 0.1):
        return 'container'
    if top <= 1.15 and (W <= 1.3 or L >= 3.5 * W):
        return 'barrier'                                 # a low wall or a row of jersey barriers, long and thin
    # a car seen from one side is a thin strip of its length, as tall as the car
    if 1.15 < top <= 2.1 and 2.0 <= L <= 6.5 and W <= 3.0:
        return 'car'
    return 'unknown'


class ObjectCloud:
    def __init__(self, mode='plane', min_h=0.15, max_h=8.0, keep_range_m=30.0, voxel=0.1, compact_every=20):
        self.mode, self.min_h, self.max_h, self.keep_range, self.voxel = mode, min_h, max_h, keep_range_m, voxel
        self.compact_every = compact_every
        self.reset()

    def reset(self):
        self.parts, self.cache, self.k, self.since = [], None, 0, 0

    def compact(self):
        """One point per map-frame voxel (x, y, height), keeping the newest keyframe that saw it: repeated
        views of the same surfaces add no shape, and describe() costs per point."""
        P = np.vstack(self.parts)
        q = np.floor(P[:, :3] / self.voxel).astype(np.int64)
        key = ((q[:, 0] + 1_000_000) * 2_000_000 + (q[:, 1] + 1_000_000)) * 1024 + np.clip(q[:, 2], 0, 1023)
        order = np.lexsort((P[:, 3], key))
        last = np.r_[key[order][1:] != key[order][:-1], True]
        self.parts, self.cache, self.since = [P[order][last]], None, 0

    def add(self, body, x, y, th, lidar_xy=(0.0, 0.0)):
        """One keyframe: levelled body points (z up, body origin) and its map pose."""
        h = heights(body, self.mode)
        r = np.hypot(body[:, 0] - lidar_xy[0], body[:, 1] - lidar_xy[1])
        s = (h > self.min_h) & (h < self.max_h) & (r < self.keep_range) & np.isfinite(h)
        b, h = body[s], h[s]
        if len(b):
            v = np.floor(np.c_[b[:, :2], h] / self.voxel).astype(np.int64)
            _, idx = np.unique(v, axis=0, return_index=True)
            b, h = b[idx], h[idx]
        c, sn = math.cos(th), math.sin(th)
        w = np.c_[b[:, 0] * c - b[:, 1] * sn + x, b[:, 0] * sn + b[:, 1] * c + y, h, np.full(len(b), self.k)]
        self.parts.append(w.astype(np.float32))
        self.k += 1
        self.since += 1
        self.cache = None
        if self.since >= self.compact_every:
            self.compact()

    def points(self):
        if self.cache is None:
            self.cache = np.vstack(self.parts) if self.parts else np.zeros((0, 4), np.float32)
        return self.cache

    def low_cells(self, n, origin, res, lo=0.2, hi=2.0, min_points=3):
        """Grid (n x n, row = y) of cells with at least min_points returns between lo and hi above the ground."""
        P = self.points()
        out = np.zeros(n * n, np.int32)
        if len(P):
            s = (P[:, 2] >= lo) & (P[:, 2] < hi)
            ox, oy = np.broadcast_to(np.asarray(origin, float), (2,))
            cx = np.floor((P[s, 0] - ox) / res).astype(np.int64)
            cy = np.floor((P[s, 1] - oy) / res).astype(np.int64)
            ok = (cx >= 0) & (cx < n) & (cy >= 0) & (cy < n)
            np.add.at(out, cy[ok] * n + cx[ok], 1)
        return out.reshape(n, n) >= min_points

    def describe(self, lab, origin, res, cap=None):
        """{label: features} for the labelled object footprints (lab: int grid, row = y, col = x). cap: optional
        grid of the height above which a cell's points belong to something else (a known crown overhead)."""
        P = self.points()
        if not len(P) or lab.max() == 0:
            return {}
        n = lab.shape[0]
        grown = ndimage.grey_dilation(lab, size=(3, 3))          # one cell of slack around each footprint
        ox, oy = np.broadcast_to(np.asarray(origin, float), (2,))
        cx = np.floor((P[:, 0] - ox) / res).astype(np.int64)
        cy = np.floor((P[:, 1] - oy) / res).astype(np.int64)
        ok = (cx >= 0) & (cx < n) & (cy >= 0) & (cy < n)
        if cap is not None:
            inb = np.flatnonzero(ok)
            ok[inb[P[inb, 2] > cap[cy[inb], cx[inb]]]] = False
        lbl = np.zeros(len(P), np.int64)
        lbl[ok] = grown[cy[ok], cx[ok]]
        sel = np.nonzero(lbl)[0]
        order = sel[np.argsort(lbl[sel], kind='stable')]
        ls = lbl[order]
        cuts = np.nonzero(np.diff(ls))[0] + 1
        out = {}
        for grp in np.split(order, cuts):
            if not len(grp):
                continue
            p = P[grp].astype(np.float64)
            xy, h = p[:, :2], p[:, 2]
            cells = lambda m: len(np.unique(np.floor(xy[m] / res).astype(np.int64), axis=0)) * res * res if m.any() else 0.0
            bands = {k: round(cells((h >= lo) & (h < hi)), 2) for k, lo, hi in BANDS}
            tr = trunk(xy, h, res)
            out[int(lbl[grp[0]])] = {'top': round(float(np.percentile(h, 97)), 2), 'bands': bands,
                                     'looks': int(len(np.unique(p[:, 3]))), 'points': int(len(p)), 'trunk': tr}
        return out


class Promoter:
    def __init__(self, window=3, centre_m=0.5, size_m=0.6, top_m=0.4):
        self.window, self.centre_m, self.size_m, self.top_m = window, centre_m, size_m, top_m
        self.hist, self.state = {}, {}

    def update(self, objs):
        """Sets state, looks and the voted category on each object dict (id, center, length, width, top,
        looks, category); forgets ids that are gone."""
        live = set()
        for o in objs:
            i = o['id']
            live.add(i)
            h = self.hist.setdefault(i, deque(maxlen=max(self.window, 8)))
            if not h or o.get('looks', 0) > h[-1]['looks']:
                h.append({'c': np.array(o['center'], float), 'L': o['length'], 'W': o['width'], 'top': o.get('top', 0.0),
                          'looks': o.get('looks', 0), 'cat': o['category']})
            if self.state.get(i) != 'confirmed' and len(h) >= self.window:
                w = list(h)[-self.window:]
                c = np.array([e['c'] for e in w])
                still = (np.linalg.norm(c - c.mean(0), axis=1).max() <= self.centre_m
                         and np.ptp([e['L'] for e in w]) <= 2 * self.size_m and np.ptp([e['W'] for e in w]) <= 2 * self.size_m
                         and np.ptp([e['top'] for e in w]) <= 2 * self.top_m)
                if still:
                    self.state[i] = 'confirmed'
            o['state'] = self.state.get(i, 'tentative')
            votes = Counter(e['cat'] for e in h)
            o['category'] = max(votes, key=lambda k: (votes[k] if k != 'unknown' else votes[k] - 0.5, k == o['category']))
        for i in list(self.hist):
            if i not in live:
                del self.hist[i]
                self.state.pop(i, None)
