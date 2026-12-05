#!/usr/bin/env python3
"""Synthetic checks for objects3d.py: ground plane under a levelling error, trunk circle on a partial arc,
shape categories of a twin tree / car / container / barrier row, and the promotion gate.
python3 test_objects3d.py"""
import math

import numpy as np
from scipy import ndimage

import objects3d as o3

rng = np.random.default_rng(3)


def ground(n=6000, r=25.0, tilt_deg=(1.0, -0.6)):
    a, b = (math.tan(math.radians(t)) for t in tilt_deg)
    xy = rng.uniform(-r, r, (n, 2))
    return np.c_[xy, a * xy[:, 0] + b * xy[:, 1] + rng.normal(0, 0.02, n)], (a, b)


def box_pts(cx, cy, L, W, z0, z1, yaw=0.0, n=600):
    """Points on the four walls and the top of a box (what a lidar sees of it, roughly)."""
    u = rng.uniform(-L / 2, L / 2, n); v = rng.uniform(-W / 2, W / 2, n); z = rng.uniform(z0, z1, n)
    side = rng.integers(0, 5, n)
    u = np.where(side == 0, -L / 2, np.where(side == 1, L / 2, u))
    v = np.where(side == 2, -W / 2, np.where(side == 3, W / 2, v))
    z = np.where(side == 4, z1, z)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.c_[cx + u * c - v * s, cy + u * s + v * c, z]


def tree_pts(cx, cy, h=6.0, r_crown=2.0, r_trunk=0.18, sides=(0, 2 * math.pi)):
    a = rng.uniform(*sides, 400)
    z = rng.uniform(0.0, h * 0.7, 400)
    trunk = np.c_[cx + r_trunk * np.cos(a), cy + r_trunk * np.sin(a), z]
    d = rng.normal(size=(1500, 3)); d /= np.linalg.norm(d, axis=1)[:, None]
    crown = np.array([cx, cy, h * 0.75]) + r_crown * d
    return np.vstack([trunk, crown[crown[:, 2] > 0]])


def test_ground_plane():
    g, (a, b) = ground()
    obj = box_pts(8, 3, 4.5, 1.8, 0.15, 1.5)
    obj[:, 2] += a * obj[:, 0] + b * obj[:, 1]          # the object stands on the tilted ground
    pa, pb, pc = o3.ground_plane(np.vstack([g, obj]))
    assert abs(pa - a) < 2e-3 and abs(pb - b) < 2e-3 and abs(pc) < 0.03, (pa, pb, pc)
    h = o3.heights(np.vstack([g, obj]))[len(g):]
    assert abs(np.percentile(h, 97) - 1.5) < 0.05, np.percentile(h, 97)


def test_circle_partial_arc():
    a = rng.uniform(-1.2, 1.2, 80)                       # ~140 deg of a 0.2 m trunk, 1 cm noise
    xy = np.c_[3 + 0.2 * np.cos(a), -2 + 0.2 * np.sin(a)] + rng.normal(0, 0.01, (80, 2))
    cx, cy, r, rms = o3.fit_circle(xy)
    assert math.hypot(cx - 3, cy + 2) < 0.03 and abs(r - 0.2) < 0.03 and rms < 0.02, (cx, cy, r, rms)


def scene_cloud(parts, mode='plane'):
    """One keyframe at the origin seeing the parts on flat ground; returns an ObjectCloud and the grid labels."""
    g, _ = ground(tilt_deg=(0.0, 0.0))
    body = np.vstack([g] + parts)
    oc = o3.ObjectCloud(mode=mode)
    oc.add(body, 0.0, 0.0, 0.0)
    res, o, n = 0.25, -30.0, 240
    occ = np.zeros((n, n), bool)
    P = oc.points()
    c = np.floor((P[:, :2] - o) / res).astype(int)
    occ[c[:, 1], c[:, 0]] = P[:, 2] > 0.3
    lab, k = ndimage.label(ndimage.binary_closing(occ, np.ones((3, 3))), np.ones((3, 3)))
    return oc, lab, k, res, o


def footprint(lab, i, res, o):
    ys, xs = np.nonzero(lab == i)
    pts = np.c_[o + (xs + 0.5) * res, o + (ys + 0.5) * res]
    ev, evec = np.linalg.eigh(np.cov((pts - pts.mean(0)).T) + 1e-6 * np.eye(2))
    proj = (pts - pts.mean(0)) @ evec
    return pts.mean(0), float(np.ptp(proj[:, 1]) + res), float(np.ptp(proj[:, 0]) + res)


def test_categories():
    parts = [tree_pts(-12, -3, 5.0, 1.8, sides=(0.5, 3.5)),        # seen from one side, like one keyframe
             box_pts(10, 5, 4.5, 1.8, 0.15, 0.95, 0.3) , box_pts(10 - 0.3 * math.cos(0.3), 5 - 0.3 * math.sin(0.3), 2.4, 1.6, 0.95, 1.5, 0.3),
             box_pts(20, -8, 6.06, 2.44, 0.0, 2.59, 1.2),
             np.vstack([box_pts(-1 + 2.2 * i, -20, 2.0, 0.4, 0.0, 0.9, n=200) for i in range(3)])]
    oc, lab, k, res, o = scene_cloud(parts)
    F = oc.describe(lab, o, res)
    want = {(-12, -3): 'tree', (10, 5): 'car', (20, -8): 'container', (1.2, -20): 'barrier'}
    got = {}
    for i in range(1, k + 1):
        if i not in F:
            continue
        c, L, W = footprint(lab, i, res, o)
        key = min(want, key=lambda w: math.dist(w, c))
        if math.dist(key, c) < 3:
            got[key] = (o3.classify(L, W, F[i]['top'], F[i]['bands'], F[i]['trunk']), F[i])
    for key, cat in want.items():
        assert key in got and got[key][0] == cat, (key, cat, got.get(key))
    tr = got[(-12, -3)][1]['trunk']
    assert tr and math.hypot(tr['e'] + 12, tr['n'] + 3) < 0.1 and abs(tr['r'] - 0.18) < 0.06, tr


def test_rules_from_twin():
    """Footprints and tops the live mapper measured in the valhalla twin (2026-12-03)."""
    b = lambda low, mid, up, high: {'low': low, 'mid': mid, 'up': up, 'high': high}
    assert o3.classify(6.2, 0.5, 0.90, b(4.5, 2.1, 0, 0), None) == 'barrier'         # barrier row, 0.9 m
    assert o3.classify(5.0, 2.1, 1.48, b(3.1, 7.7, 0, 0), None) == 'car'             # car seen all round
    assert o3.classify(2.5, 0.6, 1.38, b(0.7, 0.8, 0, 0), None) == 'car'             # car seen from one side
    assert o3.classify(6.7, 2.9, 2.45, b(3.9, 4.8, 5.4, 0.1), None) == 'container'   # 2.59 m container
    tr = {'e': -3.0, 'n': -20.0, 'r': 0.21}
    assert o3.classify(4.0, 2.4, 5.8, b(0.4, 0.4, 1.3, 8.6), tr) == 'tree'


def test_promoter():
    p = o3.Promoter(window=3)
    base = {'id': 'obj_1', 'center': [5.0, 5.0], 'length': 4.5, 'width': 1.8, 'top': 1.5, 'category': 'car'}
    states = []
    for k, jitter in enumerate([0.0, 0.1, -0.1, 0.05]):
        o = dict(base, center=[5.0 + jitter, 5.0], looks=k + 1, category='car' if k != 1 else 'unknown')
        p.update([o]); states.append((o['state'], o['category']))
    assert states[1][0] == 'tentative' and states[2][0] == 'confirmed' and states[1][1] == 'car', states
    # a centre that keeps moving is not promoted
    q = o3.Promoter(window=3)
    for k in range(5):
        o = dict(base, id='obj_2', center=[5.0 + 0.8 * k, 5.0], looks=k + 1)
        q.update([o])
    assert o['state'] == 'tentative'


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
