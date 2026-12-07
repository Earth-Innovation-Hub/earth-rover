"""RRT* on an occupancy grid, for the explorer.

One tree is grown from the start over the free cells (``free``: the inflated grid, True = drivable).
Samples are drawn with probability ``bias`` near one of the targets (frontiers, home); otherwise mostly
(FOCUS_SHARE) from the free cells inside an ellipse around the start and each target, the rest from
all free cells, so the tree grows where the routes are without losing the detours. Each new node takes
the cheapest collision-free parent within the RRT* radius r = min(step, gamma * sqrt(log n / n)), gamma
from the area samples are drawn over, and then rewires its neighbours through itself; cost changes are
pushed down the subtree. Edge cost is length, scaled up by ``unknown_cost`` over unknown cells.

The tree answers "how far to anything": cost_near(xy, radius) is the cheapest node within radius of a
point, so every frontier is ranked from one tree, and path(node) / shortcut() give the route.
Coordinates are metres in the grid's frame; grid row = y, column = x, ``org`` = (x, y) of cell (0, 0)'s
corner."""
import math
import time

import numpy as np

try:
    import cupy as cp
except ImportError:
    cp = None


def _xp(a):
    """numpy or cupy, whichever holds a."""
    return cp.get_array_module(a) if cp is not None else np


# Terrain.attitude + hazard_margin for one pose per thread: thread = (curvature, heading, cell).
# Must agree with the numpy code (test_gpu_table_matches_the_direct_solution).
_STABILITY_SRC = r'''
#define INFINITY __int_as_float(0x7f800000)
__device__ float bil(const float* E, int H, int W, float ox, float oy, float res, float x, float y) {
    float fx = (x - ox) / res - 0.5f, fy = (y - oy) / res - 0.5f;
    float flx = floorf(fx), fly = floorf(fy);
    int j = (int)flx, i = (int)fly;
    if (i < 0 || j < 0 || i + 1 >= H || j + 1 >= W) return __int_as_float(0x7fc00000);
    float a = fx - flx, b = fy - fly;
    return (E[i * W + j] * (1 - a) + E[i * W + j + 1] * a) * (1 - b) + (E[(i + 1) * W + j] * (1 - a) + E[(i + 1) * W + j + 1] * a) * b;
}
__device__ float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
__device__ void unit3(float* a) { float n = sqrtf(dot3(a, a)); a[0] /= n; a[1] /= n; a[2] /= n; }
__device__ void perp3(const float* v, const float* a, float* out) {
    float d = dot3(v, a); out[0] = v[0] - d * a[0]; out[1] = v[1] - d * a[1]; out[2] = v[2] - d * a[2];
}
extern "C" __global__ void stability(const float* E, int H, int W, float ox, float oy, float res,
        const float* C, int nc, float cogx, float cogz, const float* belly, int nb, float belly_z,
        const float* kappas, int nk, int nh, float speed2_g, float pitch_max, float* out) {
    long long cells = (long long)H * W, idx = blockIdx.x * (long long)blockDim.x + threadIdx.x;
    if (idx >= cells * nh * nk) return;
    int cell = idx % cells, hb = (idx / cells) % nh, kb = idx / (cells * nh);
    float x = ox + (cell % W + 0.5f) * res, y = oy + (cell / W + 0.5f) * res;
    float th = 6.283185307179586f * hb / nh, c = cosf(th), s = sinf(th);
    float P[8][3];
    for (int k = 0; k < nc; k++) {
        float px = C[2 * k], py = C[2 * k + 1];
        P[k][0] = x + c * px - s * py; P[k][1] = y + s * px + c * py;
        P[k][2] = bil(E, H, W, ox, oy, res, P[k][0], P[k][1]);
        if (isnan(P[k][2])) { out[idx] = __int_as_float(0x7fc00000); return; }
    }
    float e1[3] = {P[1][0] - P[0][0], P[1][1] - P[0][1], P[1][2] - P[0][2]};
    float e2[3] = {P[2][0] - P[0][0], P[2][1] - P[0][1], P[2][2] - P[0][2]};
    float n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
    if (n[2] < 0) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; }
    unit3(n);
    float hd[3] = {c, s, 0.0f}, xb[3];
    perp3(hd, n, xb); unit3(xb);
    float yb[3] = {n[1] * xb[2] - n[2] * xb[1], n[2] * xb[0] - n[0] * xb[2], n[0] * xb[1] - n[1] * xb[0]};
    float o[3], cog[3], up[3];
    float q = speed2_g * kappas[kb];
    for (int d = 0; d < 3; d++) {
        o[d] = P[0][d] - xb[d] * C[0] - yb[d] * C[1];
        cog[d] = o[d] + xb[d] * cogx + n[d] * cogz;
        up[d] = yb[d] * q;
    }
    up[2] += 1.0f;
    float margin = INFINITY;
    for (int i = 0; i < nc; i++) {
        int j = (i + 1) % nc, k = (i + 2) % nc;
        float a[3] = {P[j][0] - P[i][0], P[j][1] - P[i][1], P[j][2] - P[i][2]};
        unit3(a);
        float v[3] = {P[k][0] - P[i][0], P[k][1] - P[i][1], P[k][2] - P[i][2]}, u[3];
        perp3(v, a, u); unit3(u);
        float lc[3] = {cog[0] - P[i][0], cog[1] - P[i][1], cog[2] - P[i][2]}, l[3], w[3];
        perp3(lc, a, l); perp3(up, a, w);
        float m = atan2f(dot3(l, u), dot3(l, n)) - atan2f(dot3(w, u), dot3(w, n));
        margin = fminf(margin, m);
    }
    float pitch = asinf(fminf(fmaxf(-xb[2], -1.0f), 1.0f));
    float gap = INFINITY;
    for (int b = 0; b < nb; b++) {
        float bx = o[0] + xb[0] * belly[b], by = o[1] + xb[1] * belly[b], bz = o[2] + xb[2] * belly[b];
        float zt = bil(E, H, W, ox, oy, res, bx, by);
        if (!isnan(zt)) gap = fminf(gap, belly_z - (zt - bz) * n[2]);
    }
    out[idx] = (fabsf(pitch) <= pitch_max && gap >= 0.1f) ? margin : -INFINITY;
}
'''
_stability_kernel = None


class RRTStar:
    def __init__(self, free, org, res, unknown=None, step=3.0, unknown_cost=1.5, max_nodes=4000, seed=None):
        self.free, self.org, self.res = free, (float(org[0]), float(org[1])), float(res)
        self.unknown = unknown if unknown is not None else np.zeros_like(free)
        self.step, self.unknown_cost = float(step), float(unknown_cost)
        self.rng = np.random.default_rng(seed)
        self.P = np.zeros((max_nodes, 2))
        self.parent = -np.ones(max_nodes, np.int64)
        self.cost = np.zeros(max_nodes)
        self.children = [[] for _ in range(max_nodes)]
        self.n = 0
        self.cells = np.argwhere(free)
        self.focus_cells = None
        self.set_gamma(len(self.cells))
        self.checks = 0

    FOCUS_SHARE = 0.7                 # of the samples not drawn at a target
    FOCUS_STRETCH = 1.5               # ellipse: |x - start| + |x - target| <= stretch |start - target| + 2 pad

    def set_gamma(self, n_cells):
        area = n_cells * self.res ** 2
        self.gamma = 2.0 * math.sqrt(1.5) * math.sqrt(max(area, 1.0) / math.pi)

    def set_focus(self, start, targets, pad=None):
        """Restrict most samples to the union of ellipses with foci at the start and each target."""
        self.focus_cells = None
        if targets is None or not len(targets) or not len(self.cells):
            self.set_gamma(len(self.cells))
            return
        pad = 2.0 * self.step if pad is None else pad
        x = self.org[0] + (self.cells[:, 1] + 0.5) * self.res
        y = self.org[1] + (self.cells[:, 0] + 0.5) * self.res
        d0 = np.hypot(x - start[0], y - start[1])
        keep = np.zeros(len(self.cells), bool)
        for t in np.asarray(targets, float).reshape(-1, 2):
            L = math.dist(start, t)
            keep |= d0 + np.hypot(x - t[0], y - t[1]) <= self.FOCUS_STRETCH * L + 2.0 * pad
        if keep.any() and not keep.all():
            self.focus_cells = self.cells[keep]
        self.set_gamma(int(keep.sum()) if keep.any() else len(self.cells))

    # ---------------- geometry
    def ij(self, xy):
        return int((xy[1] - self.org[1]) // self.res), int((xy[0] - self.org[0]) // self.res)

    def is_free(self, xy):
        i, j = self.ij(xy)
        return 0 <= i < self.free.shape[0] and 0 <= j < self.free.shape[1] and bool(self.free[i, j])

    def edge(self, a, b, grid=None):
        """Cost of the straight segment a-b, or inf if it leaves ``grid`` (default: the free grid)."""
        self.checks += 1
        grid = self.free if grid is None else grid
        L = math.dist(a, b)
        k = max(int(L / (self.res / 2)), 1)
        t = np.linspace(0.0, 1.0, k + 1)
        x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        i = np.floor((y - self.org[1]) / self.res).astype(np.int64)
        j = np.floor((x - self.org[0]) / self.res).astype(np.int64)
        H, W = grid.shape
        if (i < 0).any() or (j < 0).any() or (i >= H).any() or (j >= W).any() or not grid[i, j].all():
            return math.inf
        return L * (1.0 + (self.unknown_cost - 1.0) * float(self.unknown[i, j].mean()))

    # ---------------- tree
    def add(self, xy, parent, cost):
        k = self.n
        self.P[k], self.parent[k], self.cost[k] = xy, parent, cost
        if parent >= 0:
            self.children[parent].append(k)
        self.n += 1
        return k

    def reparent(self, k, new_parent, new_cost):
        old = self.parent[k]
        if old >= 0:
            self.children[old].remove(k)
        self.parent[k] = new_parent
        self.children[new_parent].append(k)
        delta = new_cost - self.cost[k]
        stack = [k]
        while stack:
            q = stack.pop()
            self.cost[q] += delta
            stack.extend(self.children[q])

    def sample(self, targets, bias):
        if targets is not None and len(targets) and self.rng.random() < bias:
            t = targets[self.rng.integers(len(targets))]
            return np.asarray(t, float) + self.rng.normal(0.0, 1.5, 2)
        cells = self.focus_cells if self.focus_cells is not None and self.rng.random() < self.FOCUS_SHARE else self.cells
        i, j = cells[self.rng.integers(len(cells))]
        return np.array([self.org[0] + (j + self.rng.random()) * self.res, self.org[1] + (i + self.rng.random()) * self.res])

    def grow(self, start, targets=None, samples=2500, bias=0.15):
        """Grow the tree from ``start`` with ``samples`` draws; returns self."""
        self.add(np.asarray(start, float), -1, 0.0)
        if not len(self.cells):
            return self
        self.set_focus(start, targets)
        for _ in range(samples):
            if self.n >= len(self.P):
                break
            x = self.sample(targets, bias)
            P = self.P[:self.n]
            d2 = ((P - x) ** 2).sum(1)
            near = int(np.argmin(d2))
            d = math.sqrt(d2[near])
            if d < 1e-6:
                continue
            new = P[near] + (x - P[near]) * min(1.0, self.step / d)
            if not self.is_free(new):
                continue
            r = min(self.step, self.gamma * math.sqrt(math.log(self.n + 1) / (self.n + 1)))
            r = max(r, 1.5 * self.res)
            dn2 = ((P - new) ** 2).sum(1)
            nbrs = np.flatnonzero(dn2 <= r * r)
            if near not in nbrs:
                nbrs = np.append(nbrs, near)
            # cheapest parent first, lazily collision-checked
            lower = self.cost[nbrs] + np.sqrt(dn2[nbrs])
            best, best_c = -1, math.inf
            for q in nbrs[np.argsort(lower)]:
                if self.cost[q] + math.sqrt(dn2[q]) >= best_c:
                    break
                c = self.cost[q] + self.edge(P[q], new)
                if c < best_c:
                    best, best_c = int(q), c
            if best < 0:
                continue
            k = self.add(new, best, best_c)
            for q in nbrs:
                if q == best:
                    continue
                if best_c + math.sqrt(dn2[q]) >= self.cost[q]:
                    continue
                c = best_c + self.edge(new, self.P[q])
                if c < self.cost[q] - 1e-9:
                    self.reparent(int(q), k, c)
        return self

    # ---------------- queries
    def cost_near(self, xy, radius):
        """(cost, node) of the cheapest node within radius of xy, or (inf, -1)."""
        P = self.P[:self.n]
        m = np.flatnonzero(((P - np.asarray(xy, float)) ** 2).sum(1) <= radius * radius)
        if not len(m):
            return math.inf, -1
        k = int(m[np.argmin(self.cost[m])])
        return float(self.cost[k]), k

    def connect(self, xy, radius):
        """(cost, node) for reaching xy itself: the best node within radius with a free segment to it."""
        P = self.P[:self.n]
        xy = np.asarray(xy, float)
        d = np.sqrt(((P - xy) ** 2).sum(1))
        m = np.flatnonzero(d <= radius)
        best = (math.inf, -1)
        for q in m[np.argsort(self.cost[m] + d[m])]:
            if self.cost[q] + d[q] >= best[0]:
                break
            c = self.cost[q] + self.edge(P[q], xy)
            if c < best[0]:
                best = (float(c), int(q))
        return best

    def path(self, node, tail=None):
        out, k = [], node
        while k >= 0:
            out.append((float(self.P[k][0]), float(self.P[k][1])))
            k = self.parent[k]
        out.reverse()
        if tail is not None:
            out.append((float(tail[0]), float(tail[1])))
        return out

    def shortcut(self, path, grid=None):
        """Greedy line-of-sight smoothing: from each kept point jump to the farthest visible one."""
        if len(path) < 3:
            return list(path)
        out, i = [path[0]], 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not math.isfinite(self.edge(path[i], path[j], grid)):
                j -= 1
            out.append(path[j])
            i = j
        return out

    def edges(self):
        """Line segments (parent, child) of the tree, for display."""
        k = np.flatnonzero(self.parent[:self.n] >= 0)
        return self.P[self.parent[k]], self.P[k]


# ---------------------------------------------------------------- car-like (forward only, bounded steering)
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Footprint:
    """The body as n circles along its axis. x_min / x_max are measured from the rear axle (the point
    the car model turns about), so the nose can reach well past the point being planned."""

    def __init__(self, x_min, x_max, width, margin=0.2, n=4):
        seg = (x_max - x_min) / n
        self.offsets = np.array([x_min + seg * (k + 0.5) for k in range(n)])
        self.r = math.hypot(seg / 2, width / 2) + margin


def cs_path(p, th, q, R):
    """Shortest forward path from pose (p, th) to point q: an arc of radius R, then a straight line.
    Returns (length, final heading, turn side, arc angle, straight length), or None if q lies inside
    both turning circles (a car cannot get there without a loop or reversing)."""
    best = None
    for s in (1.0, -1.0):                                # left (counter-clockwise), right
        c = (p[0] - s * R * math.sin(th), p[1] + s * R * math.cos(th))
        dx, dy = q[0] - c[0], q[1] - c[1]
        d = math.hypot(dx, dy)
        if d < R - 1e-9:
            continue
        phi, gam = math.atan2(dy, dx), math.acos(min(1.0, R / d))
        beta, beta0 = phi - s * gam, th - s * math.pi / 2
        arc = ((beta - beta0) if s > 0 else (beta0 - beta)) % (2 * math.pi)
        if arc > 2 * math.pi - 1e-6:
            arc = 0.0
        straight = math.sqrt(max(d * d - R * R, 0.0))
        L = R * arc + straight
        if best is None or L < best[0]:
            best = (L, wrap(th + s * arc), s, arc, straight)
    return best


def cs_poses(p, th, cs, R, ds):
    """Poses (x, y, heading) every ds along a cs_path."""
    _, hf, s, arc, straight = cs
    c = (p[0] - s * R * math.sin(th), p[1] + s * R * math.cos(th))
    beta0 = th - s * math.pi / 2
    out = []
    n_arc = int(math.ceil(R * arc / ds))
    for u in np.linspace(0.0, arc, n_arc + 1) if n_arc else [0.0]:
        b = beta0 + s * u
        out.append((c[0] + R * math.cos(b), c[1] + R * math.sin(b), th + s * u))
    x0, y0, _ = out[-1]
    n_st = int(math.ceil(straight / ds))
    for v in np.linspace(0.0, straight, n_st + 1)[1:] if n_st else []:
        out.append((x0 + v * math.cos(hf), y0 + v * math.sin(hf), hf))
    return np.array(out)


def cs_paths(p, th, q, R):
    """cs_path for m (pose, point) pairs (p m x 2, th m, q m x 2): arrays (length, final heading, side,
    arc, straight), length inf where cs_path is None."""
    best = [np.full(len(q), np.inf)] + [np.zeros(len(q)) for _ in range(4)]
    for s in (1.0, -1.0):
        cx, cy = p[:, 0] - s * R * np.sin(th), p[:, 1] + s * R * np.cos(th)
        dx, dy = q[:, 0] - cx, q[:, 1] - cy
        d = np.hypot(dx, dy)
        gam = np.arccos(np.minimum(1.0, R / np.maximum(d, 1e-12)))
        beta, beta0 = np.arctan2(dy, dx) - s * gam, th - s * math.pi / 2
        arc = ((beta - beta0) if s > 0 else (beta0 - beta)) % (2 * math.pi)
        arc = np.where(arc > 2 * math.pi - 1e-6, 0.0, arc)
        straight = np.sqrt(np.maximum(d * d - R * R, 0.0))
        L = np.where(d >= R - 1e-9, R * arc + straight, np.inf)
        b = L < best[0]
        for k, v in enumerate((L, wrap(th + s * arc), np.full(len(q), s), arc, straight)):
            best[k] = np.where(b, v, best[k])
    return tuple(best)


def cs_poses_batch(p, th, hf, s, arc, straight, R, ds):
    """cs_poses for m paths at once: (poses m x N x 3, n) with path k's n[k] poses first and the rest
    repeating its last pose."""
    n_arc = np.ceil(R * arc / ds).astype(np.int64)
    n_st = np.ceil(straight / ds).astype(np.int64)
    n = n_arc + 1 + n_st
    k = np.arange(int(n.max()))[None, :]
    na, s2 = n_arc[:, None], s[:, None]
    u = arc[:, None] * np.minimum(k, na) / np.maximum(na, 1)
    cx, cy = p[:, 0] - s * R * np.sin(th), p[:, 1] + s * R * np.cos(th)
    beta0 = th - s * math.pi / 2
    b = beta0[:, None] + s2 * u
    x0, y0 = cx + R * np.cos(beta0 + s * arc), cy + R * np.sin(beta0 + s * arc)
    v = straight[:, None] * np.clip(k - na, 0, None) / np.maximum(n_st, 1)[:, None]
    v = np.minimum(v, straight[:, None])
    arcs = k <= na
    x = np.where(arcs, cx[:, None] + R * np.cos(b), x0[:, None] + v * np.cos(hf)[:, None])
    y = np.where(arcs, cy[:, None] + R * np.sin(b), y0[:, None] + v * np.sin(hf)[:, None])
    h = np.where(arcs, th[:, None] + s2 * u, hf[:, None])
    return np.stack([x, y, h], axis=2), n


class Terrain:
    """Static stability of a wheeled rover standing on an elevation map.

    ``elev``: ground height per cell (metres, NaN unknown), same grid as the planner. Poses are
    (x, y, heading) of the point the car model turns about. ``contacts``: wheel contact points (x, y) in
    that frame, three of them for a trike (front, rear left, rear right); they span the support
    polygon. ``cog``: (x, z) of the centre of gravity, z above the ground.

    At each pose the contacts are dropped onto the map and the plane through them sets the body's
    attitude. The tip-over margin about each edge of the support polygon is the angle the body could
    still roll about that edge before the CoG passes over it, under gravity plus the centrifugal load of
    driving the pose's curvature at ``speed``: atan(d / h) on flat ground, less any slope or turn toward
    the edge. A pose is a hazard when the smallest margin is under ``margin_min``, the pitch over
    ``pitch_max`` (traction), or the ground under the belly (``belly``: x positions along the centre line,
    clearance ``belly_z``) comes within 0.1 m of it. Poses with a contact on unknown ground pass, at
    ``unknown_risk``: unseen ground is where a mound's far side or a rock hides, so it must not be the
    cheapest way across.

    evaluate() returns (ok, risk) per pose; risk runs 0 at the flat-ground margin to 1 at margin_min.
    precompute() fills a margin table over (curvature, heading, cell) on the GPU (CuPy) once per plan;
    evaluate() then looks poses up instead of solving them, which is what makes terrain-aware RRT*
    affordable (each edge is only a handful of poses, too few to be worth a GPU call of its own)."""

    G = 9.81

    def __init__(self, elev, org, res, contacts, cog, belly=(), belly_z=1e9, speed=1.0,
                 margin_min=math.radians(15), pitch_max=math.radians(20), stride=2, escape_min=None,
                 unknown_risk=0.0, escape_hazard_m=1.0, void=None, gravity=9.81):
        self.G = float(gravity)        # the centrifugal load scales against it: 1.62 on the Moon
        self.E, self.org, self.res = np.asarray(elev, float), (float(org[0]), float(org[1])), float(res)
        # cells the lidar should have seen ground in and did not: past a cliff's lip, or off the end of the world.
        # A pose with a contact or its centre on one fails like a pitch hazard.
        self.void = None if void is None or not np.any(void) else np.asarray(void, bool)
        self.escape_min = None if escape_min is None else float(escape_min)
        self.unknown_risk, self.escape_hazard_m = float(unknown_risk), float(escape_hazard_m)
        self.contacts = np.asarray(contacts, float)
        self.cog = np.asarray(cog, float)
        self.belly, self.belly_z = np.asarray(belly, float), float(belly_z)
        self.speed, self.margin_min, self.pitch_max = float(speed), float(margin_min), float(pitch_max)
        self.stride = int(stride)
        self.table = None
        k = len(self.contacts)
        self.edges = [(i, (i + 1) % k, (i + 2) % k) for i in range(k)]
        flat = self.attitude(np.zeros((1, 3)), np.zeros(1), np.zeros((1, k)))
        self.margin_flat = float(flat[0][0])

    def height(self, x, y):
        """Bilinear between cell centres; NaN off the map or next to an unknown cell."""
        xp = _xp(x)
        E = self.E if xp is np else self._E_gpu
        fx = (x - self.org[0]) / self.res - 0.5
        fy = (y - self.org[1]) / self.res - 0.5
        flx, fly = xp.floor(fx), xp.floor(fy)
        wx, wy = fx - flx, fy - fly                                        # stays float32 on the GPU
        j0, i0 = flx.astype(xp.int64), fly.astype(xp.int64)
        H, W = E.shape
        ok = (i0 >= 0) & (j0 >= 0) & (i0 + 1 < H) & (j0 + 1 < W)
        i, j = xp.clip(i0, 0, H - 2), xp.clip(j0, 0, W - 2)
        z = (E[i, j] * (1 - wx) + E[i, j + 1] * wx) * (1 - wy) + (E[i + 1, j] * (1 - wx) + E[i + 1, j + 1] * wx) * wy
        return xp.where(ok, z, z.dtype.type(np.nan))

    def unknown_frac(self, poses):
        """Share of poses with a contact on unknown ground (or off the map)."""
        if not len(poses):
            return 0.0
        return float((~np.isfinite(self.height(*self.world_contacts(poses))).all(1)).mean())

    def in_void(self, poses):
        """Per pose: the centre or a contact on a void cell."""
        if self.void is None or not len(poses):
            return np.zeros(len(poses), bool)
        cx, cy = self.world_contacts(poses)
        x, y = np.c_[poses[:, 0], cx], np.c_[poses[:, 1], cy]
        i = np.floor((y - self.org[1]) / self.res).astype(np.int64)
        j = np.floor((x - self.org[0]) / self.res).astype(np.int64)
        H, W = self.void.shape
        ok = (i >= 0) & (j >= 0) & (i < H) & (j < W)
        return (~ok | self.void[np.clip(i, 0, H - 1), np.clip(j, 0, W - 1)]).any(1)

    def world_contacts(self, poses):
        xp = _xp(poses)
        A = xp.asarray(self.contacts, poses.dtype)
        c, s = xp.cos(poses[:, 2:3]), xp.sin(poses[:, 2:3])
        px, py = A[None, :, 0], A[None, :, 1]
        return poses[:, 0:1] + c * px - s * py, poses[:, 1:2] + s * px + c * py

    def attitude(self, poses, kappa, z):
        """(margin, pitch, roll, belly_gap) per pose from contact heights z (n x k)."""
        xp = _xp(poses)
        cx, cy = self.world_contacts(poses)
        P = xp.stack([cx, cy, z], axis=2)                                  # n x k x 3
        n = xp.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        n *= xp.sign(n[:, 2:3])
        n /= xp.linalg.norm(n, axis=1, keepdims=True)
        hd = xp.stack([xp.cos(poses[:, 2]), xp.sin(poses[:, 2]), xp.zeros_like(poses[:, 2])], axis=1)
        xb = hd - (hd * n).sum(1, keepdims=True) * n
        xb /= xp.linalg.norm(xb, axis=1, keepdims=True)
        yb = xp.cross(n, xb)
        # body origin (the turn point) on the contact plane, found from the contacts' known body x, y
        A = self.contacts
        o = P[:, 0] - xb * float(A[0, 0]) - yb * float(A[0, 1])
        cog = o + xb * float(self.cog[0]) + n * float(self.cog[1])
        up = yb * (self.speed ** 2 * kappa / self.G)[:, None]
        up[:, 2] += 1.0
        margin = xp.full_like(poses[:, 0], xp.inf)
        for i, j, k in self.edges:
            a = P[:, j] - P[:, i]
            a /= xp.linalg.norm(a, axis=1, keepdims=True)
            perp = lambda v: v - (v * a).sum(1, keepdims=True) * a
            u = perp(P[:, k] - P[:, i])
            u /= xp.linalg.norm(u, axis=1, keepdims=True)
            l, w = perp(cog - P[:, i]), perp(up)
            ang = lambda v: xp.arctan2((v * u).sum(1), (v * n).sum(1))
            margin = xp.minimum(margin, ang(l) - ang(w))
        pitch = xp.arcsin(xp.clip(-xb[:, 2], -1, 1))                       # ROS body: nose down +
        roll = xp.arcsin(xp.clip(yb[:, 2], -1, 1))                         # right side down +
        gap = xp.full_like(poses[:, 0], xp.inf)
        if len(self.belly):
            bx = o[:, None, :] + xb[:, None, :] * xp.asarray(self.belly, poses.dtype)[None, :, None]
            zt = self.height(bx[..., 0], bx[..., 1])
            g = xp.where(xp.isfinite(zt), self.belly_z - (zt - bx[..., 2]) * n[:, None, 2], zt.dtype.type(np.inf))
            gap = g.min(1)
        return margin, pitch, roll, gap

    def hazard_margin(self, m, pitch, gap):
        """The margin with pitch and belly hazards folded in (-inf)."""
        xp = _xp(m)
        return xp.where((xp.abs(pitch) <= self.pitch_max) & (gap >= 0.1), m, m.dtype.type(-np.inf))

    def precompute(self, kappas, n_heading=64):
        """Fill the margin table on the GPU (one CUDA thread per curvature, heading and cell):
        kappas x n_heading x cells, NaN on unknown ground, -inf where pitch or belly clearance fail.
        False (and nothing done) without CuPy or a device."""
        global _stability_kernel
        if cp is None or len(self.contacts) > 8:
            return False
        f32 = np.float32
        try:
            if _stability_kernel is None:
                _stability_kernel = cp.RawKernel(_STABILITY_SRC, 'stability')
            H, W = self.E.shape
            nk, total = len(kappas), len(kappas) * n_heading * H * W
            out = cp.empty(total, cp.float32)
            belly = self.belly if len(self.belly) else np.zeros(1)
            args = (cp.asarray(self.E, cp.float32), np.int32(H), np.int32(W), f32(self.org[0]), f32(self.org[1]),
                    f32(self.res), cp.asarray(self.contacts.ravel(), cp.float32), np.int32(len(self.contacts)),
                    f32(self.cog[0]), f32(self.cog[1]), cp.asarray(belly, cp.float32), np.int32(len(self.belly)),
                    f32(self.belly_z), cp.asarray(kappas, cp.float32), np.int32(nk), np.int32(n_heading),
                    f32(self.speed ** 2 / self.G), f32(self.pitch_max), out)
            _stability_kernel(((total + 255) // 256,), (256,), args)
            T = cp.asnumpy(out).reshape(nk, n_heading, H, W)
        except Exception:                                                      # no device, out of memory
            self.table = None
            return False
        self.table, self.kappas, self.n_heading = T, np.asarray(kappas, float), n_heading
        return True

    def lookup(self, poses, kappa):
        """Table margins for poses (NaN off the map or on unknown ground)."""
        T = self.table
        i = np.floor((poses[:, 1] - self.org[1]) / self.res).astype(np.int64)
        j = np.floor((poses[:, 0] - self.org[0]) / self.res).astype(np.int64)
        h = np.rint(poses[:, 2] / (2 * math.pi) * self.n_heading).astype(np.int64) % self.n_heading
        kb = np.abs(kappa[:, None] - self.kappas[None, :]).argmin(1)
        H, W = T.shape[2:]
        ok = (i >= 0) & (j >= 0) & (i < H) & (j < W)
        m = np.full(len(poses), np.nan)
        m[ok] = T[kb[ok], h[ok], i[ok], j[ok]]
        return m

    @staticmethod
    def curvature(poses):
        n = len(poses)
        if n < 2:
            return np.zeros(n)
        dh = np.diff(poses[:, 2])
        dh = (dh + math.pi) % (2 * math.pi) - math.pi
        dl = np.hypot(*np.diff(poses[:, :2], axis=0).T)
        k = dh / np.maximum(dl, 1e-6)
        return np.r_[k, k[-1]]

    def evaluate(self, poses, escape_n=0, start=None):
        """(ok, risk) per pose. The first escape_n poses need only keep the margin the rover starts
        with (``start``: its margin now, less 3 deg), so a rover already on a slope can drive off it;
        with ``escape_min`` they need no more than that either (the map is least reliable right around
        the rover, where the lidar does not see the ground). Pitch and belly hazards are excused only
        within escape_hazard_m of the first pose, where the rover already stands."""
        n = len(poses)
        ok, risk = np.ones(n, bool), np.zeros(n)
        if n == 0:
            return ok, risk
        kap = self.curvature(poses)
        if self.table is not None:
            sel = np.arange(n)
            m = self.lookup(poses, kap)
        else:
            sel = np.unique(np.r_[np.arange(0, n, self.stride), n - 1])
            p = poses[sel]
            z = self.height(*self.world_contacts(p))
            known = np.isfinite(z).all(1)
            m = np.full(len(sel), np.nan)
            if known.any():
                mk, pitch, _, gap = self.attitude(p[known], kap[sel][known], z[known])
                m[known] = self.hazard_margin(mk, pitch, gap)
        known = np.isfinite(m) | np.isneginf(m)
        mmin = np.full(len(sel), self.margin_min)
        esc = sel < escape_n if escape_n and start is not None else np.zeros(len(sel), bool)
        if esc.any():
            mmin[esc] = min(self.margin_min, start - math.radians(3),
                            self.margin_min if self.escape_min is None else self.escape_min)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(poses[:, :2], axis=0).T))][sel]
        near = esc & (s <= self.escape_hazard_m)
        good = ~known | (m >= mmin) | (near & np.isneginf(m))
        r = np.where(known, np.clip((self.margin_flat - np.nan_to_num(m, neginf=-10.0)) /
                                    (self.margin_flat - self.margin_min), 0.0, 1.0), self.unknown_risk)
        ok[sel], risk[sel] = good, r
        # A drop-off is not a marginal slope. Check each sample, even on the
        # strided CPU path, and never waive it on an edge leaving the root.
        v = self.in_void(poses)
        ok[v], risk[v] = False, 1.0
        return ok, risk

    def evaluate_edges(self, poses, n, escape_n, start=None):
        """evaluate() for m pose sequences at once (poses m x N x 3, sequence k = its first n[k] poses,
        escape_n per sequence): (all stable, mean risk) per sequence, poses skipped by stride counting 0
        as evaluate() leaves them."""
        m, N = poses.shape[:2]
        k = np.arange(N)[None, :]
        valid = k < n[:, None]
        dh = (np.diff(poses[:, :, 2], axis=1) + math.pi) % (2 * math.pi) - math.pi
        kap = np.zeros((m, N))
        if N > 1:
            kap[:, :-1] = dh / np.maximum(np.hypot(*np.moveaxis(np.diff(poses[:, :, :2], axis=1), 2, 0)), 1e-6)
            last = np.flatnonzero(n >= 2)
            kap[last, n[last] - 1] = kap[last, n[last] - 2]
        kap[n < 2] = 0.0
        if self.table is not None:
            sel = valid
        else:
            sel = valid & ((k % self.stride == 0) | (k == n[:, None] - 1))
        e, idx = np.nonzero(sel)
        p, kp = poses[e, idx], kap[e, idx]
        if self.table is not None:
            mm = self.lookup(p, kp)
        else:
            z = self.height(*self.world_contacts(p))
            known = np.isfinite(z).all(1)
            mm = np.full(len(p), np.nan)
            if known.any():
                mk, pitch, _, gap = self.attitude(p[known], kp[known], z[known])
                mm[known] = self.hazard_margin(mk, pitch, gap)
        known = np.isfinite(mm) | np.isneginf(mm)
        mmin = np.full(len(p), self.margin_min)
        esc = idx < np.asarray(escape_n)[e] if start is not None else np.zeros(len(p), bool)
        if esc.any():
            mmin[esc] = min(self.margin_min, start - math.radians(3),
                            self.margin_min if self.escape_min is None else self.escape_min)
        s = np.concatenate([np.zeros((m, 1)), np.cumsum(np.hypot(*np.moveaxis(np.diff(poses[:, :, :2], axis=1), 2, 0)), axis=1)],
                           axis=1)[e, idx] if N > 1 else np.zeros(len(p))
        near = esc & (s <= self.escape_hazard_m)
        good = ~known | (mm >= mmin) | (near & np.isneginf(mm))
        r = np.where(known, np.clip((self.margin_flat - np.nan_to_num(mm, neginf=-10.0)) /
                                    (self.margin_flat - self.margin_min), 0.0, 1.0), self.unknown_risk)
        ok = np.bincount(e[~good], minlength=m) == 0
        risks = np.zeros((m, N))
        risks[e, idx] = r
        if self.void is not None:
            row, col = np.nonzero(valid)
            v = self.in_void(poses[row, col])
            ok[row[v]] = False
            risks[row[v], col[v]] = 1.
        risk = risks.sum(1) / np.maximum(n, 1)
        return ok, risk

    def margin_at(self, pose):
        """Margin (rad) of one pose standing still, or None on unknown ground."""
        p = np.asarray([pose], float)
        z = self.height(*self.world_contacts(p))
        if not np.isfinite(z).all():
            return None
        return float(self.attitude(p, np.zeros(1), z)[0][0])

    def margin_for_up(self, up):
        """Margin (rad) standing still with the body's up vector ``up`` (body frame, e.g. the accelerometer's
        specific force at rest): the contacts on the plane normal to it. A body on its side or upside
        down (up within 78 deg of horizontal or below) has already tipped: -90 deg."""
        u = np.asarray(up, float) / np.linalg.norm(up)
        if u[2] < 0.2:
            return -math.pi / 2
        z = -(u[0] * self.contacts[:, 0] + u[1] * self.contacts[:, 1]) / u[2]
        return float(self.attitude(np.zeros((1, 3)), np.zeros(1), z[None, :])[0][0])

    def state_at(self, pose):
        """(margin, pitch, roll) in degrees of one pose standing still, or None on unknown ground."""
        p = np.asarray([pose], float)
        z = self.height(*self.world_contacts(p))
        if not np.isfinite(z).all():
            return None
        m, pitch, roll, _ = self.attitude(p, np.zeros(1), z)
        return tuple(round(math.degrees(float(v[0])), 1) for v in (m, pitch, roll))


class RRTStarCar(RRTStar):
    """RRT* for a forward-only car: nodes carry the heading they are reached with, every edge is a
    turn of radius R followed by a straight (cs_path), and the footprint's circles must clear the
    obstacles (``clearance``: metres to the nearest obstacle per cell) at every pose along it.
    With a ``terrain`` (Terrain) every pose must also be statically stable, and edges cost more the
    closer they bring the rover to tipping (length x (1 + terrain_cost x mean risk)).

    Rewiring changes the heading a node is reached with, which bends every edge below it, so a rewire
    recomputes the whole subtree and is kept only if all of it stays clear and nothing gets dearer
    (subtrees over max_subtree nodes are left alone)."""

    def __init__(self, clearance, org, res, footprint, R, unknown=None, step=4.0, unknown_cost=1.5,
                 max_nodes=4000, seed=None, ds=None, max_subtree=150, terrain=None, terrain_cost=2.0):
        super().__init__(clearance >= footprint.r, org, res, unknown=unknown, step=step,
                         unknown_cost=unknown_cost, max_nodes=max_nodes, seed=seed)
        self.C, self.fp, self.R = clearance, footprint, float(R)
        self.ds = float(ds or res / 2)
        self.H = np.zeros(max_nodes)
        self.max_subtree = max_subtree
        self.terrain, self.terrain_cost = terrain, float(terrain_cost)
        self.start_margin = None
        self.stop_unknown = 0.25          # loopable(): share of the turn-out circle that may be unseen

    GROWN = ('P', 'parent', 'cost', 'H')

    def export(self):
        """The grown tree without the maps it was grown on, small enough to send between processes."""
        n = self.n
        return {'n': n, **{k: getattr(self, k)[:n].copy() for k in self.GROWN}, 'children': self.children[:n],
                'checks': self.checks, 'stop': getattr(self, 'stop', None), 'start_margin': self.start_margin,
                'rejected': getattr(self, 'rejected', []), 'n_rejected': getattr(self, 'n_rejected', {})}

    def adopt(self, s):
        """Take over a tree export()ed from one built with the same arguments; returns self."""
        n = s['n']
        for k in self.GROWN:
            getattr(self, k)[:n] = s[k]
        self.children[:n] = s['children']
        self.n, self.checks, self.stop, self.start_margin = n, s['checks'], s['stop'], s['start_margin']
        self.rejected, self.n_rejected = s['rejected'], s['n_rejected']
        return self

    def clear_at(self, poses, escape=0.0):
        """True if the footprint clears every pose and (with a terrain) every pose is stable."""
        return self.footprint_clear(poses, escape) and self.stable(poses, escape)[0]

    def stable(self, poses, escape=0.0):
        """(all poses stable, mean tip-over risk); (True, 0) without a terrain. Over the first ``escape``
        metres the rover need only keep the margin it starts with (Terrain.evaluate)."""
        if self.terrain is None or not len(poses):
            return True, 0.0
        n_esc = int(escape / self.ds) + 1 if escape > 0 else 0
        ok, risk = self.terrain.evaluate(poses, n_esc, self.start_margin)
        return bool(ok.all()), float(risk.mean())

    def footprint_clear(self, poses, escape=0.0):
        """True if the footprint clears every pose. Over the first ``escape`` metres the body need only stay
        as clear as its tightest circle starts (less 0.25 m): the rover may already be closer to something
        than the margin allows, and has to be able to drive away from it."""
        if not len(poses):
            return True
        cx = poses[:, 0:1] + np.cos(poses[:, 2:3]) * self.fp.offsets[None, :]
        cy = poses[:, 1:2] + np.sin(poses[:, 2:3]) * self.fp.offsets[None, :]
        i = np.floor((cy - self.org[1]) / self.res).astype(np.int64)
        j = np.floor((cx - self.org[0]) / self.res).astype(np.int64)
        H, W = self.C.shape
        if (i < 0).any() or (j < 0).any() or (i >= H).any() or (j >= W).any():
            return False
        c = self.C[i, j]
        need = np.full(c.shape, self.fp.r)
        if escape > 0:
            need[:int(escape / self.ds) + 1] = max(min(self.fp.r, float(c[0].min())) - 0.25, 0.0)
        return bool(((c > 0) & (c >= need)).all())

    def car_edge(self, p, th, q, escape=0.0):
        """(cost, final heading, poses) of the forward path from pose (p, th) to q, or (inf, None, None).
        escape: see clear_at (used on edges leaving the rover)."""
        self.checks += 1
        cs = cs_path(p, th, q, self.R)
        if cs is None:
            return math.inf, None, None
        poses = cs_poses(p, th, cs, self.R, self.ds)
        if not self.footprint_clear(poses, escape):
            return math.inf, None, None
        ok, risk = self.stable(poses, escape)
        if not ok:
            return math.inf, None, None
        i = np.clip(np.floor((poses[:, 1] - self.org[1]) / self.res).astype(np.int64), 0, self.C.shape[0] - 1)
        j = np.clip(np.floor((poses[:, 0] - self.org[0]) / self.res).astype(np.int64), 0, self.C.shape[1] - 1)
        frac = float(self.unknown[i, j].mean())
        return cs[0] * (1.0 + (self.unknown_cost - 1.0) * frac + self.terrain_cost * risk), cs[1], poses

    def car_edges(self, p, th, q, escape=0.0):
        """car_edge for m edges at once, without the poses: (cost, final heading) arrays, (inf, nan) where
        blocked. p (x 2), th, q (x 2) and escape broadcast to m edges."""
        p, q = np.asarray(p, float).reshape(-1, 2), np.asarray(q, float).reshape(-1, 2)
        m = max(len(p), len(q), np.size(th))
        p, q = np.broadcast_to(p, (m, 2)), np.broadcast_to(q, (m, 2))
        th = np.broadcast_to(np.asarray(th, float).reshape(-1), (m,))
        escape = np.broadcast_to(np.asarray(escape, float).reshape(-1), (m,))
        self.checks += m
        cost, head = np.full(m, np.inf), np.full(m, np.nan)
        L, hf, s, arc, st = cs_paths(p, th, q, self.R)
        e = np.flatnonzero(np.isfinite(L))
        if not len(e):
            return cost, head
        poses, n = cs_poses_batch(p[e], th[e], hf[e], s[e], arc[e], st[e], self.R, self.ds)
        N = poses.shape[1]
        valid = np.arange(N)[None, :] < n[:, None]
        n_esc = np.where(escape[e] > 0, (escape[e] / self.ds).astype(np.int64) + 1, 0)
        # footprint
        off = self.fp.offsets[None, None, :]
        cx = poses[:, :, 0:1] + np.cos(poses[:, :, 2:3]) * off
        cy = poses[:, :, 1:2] + np.sin(poses[:, :, 2:3]) * off
        i = np.floor((cy - self.org[1]) / self.res).astype(np.int64)
        j = np.floor((cx - self.org[0]) / self.res).astype(np.int64)
        H, W = self.C.shape
        inside = ((i >= 0) & (j >= 0) & (i < H) & (j < W)).all(2) | ~valid
        c = self.C[np.clip(i, 0, H - 1), np.clip(j, 0, W - 1)]
        esc_need = np.maximum(np.minimum(self.fp.r, c[:, 0, :].min(1)) - 0.25, 0.0)
        need = np.where(np.arange(N)[None, :] < n_esc[:, None], esc_need[:, None], self.fp.r)
        ok = inside.all(1) & (((c > 0) & (c >= need[:, :, None])).all(2) | ~valid).all(1)
        risk = np.zeros(len(e))
        if self.terrain is not None and ok.any():
            g = np.flatnonzero(ok)
            st_ok, st_risk = self.terrain.evaluate_edges(poses[g], n[g], n_esc[g], self.start_margin)
            ok[g] &= st_ok
            risk[g] = st_risk
        # unknown fraction along each edge
        ii = np.clip(np.floor((poses[:, :, 1] - self.org[1]) / self.res).astype(np.int64), 0, H - 1)
        jj = np.clip(np.floor((poses[:, :, 0] - self.org[0]) / self.res).astype(np.int64), 0, W - 1)
        frac = (self.unknown[ii, jj] & valid).sum(1) / n
        good = e[ok]
        cost[good] = L[good] * (1.0 + (self.unknown_cost - 1.0) * frac[ok] + self.terrain_cost * risk[ok])
        head[good] = hf[good]
        return cost, head

    CHUNK = 8                         # parent candidates checked per car_edges call
    MIN_GAIN = 0.05                   # m: a rewire saving less is not worth redoing the subtree

    def radius(self):
        return min(2.0 * self.step, max(self.gamma * math.sqrt(math.log(self.n + 1) / (self.n + 1)), self.step))

    def k_nearest(self, k_max):
        """Parent candidates per new node: k-nearest RRT*'s 2e log n, at most k_max."""
        return min(k_max, int(math.ceil(2.0 * math.e * math.log(self.n + 1))))

    def goal_costs(self, goals, reach):
        """Per target, the cheapest cost of reaching within reach of it (inf where none)."""
        P = self.P[:self.n]
        d = np.sqrt(((P[:, None, :] - goals[None]) ** 2).sum(2))
        return np.where(d <= reach, self.cost[:self.n, None] + d, np.inf).min(0)

    def grow(self, start, heading=0.0, targets=None, samples=2500, bias=0.15, start_skip=0.3, start_margin=None,
             time_limit=0.0, reach=6.0, time_cap=None, patience=300, k_max=30, polish_s=0.0):
        """Grow from pose (start, heading). start_skip: the escape distance (clear_at) on edges from the root.
        start_margin: the rover's tip-over margin now if measured (rad); otherwise read off the map.
        time_limit (s, 0 = none): once some node is within reach of a target, stop by this wall time, or
        sooner when patience samples pass without a new target or a 2% cheaper total among the reached ones,
        or (if polish_s > 0) polish_s after the first target was reached — the usual stop-and-go waste was
        burning the full time_limit polishing a path that was already good enough to drive.
        time_cap (s; default 2 x time_limit, 0 = none): stop regardless. self.stop says why it stopped."""
        t0 = time.time()
        goals = None if targets is None or not len(targets) else np.asarray(targets, float).reshape(-1, 2)
        time_cap = 2.0 * time_limit if time_cap is None else float(time_cap)
        k0 = self.add(np.asarray(start, float), -1, 0.0)
        self.H[k0] = heading
        self.stop = 'samples'
        self.rejected, self.n_rejected = [], {'occupied': 0, 'no edge': 0}
        if self.terrain is not None:
            m = start_margin if start_margin is not None else self.terrain.margin_at((start[0], start[1], heading))
            self.start_margin = m if m is not None else self.terrain.margin_min
        if not len(self.cells):
            return self
        self.set_focus(start, goals)
        best_g = None if goals is None else np.full(len(goals), np.inf)
        last_gain, reached_at = 0, None
        for i in range(samples):
            if self.n >= len(self.P):
                self.stop = 'nodes'
                break
            if goals is not None and i % 25 == 24 and (time_limit > 0 or time_cap > 0 or polish_s > 0):
                el = time.time() - t0
                if time_cap > 0 and el > time_cap:
                    self.stop = 'time cap'
                    break
                if time_limit > 0 or polish_s > 0:
                    g = self.goal_costs(goals, reach)
                    fin = np.isfinite(best_g)
                    if (np.isfinite(g) & ~fin).any() or g[fin].sum() < 0.98 * best_g[fin].sum() - 0.25:
                        best_g, last_gain = g, i
                    if not np.isfinite(g).any():
                        pass
                    else:
                        if reached_at is None:
                            reached_at = el
                        polish_due = polish_s > 0 and el >= reached_at + polish_s
                        limit_due = time_limit > 0 and el > time_limit
                        if polish_due or limit_due or i - last_gain >= patience:
                            self.stop = ('polish' if polish_due and not limit_due and i - last_gain < patience
                                         else 'time limit' if limit_due else 'converged')
                            break
            x = self.sample(targets, bias)
            P = self.P[:self.n]
            d2 = ((P - x) ** 2).sum(1)
            near = int(np.argmin(d2))
            d = math.sqrt(d2[near])
            if d < 1e-6:
                continue
            new = P[near] + (x - P[near]) * min(1.0, self.step / d)
            if not self.is_free(new):
                self.reject(new, 'occupied')
                continue
            r = self.radius()
            dn2 = ((P - new) ** 2).sum(1)
            nbrs = np.flatnonzero(dn2 <= r * r)
            if near not in nbrs:
                nbrs = np.append(nbrs, near)
            dn = np.sqrt(dn2[nbrs])
            lower = self.cost[nbrs] + dn
            order = np.argsort(lower)[:self.k_nearest(k_max)]
            best, best_c, best_h = -1, math.inf, 0.0
            for a in range(0, len(order), self.CHUNK):    # cheapest lower bounds first, a chunk at a time
                if lower[order[a]] >= best_c:
                    break
                cand = nbrs[order[a:a + self.CHUNK]]
                c, h = self.car_edges(self.P[cand], self.H[cand], new, np.where(cand == 0, start_skip, 0.0))
                tot = self.cost[cand] + c
                b = int(np.argmin(tot))
                if tot[b] < best_c:
                    best, best_c, best_h = int(cand[b]), float(tot[b]), float(h[b])
            if best < 0:
                self.reject(new, 'no edge')
                continue
            k = self.add(new, best, best_c)
            self.H[k] = best_h
            rw = nbrs[(nbrs != best) & (nbrs != 0) & (best_c + dn < self.cost[nbrs] - self.MIN_GAIN)]
            if not len(rw):
                continue
            c, h = self.car_edges(new, best_h, self.P[rw])
            for q, cq, hq in zip(rw.tolist(), c.tolist(), h.tolist()):
                if math.isfinite(cq) and best_c + cq < self.cost[q] - self.MIN_GAIN:
                    upd = self.resubtree(q, best_c + cq, hq)
                    if upd is not None:
                        self.reparent(q, k, best_c + cq)
                        for u, (cu, hu) in upd.items():
                            self.cost[u], self.H[u] = cu, hu
        return self

    MAX_REJECTED = 600

    def reject(self, p, why):
        """Count a sample that did not join the tree, and keep where it was (the first MAX_REJECTED)."""
        self.n_rejected[why] += 1
        if len(self.rejected) < self.MAX_REJECTED:
            self.rejected.append((float(p[0]), float(p[1]), why))

    def subtree_size(self, q, cap):
        """Nodes in q's subtree, counting stops past cap."""
        n, stack = 0, [q]
        while stack and n <= cap:
            n += 1
            stack.extend(self.children[stack.pop()])
        return n

    def resubtree(self, q, c_q, h_q):
        """New (cost, heading) for q's subtree if q were reached with cost c_q and heading h_q, or None
        if any edge below it would collide, any node would get dearer, or the subtree is too big to redo.
        Edges are checked a level at a time."""
        if self.subtree_size(q, self.max_subtree) > self.max_subtree:
            return None
        upd, level = {q: (c_q, h_q)}, [q]
        while level:
            U = [u for u in level for _ in self.children[u]]
            V = [v for u in level for v in self.children[u]]
            if not V:
                break
            cu = np.array([upd[u][0] for u in U])
            c, h = self.car_edges(self.P[U], np.array([upd[u][1] for u in U]), self.P[V])
            cv = cu + c
            if not np.isfinite(cv).all() or (cv > self.cost[V] + 1e-9).any():
                return None
            for v, a, b in zip(V, cv.tolist(), h.tolist()):
                upd[v] = (a, b)
            level = V
        return upd

    def connect(self, xy, radius):
        P = self.P[:self.n]
        xy = np.asarray(xy, float)
        d = np.sqrt(((P - xy) ** 2).sum(1))
        m = np.flatnonzero(d <= radius)
        best = (math.inf, -1)
        for q in m[np.argsort(self.cost[m] + d[m])]:
            if self.cost[q] + d[q] >= best[0]:
                break
            c = self.cost[q] + self.car_edge(self.P[q], self.H[q], xy)[0]
            if c < best[0]:
                best = (float(c), int(q))
        return best

    def loopable(self, k):
        """True if from node k the body can drive a full turning circle (left or right) in the clear.
        Without reverse that is what makes a pose safe to stop at: the rover can always turn round and
        leave, where a dead end narrower than the circle would trap it. The circle must also lie mostly on
        ground the map has seen: unseen ground at a stop is often the far side of a drop-off, which counts as
        one (Terrain.void) only once the rover has come close enough to have seen it."""
        if not hasattr(self, '_loop'):
            self._loop = {}
        if k not in self._loop:
            self._loop[k] = self.loopable_pose(self.P[k], self.H[k], self.stop_unknown)
        return self._loop[k]

    def loopable_pose(self, p, th, max_unknown=0.25):
        u = np.linspace(0.0, 2 * math.pi, math.ceil(2 * math.pi * self.R / self.ds) + 1)
        for s in (1.0, -1.0):
            c = (p[0] - s * self.R * math.sin(th), p[1] + s * self.R * math.cos(th))
            b = th - s * math.pi / 2 + s * u
            poses = np.stack([c[0] + self.R * np.cos(b), c[1] + self.R * np.sin(b), th + s * u], axis=1)
            if self.clear_at(poses) and (self.terrain is None or self.terrain.unknown_frac(poses) <= max_unknown):
                return True
        return False

    def cost_near_safe(self, xy, radius):
        """cost_near restricted to loopable nodes."""
        P = self.P[:self.n]
        m = np.flatnonzero(((P - np.asarray(xy, float)) ** 2).sum(1) <= radius * radius)
        for k in m[np.argsort(self.cost[m])]:
            if self.loopable(int(k)):
                return float(self.cost[k]), int(k)
        return math.inf, -1

    def path_poses(self, node, tail=None):
        """Poses (x, y, heading) from the root to node (and on to the point tail)."""
        out, k = [], node
        while k >= 0:
            out.append((float(self.P[k][0]), float(self.P[k][1]), float(self.H[k])))
            k = self.parent[k]
        out.reverse()
        if tail is not None:
            _, h, _ = self.car_edge(out[-1][:2], out[-1][2], tail)
            if h is not None:
                out.append((float(tail[0]), float(tail[1]), h))
        return out

    def shortcut(self, poses, start_skip=0.3):
        """Greedy: from each kept pose, the farthest later point a feasible forward path reaches."""
        if len(poses) < 3:
            return list(poses)
        out, i = [poses[0]], 0
        while i < len(poses) - 1:
            j, h = len(poses) - 1, None
            while j > i + 1:
                c, h, _ = self.car_edge(out[-1][:2], out[-1][2], poses[j][:2], start_skip if i == 0 else 0.0)
                if math.isfinite(c):
                    break
                j -= 1
            if j == i + 1:
                h = self.car_edge(out[-1][:2], out[-1][2], poses[j][:2], start_skip if i == 0 else 0.0)[1]
                h = poses[j][2] if h is None else h
            out.append((poses[j][0], poses[j][1], h))
            i = j
        return out

    def densify(self, poses, start_skip=0.3):
        """The driven curve through a pose list, every ds."""
        pts = [np.array([poses[0]])]
        for a, b in zip(poses, poses[1:]):
            cs = cs_path(a[:2], a[2], b[:2], self.R)
            if cs is not None:
                pts.append(cs_poses(a[:2], a[2], cs, self.R, self.ds)[1:])
        return np.concatenate(pts)
