"""RRT* on an occupancy grid, for the explorer.

One tree is grown from the start over the free cells (``free``: the inflated grid, True = drivable).
Samples are drawn uniformly from free cells, or with probability ``bias`` near one of the targets
(frontiers, home). Each new node takes the cheapest collision-free parent within the RRT* radius
r = min(step, gamma * sqrt(log n / n)) and then rewires its neighbours through itself; cost changes
are pushed down the subtree. Edge cost is length, scaled up by ``unknown_cost`` over unknown cells.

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
        area = len(self.cells) * self.res ** 2
        self.gamma = 2.0 * math.sqrt(1.5) * math.sqrt(max(area, 1.0) / math.pi)
        self.checks = 0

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
        i, j = self.cells[self.rng.integers(len(self.cells))]
        return np.array([self.org[0] + (j + self.rng.random()) * self.res, self.org[1] + (i + self.rng.random()) * self.res])

    def grow(self, start, targets=None, samples=2500, bias=0.15):
        """Grow the tree from ``start`` with ``samples`` draws; returns self."""
        self.add(np.asarray(start, float), -1, 0.0)
        if not len(self.cells):
            return self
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
    clearance ``belly_z``) comes within 0.1 m of it. Poses with a contact on unknown ground pass; the
    planner charges for unknown cells already.

    evaluate() returns (ok, risk) per pose; risk runs 0 at the flat-ground margin to 1 at margin_min.
    precompute() fills a margin table over (curvature, heading, cell) on the GPU (CuPy) once per plan;
    evaluate() then looks poses up instead of solving them, which is what makes terrain-aware RRT*
    affordable (each edge is only a handful of poses, too few to be worth a GPU call of its own)."""

    G = 9.81

    def __init__(self, elev, org, res, contacts, cog, belly=(), belly_z=1e9, speed=1.0,
                 margin_min=math.radians(15), pitch_max=math.radians(20), stride=2, escape_min=None):
        self.E, self.org, self.res = np.asarray(elev, float), (float(org[0]), float(org[1])), float(res)
        self.escape_min = None if escape_min is None else float(escape_min)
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
        the rover, where the lidar does not see the ground)."""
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
        good = ~known | (m >= mmin) | (esc & np.isneginf(m))
        r = np.where(known, np.clip((self.margin_flat - np.nan_to_num(m, neginf=-10.0)) /
                                    (self.margin_flat - self.margin_min), 0.0, 1.0), 0.0)
        ok[sel], risk[sel] = good, r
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
        specific force at rest): the contacts on the plane normal to it."""
        u = np.asarray(up, float) / np.linalg.norm(up)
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
        return bool((c >= need).all())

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

    def grow(self, start, heading=0.0, targets=None, samples=2500, bias=0.15, start_skip=0.3, start_margin=None,
             time_limit=0.0, reach=6.0):
        """Grow from pose (start, heading). start_skip: the escape distance (clear_at) on edges from the root.
        start_margin: the rover's tip-over margin now if measured (rad); otherwise read off the map.
        time_limit (s, 0 = none): stop sampling once past it, but only when some node is within reach of a
        target, so a short limit never makes a reachable goal look unreachable."""
        t0 = time.time()
        goals = None if targets is None or not len(targets) else np.asarray(targets, float).reshape(-1, 2)
        k0 = self.add(np.asarray(start, float), -1, 0.0)
        self.H[k0] = heading
        if self.terrain is not None:
            m = start_margin if start_margin is not None else self.terrain.margin_at((start[0], start[1], heading))
            self.start_margin = m if m is not None else self.terrain.margin_min
        if not len(self.cells):
            return self
        for i in range(samples):
            if self.n >= len(self.P):
                break
            if time_limit > 0 and goals is not None and i % 50 == 49 and time.time() - t0 > time_limit:
                if (((self.P[:self.n, None, :] - goals[None]) ** 2).sum(2) <= reach * reach).any():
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
            r = min(2.0 * self.step, max(self.gamma * math.sqrt(math.log(self.n + 1) / (self.n + 1)), self.step))
            dn2 = ((P - new) ** 2).sum(1)
            nbrs = np.flatnonzero(dn2 <= r * r)
            if near not in nbrs:
                nbrs = np.append(nbrs, near)
            best, best_c, best_h = -1, math.inf, 0.0
            for q in nbrs[np.argsort(self.cost[nbrs] + np.sqrt(dn2[nbrs]))]:
                if self.cost[q] + math.sqrt(dn2[q]) >= best_c:
                    break
                c, h, _ = self.car_edge(self.P[q], self.H[q], new, start_skip if q == 0 else 0.0)
                if self.cost[q] + c < best_c:
                    best, best_c, best_h = int(q), self.cost[q] + c, h
            if best < 0:
                continue
            k = self.add(new, best, best_c)
            self.H[k] = best_h
            for q in nbrs:
                if q == best or q == 0 or best_c + math.sqrt(dn2[q]) >= self.cost[q]:
                    continue
                c, h, _ = self.car_edge(new, best_h, self.P[q])
                if best_c + c < self.cost[q] - 1e-9:
                    upd = self.resubtree(int(q), best_c + c, h)
                    if upd is not None:
                        self.reparent(int(q), k, best_c + c)
                        for u, (cu, hu) in upd.items():
                            self.cost[u], self.H[u] = cu, hu
        return self

    def resubtree(self, q, c_q, h_q):
        """New (cost, heading) for q's subtree if q were reached with cost c_q and heading h_q, or None
        if any edge below it would collide, any node would get dearer, or the subtree is too big to redo."""
        upd, stack = {q: (c_q, h_q)}, [q]
        while stack:
            u = stack.pop()
            cu, hu = upd[u]
            for v in self.children[u]:
                if len(upd) > self.max_subtree:
                    return None
                c, h, _ = self.car_edge(self.P[u], hu, self.P[v])
                if not math.isfinite(c) or cu + c > self.cost[v] + 1e-9:
                    return None
                upd[v] = (cu + c, h)
                stack.append(v)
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
        leave, where a dead end narrower than the circle would trap it."""
        if not hasattr(self, '_loop'):
            self._loop = {}
        if k not in self._loop:
            p, th = self.P[k], self.H[k]
            u = np.linspace(0.0, 2 * math.pi, int(2 * math.pi * self.R / self.ds) + 1)
            ok = False
            for s in (1.0, -1.0):
                c = (p[0] - s * self.R * math.sin(th), p[1] + s * self.R * math.cos(th))
                b = th - s * math.pi / 2 + s * u
                poses = np.stack([c[0] + self.R * np.cos(b), c[1] + self.R * np.sin(b), th + s * u], axis=1)
                if self.clear_at(poses):
                    ok = True
                    break
            self._loop[k] = ok
        return self._loop[k]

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
