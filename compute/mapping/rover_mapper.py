#!/usr/bin/env python3
"""Earth rover live mapper, lidar first: pose graph + occupancy grid + semantic object map + frontiers.

Pose graph (GTSAM iSAM2, SE(2), one node per keyframe every 1 m or 10 deg):
  lidar odometry  KISS-ICP between consecutive keyframes
  GPS             position prior from NavSatFix (heading left free)
  map alignment   pose prior from matching the scan's structure to the map-prior footprints (robust);
                  buildings the semantic layer has marked missing or shifted are left out of the match
Occupancy grid: 0.25 m log-odds with a max-height layer, rays in 2D, rebuilt from the optimised keyframe poses.
Semantic map:
  prior buildings  confirmed / missing / shifted (with the offset) / unobserved, from the walls' perimeter band
  new objects      clusters of occupied cells outside the prior, labelled by size and height
                   (car, tree, container, barrier, unknown), with an existence probability
  frontiers        free cells next to unknown, clustered
Outputs under <ns>/: slam/pose (PoseStamped, map = world ENU), map/occupancy (OccupancyGrid),
map/objects (String, JSON), slam/status (String, JSON).

Threads: the cloud callback only runs KISS-ICP (it must see every scan; odometry across skipped scans
fails) and queues keyframes; a worker thread owns the graph, the grid and the semantic layer.

Parameters (params file): ns, prior (JSON from world_unknowns.py or DeepGIS), origin_lat, origin_lon,
lidar_xyz (lidar position in the body frame, m), res, half_extent."""
import json, math, queue, threading, time

import gtsam
import numpy as np
import rclpy
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import String

L_OCC, L_FREE, L_MIN, L_MAX = 0.85, -0.4, -4.0, 4.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def cloud_xyz(m):
    f = {x.name: x.offset for x in m.fields}
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [f['x'], f['y'], f['z']], 'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dt, count=m.width * m.height)
    p = np.c_[a['x'], a['y'], a['z']].astype(np.float64)
    return p[np.isfinite(p).all(1)]


def voxel_down(p, v):
    if not len(p):
        return p
    _, idx = np.unique(np.floor(p / v).astype(np.int64), axis=0, return_index=True)
    return p[idx]


class Mapper(Node):
    def __init__(self):
        super().__init__('rover_mapper')
        P = lambda n, d: self.declare_parameter(n, d).value
        self.ns = P('ns', '/rover').rstrip('/')
        self.lat0, self.lon0 = math.radians(P('origin_lat', 0.0)), math.radians(P('origin_lon', 0.0))
        self.lidar_xyz = np.array(P('lidar_xyz', [0.15, 0.0, 1.65]), float)
        self.res, half = float(P('res', 0.25)), float(P('half_extent', 60.0))
        self.gps_sigma = float(P('gps_sigma', 1.0))
        prior_path = P('prior', '')
        self.prior = json.load(open(prior_path)).get('objects', []) if prior_path else []
        for b in self.prior:
            b['c'] = np.array(b['center'][:2], float); b['s'] = np.array(b['size'][:2], float)
        self.n = int(round(2 * half / self.res)); self.o = -half
        self.L = np.zeros((self.n, self.n), np.float32)
        self.Hz = np.zeros((self.n, self.n), np.float32)
        cfg = KISSConfig()
        cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = 60.0, 1.0, False
        cfg.mapping.voxel_size = 0.5
        self.kiss = KissICP(cfg)
        self.isam = gtsam.ISAM2()
        self.kfs = []                      # dict(stamp, odom (Pose2), pts (body, voxelised))
        self.est = None
        self.kf_q = queue.Queue()
        self.queued_odom = None            # odom of the newest queued keyframe (callback side)
        self.snap = None                   # (optimised pose, odom) of the newest processed keyframe
        self.scans = 0
        self.fixes = []                    # (t, e, n)
        self.counts = {'odom': 0, 'gps': 0, 'align': 0}
        self.align_last, self.bstate, self.objects, self.frontiers, self.next_id = {}, {}, [], [], 0
        self.last_rebuild, self.t0 = 0, time.time()
        q, ns = qos_profile_sensor_data, self.ns
        self.create_subscription(PointCloud2, f'{ns}/velodyne_points', self.on_cloud, q)
        self.create_subscription(NavSatFix, f'{ns}/mavros/global_position/raw/fix', self.on_fix, q)
        self.pose_pub = self.create_publisher(PoseStamped, f'{ns}/slam/pose', 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, f'{ns}/map/occupancy', 1)
        self.obj_pub = self.create_publisher(String, f'{ns}/map/objects', 1)
        self.status_pub = self.create_publisher(String, f'{ns}/slam/status', 1)
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f'{len(self.prior)} prior objects; grid {self.n}x{self.n} at {self.res} m')

    def worker(self):
        last_maps = time.time()
        while rclpy.ok():
            try:
                t, odom, body = self.kf_q.get(timeout=0.5)
                if not self.kfs:
                    self.init_graph(t, odom, body)
                else:
                    self.add_keyframe(t, odom, body, self.kfs[-1]['odom'].between(odom))
                if self.kfs:
                    self.snap = (self.est.atPose2(len(self.kfs) - 1), self.kfs[-1]['odom'])
            except queue.Empty:
                pass
            except Exception as e:
                self.get_logger().error(f'worker: {e!r}')
            if time.time() - last_maps > 2.0 and self.kf_q.qsize() < 3:
                last_maps = time.time()
                try:
                    self.publish_maps()
                except Exception as e:
                    self.get_logger().error(f'maps: {e!r}')

    # ---------------- inputs
    def on_fix(self, m):
        if m.status.status < 0 or not math.isfinite(m.latitude):
            return
        la, lo = math.radians(m.latitude), math.radians(m.longitude)
        R = 6378137.0
        e, n = (lo - self.lon0) * R * math.cos(self.lat0), (la - self.lat0) * R
        self.fixes.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, e, n))
        self.fixes = self.fixes[-200:]

    def fix_at(self, t):
        if not self.fixes:
            return None
        f = min(self.fixes, key=lambda x: abs(x[0] - t))
        return f if abs(f[0] - t) < 0.3 else None

    def on_cloud(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pts = cloud_xyz(m)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r > 1.0) & (r < 60.0)]
        if len(pts) < 200:
            return
        self.kiss.register_frame(pts, np.zeros(len(pts)))
        T = self.kiss.last_pose.copy()                      # odom <- lidar
        T[:3, 3] -= T[:3, :3] @ self.lidar_xyz              # odom <- body (lidar is not rotated)
        odom = gtsam.Pose2(T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0]))
        self.scans += 1
        if not self.kfs:
            if self.kf_q.empty() and self.fix_at(t) is not None:
                self.kf_q.put((t, odom, voxel_down(pts + self.lidar_xyz, 0.3)))
                self.queued_odom = odom
            return
        d = self.queued_odom.between(odom)
        if math.hypot(d.x(), d.y()) >= 1.0 or abs(d.theta()) >= math.radians(10):
            self.kf_q.put((t, odom, voxel_down(pts + self.lidar_xyz, 0.3)))
            self.queued_odom = odom
        snap = self.snap
        if snap is not None:
            self.publish_pose(m.header.stamp, snap[0].compose(snap[1].between(odom)))

    # ---------------- graph
    def init_graph(self, t, odom, body):
        f = self.fix_at(t)
        if f is None:
            return
        _, e, n = f
        yaw, frac = self.search_heading(body, e, n)
        sig_yaw = math.radians(5) if frac > 0.5 else math.pi
        g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
        x0 = gtsam.Pose2(e, n, yaw)
        g.add(gtsam.PriorFactorPose2(0, x0, gtsam.noiseModel.Diagonal.Sigmas(np.array([self.gps_sigma, self.gps_sigma, sig_yaw]))))
        v.insert(0, x0)
        self.isam.update(g, v)
        self.est = self.isam.calculateEstimate()
        self.kfs.append({'stamp': t, 'odom': odom, 'pts': body, 'used': (e, n)})
        self.integrate(body, x0)
        self.get_logger().info(f'initialised at E {e:.1f} N {n:.1f}, heading search {math.degrees(yaw):.0f} deg (ENU), structure on map {100 * frac:.0f}%')

    def add_keyframe(self, t, odom, body, d):
        k = len(self.kfs)
        g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
        dist = math.hypot(d.x(), d.y())
        g.add(gtsam.BetweenFactorPose2(k - 1, k, d, gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.05 + 0.03 * dist, 0.05 + 0.03 * dist, math.radians(1.0) + 0.03 * abs(d.theta())]))))
        self.counts['odom'] += 1
        guess = self.est.atPose2(k - 1).compose(d)
        f = self.fix_at(t)
        if f is not None:
            g.add(gtsam.PriorFactorPose2(k, gtsam.Pose2(f[1], f[2], guess.theta()),
                                         gtsam.noiseModel.Diagonal.Sigmas(np.array([self.gps_sigma, self.gps_sigma, 1e3]))))
            self.counts['gps'] += 1
        al = self.align(body, guess)
        if al:
            aligned = gtsam.Pose2(guess.x() + al['de'], guess.y() + al['dn'], guess.theta() + al['dyaw'])
            base = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.3, 0.3, math.radians(1.5)]))
            g.add(gtsam.PriorFactorPose2(k, aligned, gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Huber.Create(1.345), base)))
            self.counts['align'] += 1
        v.insert(k, guess)
        self.isam.update(g, v)
        self.isam.update()
        self.est = self.isam.calculateEstimate()
        self.kfs.append({'stamp': t, 'odom': odom, 'pts': body})
        moved = max((math.hypot(self.est.atPose2(i).x() - kf.get('used', (0, 0))[0], self.est.atPose2(i).y() - kf.get('used', (0, 0))[1])
                     for i, kf in enumerate(self.kfs[:-1]) if 'used' in kf), default=0.0)
        if moved > 1.0 or k - self.last_rebuild >= 25:
            self.rebuild()
        else:
            self.integrate(body, self.est.atPose2(k))
            self.kfs[-1]['used'] = (self.est.atPose2(k).x(), self.est.atPose2(k).y())

    # ---------------- map alignment (the semantic layer's localisation factor)
    def usable_prior(self, near, radius=70.0):
        return [b for b in self.prior if b.get('category') == 'building' and np.linalg.norm(b['c'] - near) < radius
                and self.bstate.get(b['id'], {}).get('state') not in ('missing', 'shifted')]

    @staticmethod
    def score(en, bl):
        hit = np.zeros(len(en), bool)
        for b in bl:
            dd = en - b['c']
            c, s = math.cos(-b['yaw']), math.sin(-b['yaw'])
            lx, ly = dd[:, 0] * c - dd[:, 1] * s, dd[:, 0] * s + dd[:, 1] * c
            hit |= (np.abs(lx) < b['s'][0] / 2 + 0.3) & (np.abs(ly) < b['s'][1] / 2 + 0.3)
        return int(hit.sum())

    def structure(self, body):
        st = body[(body[:, 2] > 0.4) & (body[:, 2] < 6.0), :2]
        if len(st) > 1500:
            st = st[np.linspace(0, len(st) - 1, 1500).astype(int)]
        return st

    def to_world(self, xy, x, y, th):
        c, s = math.cos(th), math.sin(th)
        return np.c_[xy[:, 0] * c - xy[:, 1] * s + x, xy[:, 0] * s + xy[:, 1] * c + y]

    def search_heading(self, body, e, n):
        st, bl = self.structure(body), self.usable_prior(np.array([e, n]))
        if len(st) < 50 or not bl:
            return 0.0, 0.0
        best = max((self.score(self.to_world(st, e, n, math.radians(a)), bl), math.radians(a)) for a in range(0, 360, 2))
        return best[1], best[0] / len(st)

    def align(self, body, guess):
        st = self.structure(body)
        bl = self.usable_prior(np.array([guess.x(), guess.y()]))
        if len(st) < 80 or not bl:
            return None
        x, y, th = guess.x(), guess.y(), guess.theta()
        raw = self.score(self.to_world(st, x, y, th), bl)
        dyaw = max((self.score(self.to_world(st, x, y, th + math.radians(a)), bl), math.radians(a)) for a in np.arange(-8, 8.5, 0.5))[1]
        sh = max((self.score(self.to_world(st, x + de, y + dn, th + dyaw), bl), de, dn)
                 for de in np.arange(-1.5, 1.6, 0.5) for dn in np.arange(-1.5, 1.6, 0.5))
        frac = sh[0] / len(st)
        self.align_last = {'dyaw_deg': round(math.degrees(dyaw), 2), 'de': sh[1], 'dn': sh[2], 'raw': round(raw / len(st), 3), 'aligned': round(frac, 3)}
        if frac < 0.35 or sh[0] < raw:
            return None
        return {'dyaw': dyaw, 'de': sh[1], 'dn': sh[2]}

    # ---------------- occupancy grid
    def cell(self, xy):
        return np.floor((xy - self.o) / self.res).astype(np.int64)

    def integrate(self, body, pose):
        x, y, th = pose.x(), pose.y(), pose.theta()
        z = body[:, 2]
        keep = z < 6.0
        body, z = body[keep], z[keep]
        world = self.to_world(body[:, :2], x, y, th)
        occ = z > 0.3
        sensor = self.to_world(self.lidar_xyz[None, :2], x, y, th)[0]
        ends = world.copy()
        vec = ends - sensor
        L = np.linalg.norm(vec, axis=1)
        L = np.where(occ, L - 0.3, L)
        ends = ends[L > 0.3]; vec = vec[L > 0.3]; Lk = L[L > 0.3]
        if len(ends) > 2500:
            sel = np.linspace(0, len(ends) - 1, 2500).astype(int)
            ends, vec, Lk = ends[sel], vec[sel], Lk[sel]
        steps = np.arange(0, 60.0, self.res)
        tt = steps[None, :] / np.maximum(np.linalg.norm(vec, axis=1), 1e-6)[:, None]
        mask = steps[None, :] < Lk[:, None]
        free_xy = sensor + (vec[:, None, :] * tt[..., None])[mask]
        fc = self.cell(free_xy)
        fc = fc[(fc >= 0).all(1) & (fc < self.n).all(1)]
        if len(fc):
            fc = np.unique(fc, axis=0)
            self.L[fc[:, 1], fc[:, 0]] += L_FREE
        oc = self.cell(world[occ])
        ok = (oc >= 0).all(1) & (oc < self.n).all(1)
        oc, oz = oc[ok], z[occ][ok]
        if len(oc):
            uc, inv = np.unique(oc, axis=0, return_inverse=True)
            self.L[uc[:, 1], uc[:, 0]] += L_OCC
            hz = np.zeros(len(uc)); np.maximum.at(hz, inv.ravel(), oz)
            self.Hz[uc[:, 1], uc[:, 0]] = np.maximum(self.Hz[uc[:, 1], uc[:, 0]], hz)
        np.clip(self.L, L_MIN, L_MAX, out=self.L)

    def rebuild(self):
        self.L[:] = 0; self.Hz[:] = 0
        for i, kf in enumerate(self.kfs):
            p = self.est.atPose2(i)
            self.integrate(kf['pts'], p)
            kf['used'] = (p.x(), p.y())
        self.last_rebuild = len(self.kfs)

    # ---------------- semantics
    def band_cells(self, b, shift=(0.0, 0.0), lo_d=-0.6, hi_d=0.6):
        """Cells whose distance outside the footprint (negative inside) lies in (lo_d, hi_d)."""
        hx, hy = b['s'] / 2
        c0 = b['c'] + shift
        r = math.hypot(hx, hy) + hi_d + 0.5
        lo, hi = self.cell(c0 - r), self.cell(c0 + r) + 1
        lo, hi = np.clip(lo, 0, self.n), np.clip(hi, 0, self.n)
        if (hi <= lo).any():
            return None
        gx, gy = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]))
        cx, cy = self.o + (gx + 0.5) * self.res, self.o + (gy + 0.5) * self.res
        c, s = math.cos(-b['yaw']), math.sin(-b['yaw'])
        dx, dy = cx - c0[0], cy - c0[1]
        lx, ly = dx * c - dy * s, dx * s + dy * c
        outside = np.maximum(np.abs(lx) - hx, np.abs(ly) - hy)
        m = (outside > lo_d) & (outside < hi_d)
        return gy[m], gx[m]

    def buildings_state(self, occ, known, here):
        out = {}
        for b in self.prior:
            if b.get('category') != 'building' or np.linalg.norm(b['c'] - here) > 70:
                continue
            band = self.band_cells(b)
            if band is None:
                continue
            obs = known[band].sum()
            n_occ = occ[band].sum()
            st = {'state': 'unobserved', 'observed_cells': int(obs), 'occupied_frac': round(float(n_occ / obs), 2) if obs else 0.0}
            if obs >= 15:
                frac = n_occ / obs
                st['state'] = 'confirmed' if frac >= 0.25 else 'missing' if (frac < 0.08 and obs >= 25) else 'uncertain'
                best = (n_occ, 0.0, 0.0)
                if np.linalg.norm(b['c'] - here) < 40:
                    def count(de, dn):
                        bc = self.band_cells(b, (de, dn))
                        return (occ[bc].sum(), known[bc].sum()) if bc is not None else (0, 0)
                    coarse = max((count(de, dn)[0], de, dn) for de in np.arange(-4, 4.5, 1.0) for dn in np.arange(-4, 4.5, 1.0))
                    fine = max((count(coarse[1] + de, coarse[2] + dn)[0], coarse[1] + de, coarse[2] + dn)
                               for de in (-0.5, 0, 0.5) for dn in (-0.5, 0, 0.5))
                    best = max(best, fine)
                # a shift needs the moved outline itself to be well filled, not just more hits than an empty band
                s_occ, s_obs = count(best[1], best[2]) if best[1] or best[2] else (n_occ, obs)
                if (best[0] >= max(20, 2.0 * max(n_occ, 1)) and math.hypot(best[1], best[2]) >= 1.5
                        and s_obs and s_occ / s_obs >= 0.25):
                    st.update(state='shifted', shift_e=float(best[1]), shift_n=float(best[2]), shifted_occupied=int(best[0]))
            out[b['id']] = st
        return out

    def classify_object(self, L, W, h):
        if h >= 3.5 and L <= 6.5:
            return 'tree'
        if 4.8 <= L <= 7.5 and 1.6 <= W <= 3.4 and 1.9 <= h <= 3.3:
            return 'container'
        if 2.8 <= L <= 6.0 and W <= 2.8 and 0.9 <= h <= 2.2:
            return 'car'
        if h < 1.3 and W < 1.2:
            return 'barrier'
        return 'unknown'

    def find_objects(self, occ):
        mask = occ.copy()
        for b in self.prior:
            if b.get('category') != 'building':
                continue
            st = self.bstate.get(b['id'], {})
            shift = (st.get('shift_e', 0.0), st.get('shift_n', 0.0)) if st.get('state') == 'shifted' else (0.0, 0.0)
            for sh in {(0.0, 0.0), shift}:
                band = self.band_cells(b, sh, lo_d=-1e9, hi_d=1.1)        # footprint and its wall band
                if band is not None:
                    mask[band] = False
                near = self.band_cells(b, sh, lo_d=1.0, hi_d=2.5)         # tall returns just off a wall are wall smear
                if near is not None:
                    tall = self.Hz[near] > 4.0
                    mask[near[0][tall], near[1][tall]] = False
        lab, n = ndimage.label(ndimage.binary_closing(mask, np.ones((3, 3))), np.ones((3, 3)))
        objs = []
        for i in range(1, n + 1):
            ys, xs = np.nonzero(lab == i)
            if len(xs) < 4:
                continue
            pts = np.c_[self.o + (xs + 0.5) * self.res, self.o + (ys + 0.5) * self.res]
            c = pts.mean(0)
            ev, evec = np.linalg.eigh(np.cov((pts - c).T) + 1e-6 * np.eye(2))
            ax = evec[:, 1]
            proj = (pts - c) @ evec
            L_, W_ = float(np.ptp(proj[:, 1]) + self.res), float(np.ptp(proj[:, 0]) + self.res)
            h = float(self.Hz[ys, xs].max())
            if L_ > 25:
                continue
            p_ex = float(np.mean(1 / (1 + np.exp(-self.L[ys, xs]))))
            objs.append({'center': [round(float(c[0]), 2), round(float(c[1]), 2)], 'length': round(L_, 2), 'width': round(W_, 2),
                         'height': round(h, 2), 'yaw': round(math.atan2(ax[1], ax[0]), 3), 'cells': int(len(xs)),
                         'p_exists': round(p_ex, 3), 'category': self.classify_object(L_, W_, h)})
        prev = self.objects
        for o in objs:
            m = min(prev, key=lambda q: math.dist(q['center'], o['center']), default=None)
            if m is not None and math.dist(m['center'], o['center']) < 2.5:
                o['id'], o['first_seen'] = m['id'], m['first_seen']
            else:
                o['id'], o['first_seen'] = f'obj_{self.next_id}', round(time.time() - self.t0, 1)
                self.next_id += 1
        self.objects = objs

    def find_frontiers(self, free, unknown):
        nb = ndimage.binary_dilation(unknown, np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))
        fr = free & nb
        lab, n = ndimage.label(fr, np.ones((3, 3)))
        out = []
        for i in range(1, n + 1):
            ys, xs = np.nonzero(lab == i)
            if len(xs) < 8:
                continue
            out.append({'center': [round(float(self.o + (xs.mean() + 0.5) * self.res), 2), round(float(self.o + (ys.mean() + 0.5) * self.res), 2)],
                        'cells': int(len(xs))})
        self.frontiers = sorted(out, key=lambda f: -f['cells'])[:30]

    # ---------------- outputs
    def publish_pose(self, stamp, p):
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = stamp, 'map'
        m.pose.position.x, m.pose.position.y = p.x(), p.y()
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p.theta() / 2), math.cos(p.theta() / 2)
        self.pose_pub.publish(m)

    def publish_maps(self):
        if self.est is None:
            return
        occ, free = self.L > 0.85, self.L < -0.85
        known = occ | free
        k = len(self.kfs) - 1
        cur = self.est.atPose2(k)
        here = np.array([cur.x(), cur.y()])
        self.bstate = self.buildings_state(occ, known, here)
        self.find_objects(occ)
        self.find_frontiers(free, ~known)
        g = OccupancyGrid()
        g.header.stamp, g.header.frame_id = self.get_clock().now().to_msg(), 'map'
        g.info.resolution, g.info.width, g.info.height = self.res, self.n, self.n
        g.info.origin.position.x = g.info.origin.position.y = self.o
        g.info.origin.orientation.w = 1.0
        data = np.full(self.L.shape, -1, np.int8)
        data[known] = np.clip(100 / (1 + np.exp(-self.L[known])), 0, 100).astype(np.int8)
        g.data = data.ravel().tolist()
        self.grid_pub.publish(g)
        doc = {'pose': {'e': round(cur.x(), 2), 'n': round(cur.y(), 2), 'yaw_enu_deg': round(math.degrees(cur.theta()), 1)},
               'keyframes': len(self.kfs), 'factors': self.counts, 'align': self.align_last,
               'known_m2': round(float(known.sum()) * self.res ** 2, 1), 'buildings': self.bstate,
               'objects': self.objects, 'frontiers': self.frontiers}
        self.obj_pub.publish(String(data=json.dumps(doc)))
        self.status_pub.publish(String(data=json.dumps({k: doc[k] for k in ('pose', 'keyframes', 'factors', 'align', 'known_m2')})))
        if int(time.time() - self.t0) % 10 < 2:
            states = {}
            for v in self.bstate.values():
                states[v['state']] = states.get(v['state'], 0) + 1
            self.get_logger().info(f"scans {self.scans} kf {len(self.kfs)} queued {self.kf_q.qsize()} factors {self.counts} known {doc['known_m2']} m2 buildings {states} "
                                   f"objects {len(self.objects)} frontiers {len(self.frontiers)} align {self.align_last}")


def main():
    rclpy.init()
    n = Mapper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
