#!/usr/bin/env python3
"""Earth rover live mapper, lidar first: pose graph + occupancy grid + semantic object map + frontiers.

Pose graph (GTSAM iSAM2, SE(2), one node per keyframe every 1 m or 10 deg of odometry, or 1 m of GPS):
  lidar odometry  KISS-ICP between consecutive keyframes, each scan's initial guess rotated by the gyro
                  (mavros/imu/data_raw) integrated since the last scan; on open ground ICP can stall
                  (flat terrain constrains no horizontal motion) or replay its constant-velocity guess,
                  so a step that disagrees with GPS over the same interval keeps its rotation, and its
                  translation becomes the forward chord the GPS saw, weakened to gps_sigma
  GPS             position prior from NavSatFix, and a robust heading prior from the GPS course on
                  steps of 1.2 m or more turning under 60 deg (the rover drives forward; gps_course:=false if not)
  map alignment   pose prior from matching the scan's structure to the map-prior footprints (robust);
                  buildings the semantic layer has marked missing or shifted are left out of the match
Occupancy grid: 0.25 m log-odds with a max-height layer, rays in 2D, rebuilt from the optimised keyframe poses.
Elevation: ground height per cell (lowest return, from the nearest look), in a gravity-levelled frame:
every keyframe's points are levelled with the accelerometer's gravity over the second before it
(mavros/imu/data_raw; KISS-ICP's roll and pitch drift on open ground), and its heights are registered to
the map by the median offset over cells both saw from within 12 m (KISS-ICP's height drifts too).
Published as map/elevation (sensor_msgs/Image, 32FC1, NaN unknown; same width, height, origin and
resolution as map/occupancy) for the planner's tip-over check.
Semantic map:
  prior buildings  confirmed / missing / shifted (with the offset) / unobserved, from the walls' perimeter band
  new objects      clusters of occupied cells outside the prior, with an existence probability; labelled
                   (car, tree, container, barrier, unknown) from the 3D points over each footprint, with
                   heights above every scan's own ground, a trunk circle fit, and a promotion gate
                   (objects3d.py; objects_3d:=false for the footprint-and-max-height rules alone)
  frontiers        free cells next to unknown, clustered
Outputs under <ns>/: slam/pose (PoseStamped, map = world ENU), map/occupancy (OccupancyGrid),
map/objects (String, JSON), slam/status (String, JSON).

Threads: the cloud callback only runs KISS-ICP (it must see every scan; odometry across skipped scans
fails) and queues keyframes; IMU and GPS callbacks run beside it, so a scan's gyro samples are in before
it is registered; a worker thread owns the graph, the grid and the semantic layer.

ROS 2 scene outputs (scene_outputs.py): map/local (rolling costmap), map/cloud, map/markers, slam/path,
TF map -> <ns>/slam_base_link. A String on <ns>/map/save names a directory to write the map_server
pairs, the cloud, the trajectory and the scene graph into.

Parameters (params file): ns, gps (false: no NavSatFix, start at initial_pose [x, y, yaw]), prior (JSON from world_unknowns.py or DeepGIS), origin_lat, origin_lon,
lidar_xyz (lidar position in the body frame, m), res, half_extent, map_center ([x, y] the grid is centred on, default the origin), ground (plane: heights are taken from
the rover's own ground plane, for flat streets; local: from the lowest return within ~1.5 m, for terrain,
so slopes under ~11 deg are ground and steeper ones, rocks and walls are obstacles)."""
import json, math, os, queue, threading, time
from contextlib import contextmanager

import gtsam
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy import ndimage
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

import objects3d as o3
import scene_outputs as so

L_OCC, L_FREE, L_MIN, L_MAX = 0.85, -0.4, -4.0, 4.0
BUILDINGS = ('building', 'house')
FREE_BELOW_M = 0.6          # ray height under which it clears cells (anything taller than this would have stopped it)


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


def gyro_rotation(samples, t0, t1):
    """Body rotation from t0 to t1 (R_t0^T R_t1) integrating (t, wx, wy, wz) samples, each held until the next;
    None if the samples do not cover the interval."""
    if len(samples) < 2 or samples[0][0] > t0 or samples[-1][0] < t1 - 0.05:
        return None
    R = np.eye(3)
    for k in range(len(samples)):
        a = max(samples[k][0], t0)
        b = min(samples[k + 1][0] if k + 1 < len(samples) else t1, t1)
        if b <= a:
            continue
        w = np.asarray(samples[k][1:], float) * (b - a)
        th = np.linalg.norm(w)
        if th < 1e-12:
            continue
        K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]) / th
        R = R @ (np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K)
    return R


def level_from(acc):
    """Rotation taking the accelerometer's specific force at rest (which points up) onto +z."""
    u = np.asarray(acc, float) / np.linalg.norm(acc)
    v, c = np.cross(u, [0.0, 0.0, 1.0]), u[2]
    s = np.linalg.norm(v)
    if s < 1e-9:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - c) / s ** 2)


class Mapper(Node):
    def __init__(self):
        super().__init__('rover_mapper')
        P = lambda n, d: self.declare_parameter(n, d).value
        self.ns = P('ns', '/rover').rstrip('/')
        self.lat0, self.lon0 = math.radians(P('origin_lat', 0.0)), math.radians(P('origin_lon', 0.0))
        self.lidar_xyz = np.array(P('lidar_xyz', [0.15, 0.0, 1.65]), float)
        self.res, half = float(P('res', 0.25)), float(P('half_extent', 60.0))
        self.gps_sigma = float(P('gps_sigma', 1.0))
        # GPS-denied (gps:=false): no NavSatFix; the graph starts at initial_pose [x, y, yaw] (map frame,
        # ENU, yaw from +x) held by a tight prior, and lidar + gyro odometry carry it from there
        self.use_gps = bool(P('gps', True))
        self.init_pose = [float(v) for v in P('initial_pose', [0.0, 0.0, 0.0])]
        # publish_z: slam/pose z = initial_z + the body's levelled lidar-odometry climb since the first scan
        # (0 otherwise), for estimators that need a height and have no other source
        self.publish_z, self.init_z = bool(P('publish_z', False)), float(P('initial_z', 0.0))
        self.gps_course = bool(P('gps_course', True))
        self.ground = P('ground', 'plane')
        prior_path = P('prior', '')
        self.prior = json.load(open(prior_path)).get('objects', []) if prior_path else []
        for b in self.prior:
            b['c'] = np.array(b['center'][:2], float); b['s'] = np.array(b['size'][:2], float)
            b['bldg'] = b.get('category') in BUILDINGS
        # the grid is centred on map_center (the map origin unless set): a map frame shared with other vehicles
        # need not start at the rover
        self.n = int(round(2 * half / self.res))
        self.o = np.asarray(P('map_center', [0.0, 0.0]), float)[:2] - half
        self.L = np.zeros((self.n, self.n), np.float32)
        self.Hz = np.zeros((self.n, self.n), np.float32)
        self.elev_range = float(P('elevation_range_m', 25.0))
        self.E = np.full((self.n, self.n), np.nan, np.float32)    # ground height, levelled frame
        self.Er = np.full((self.n, self.n), np.inf, np.float32)   # range it was seen from
        self.R0, self.acc, self.t_first = None, [], None           # levelling from the IMU at start-up
        # KISS-ICP's constant-velocity guess lags every turn, and on open ground with little structure ICP
        # settles there: badger's lidar odometry registered 74 of a 180 deg U-turn. The gyro gives the rotation.
        self.gyro_prior = bool(P('gyro_prior', True))
        # and with sparse rings on open ground ICP's rotation is barely constrained: it walked badger's heading
        # tens of degrees off a gyro that agreed with the truth to 0.1 deg in 5 s. Beyond this per-scan gate the
        # scan keeps the gyro's rotation and ICP's translation.
        self.icp_rot_gate = math.radians(float(P('icp_rotation_gate_deg', 0.5)))
        self.gyro, self.t_scan, self.acc_hist = [], None, []
        self.gyro_dev = []                                          # |ICP yaw - gyro yaw| per scan, deg
        self.icp_stats = []                                         # (threshold, |translation correction|, points)
        cfg = KISSConfig()
        cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = 60.0, 1.0, False
        cfg.mapping.voxel_size = 0.5
        self.kiss = KissICP(cfg)
        self.isam = gtsam.ISAM2()
        self.kfs = []                      # dict(stamp, odom (Pose2), pts (body, voxelised))
        self.est = None
        self.kf_q = queue.Queue()
        self.queued_odom, self.queued_t = None, 0.0   # newest queued keyframe (callback side)
        self.snap = None                   # (optimised pose, odom) of the newest processed keyframe
        self.scans = 0
        self.fixes = []                    # (t, e, n)
        self.counts = {'odom': 0, 'gps': 0, 'align': 0, 'odom_weak': 0, 'course': 0}
        self.align_last, self.bstate, self.objects, self.frontiers, self.next_id = {}, {}, [], [], 0
        self.last_rebuild, self.t0, self.t_rebuild = 0, time.time(), 0.0
        self.rebuild_s = float(P('rebuild_s', 20.0))
        self.use_3d = bool(P('objects_3d', True))
        self.obj3d = o3.ObjectCloud(mode=self.ground, keep_range_m=float(P('object_range_m', 30.0)))
        self.promoter = o3.Promoter(window=int(P('promote_window', 3)))
        ns = self.ns
        self.inputs_cg, self.cloud_cg, self.subs = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup(), []
        self.subscribe_inputs()
        # a restarted mapper's subscriptions can lose their zenoh route when the old process's endpoints
        # retire after the new ones announced: scans stop while the twin keeps publishing
        self.t_cloud = time.time()
        self.create_timer(5.0, self.watch_inputs, callback_group=MutuallyExclusiveCallbackGroup())
        self.gyro_miss, self.dup_scans = 0, 0
        self.unlevelled, self.t_imu, self.imu_stamp = 0, 0.0, None
        self.up, self.t_up, self.t_up0, self.up_hist = None, 0.0, 0.0, []
        self.up_gain = float(P('imu_up_gain', 0.1))
        self.elev_pub = self.create_publisher(Image, f'{ns}/map/elevation', 1)
        self.pose_pub = self.create_publisher(PoseStamped, f'{ns}/slam/pose', 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, f'{ns}/map/occupancy', 1)
        self.obj_pub = self.create_publisher(String, f'{ns}/map/objects', 1)
        self.status_pub = self.create_publisher(String, f'{ns}/slam/status', 1)
        self.local_pub = self.create_publisher(OccupancyGrid, f'{ns}/map/local', 1)
        self.cloud_pub = self.create_publisher(PointCloud2, f'{ns}/map/cloud', 1)
        self.marker_pub = self.create_publisher(MarkerArray, f'{ns}/map/markers', 1)
        self.path_pub = self.create_publisher(Path, f'{ns}/slam/path', 1)
        self.tfb = TransformBroadcaster(self)
        self.base_frame = f"{ns.strip('/')}/slam_base_link"
        self.save_req, self.n_maps, self.last_stamp = None, 0, None
        self.integrated_t, self.map_t = None, None
        # Three paces. The worker integrates keyframes and leaves a copy of the grids (map_snap) after each one.
        # publish_ground sends that copy at map_rate_hz whatever else is going on: a rover that is moving plans
        # and brakes on it. publish_scene (buildings, objects, frontiers, markers) is slower work and waits for
        # the keyframe queue, at most scene_max_s. Before this split one loop did all three and published nothing
        # with three keyframes queued, so the ground map stopped for 10-15 s whenever the rover drove.
        self.map_rate = float(P('map_rate_hz', 2.0))
        self.scene_s, self.scene_max_s = float(P('scene_s', 2.0)), float(P('scene_max_s', 10.0))
        self.kf_put = self.kf_done = 0     # keyframes queued (scan callback) and finished (worker)
        self.ready = None                  # (stamp s, kf_put) of the newest levelled scan, set after any queueing
        self.map_snap = None               # {'L', 'E', 't', 'done', 'pose'}: grids as of kf_done keyframes
        self.scene_lock = threading.Lock()
        self.obj_lock = threading.Lock()   # obj3d and Hz: the worker writes them, find_objects reads them
        self.cost, self.cost_lock = {}, threading.Lock()
        self.t_pose_pub, self.pose_gap, self.t_log = None, 0.0, 0.0
        self.create_subscription(String, f'{ns}/map/save', lambda m: setattr(self, 'save_req', m.data), 1)
        threading.Thread(target=self.worker, daemon=True).start()
        threading.Thread(target=self.ground_loop, daemon=True).start()
        threading.Thread(target=self.scene_loop, daemon=True).start()
        self.get_logger().info(f'{len(self.prior)} prior objects; grid {self.n}x{self.n} at {self.res} m; '
                               f'ground map at {self.map_rate:g} Hz')

    @contextmanager
    def timed(self, name):
        t = time.perf_counter()
        try:
            yield
        finally:
            d = time.perf_counter() - t
            with self.cost_lock:
                c = self.cost.setdefault(name, [0, 0.0, 0.0])
                c[0] += 1; c[1] += d; c[2] = max(c[2], d)

    def cost_report(self):
        """'name mean/max ms xN' for each timed step since the last report."""
        with self.cost_lock:
            cost, self.cost = self.cost, {}
            gap, self.pose_gap = self.pose_gap, 0.0
        return (', '.join(f'{k} {1e3 * c[1] / c[0]:.0f}/{1e3 * c[2]:.0f} ms x{c[0]}' for k, c in sorted(cost.items()))
                + f', longest wait between poses {gap:.2f} s')

    def snapshot(self):
        if self.est is None or not self.kfs:
            self.map_snap = {'L': None, 'E': None, 't': None, 'done': self.kf_done, 'pose': None}
            return
        p = self.est.atPose2(len(self.kfs) - 1)
        self.map_snap = {'L': self.L.copy(), 'E': self.E.copy(), 't': self.integrated_t, 'done': self.kf_done,
                         'pose': (p.x(), p.y(), p.theta())}

    def worker(self):
        while rclpy.ok():
            try:
                t, odom, body, zb, fix = self.kf_q.get(timeout=0.5)
            except queue.Empty:
                t = None
            if t is not None:
                try:
                    with self.timed('keyframe'):
                        if not self.kfs:
                            self.init_graph(t, odom, body, zb, fix)
                        else:
                            self.add_keyframe(t, odom, body, zb, self.kfs[-1]['odom'].between(odom), fix)
                    if self.kfs:
                        self.snap = (self.est.atPose2(len(self.kfs) - 1), self.kfs[-1]['odom'])
                        if math.isfinite(zb):
                            self.integrated_t = t
                except Exception as e:
                    self.get_logger().error(f'worker: {e!r}')
                # counted whether or not it worked: a keyframe that failed is not going to be integrated later
                self.kf_done += 1
                self.snapshot()
            if self.save_req and self.est is not None:
                try:
                    self.publish_scene(cloud=True)   # a save writes the objects and frontiers of the map it saves
                except Exception as e:
                    self.get_logger().error(f'scene: {e!r}')
                d, self.save_req = self.save_req, None
                try:
                    here = self.est.atPose2(len(self.kfs) - 1)
                    info = so.save_all(d, self.L, self.res, self.o, (here.x(), here.y()), self.kfs, self.kf_poses(),
                                       self.prior, self.bstate, self.objects, self.frontiers,
                                       round(float(((self.L > 0.85) | (self.L < -0.85)).sum()) * self.res ** 2, 1))
                    np.save(f'{d}/elevation.npy', self.E)
                    with open(f'{d}/elevation.json', 'w') as f:
                        json.dump({'origin': [float(self.o[0]), float(self.o[1])], 'resolution': self.res, 'frame': 'map, gravity-levelled; NaN unknown'}, f)
                    self.get_logger().info(f'map saved: {info}')
                except Exception as e:
                    self.get_logger().error(f'save: {e!r}')

    def ground_loop(self):
        """Occupancy and elevation at map_rate_hz, from the worker's latest copy."""
        period = 1.0 / max(self.map_rate, 0.1)
        while rclpy.ok():
            t = time.monotonic()
            try:
                with self.timed('ground map'):
                    self.publish_ground()
            except Exception as e:
                self.get_logger().error(f'ground map: {e!r}')
            time.sleep(max(0.05, period - (time.monotonic() - t)))

    def scene_loop(self):
        """Buildings, objects, frontiers and the displays: every scene_s when no keyframe is waiting, and
        at least every scene_max_s when there always is one."""
        last = time.monotonic()
        while rclpy.ok():
            time.sleep(0.2)
            since = time.monotonic() - last
            if since < self.scene_s or (self.kf_put > self.kf_done and since < self.scene_max_s):
                continue
            last = time.monotonic()
            try:
                self.publish_scene()
            except Exception as e:
                self.get_logger().error(f'scene: {e!r}')

    def kf_poses(self):
        return [(p.x(), p.y(), p.theta()) for p in (self.est.atPose2(i) for i in range(len(self.kfs)))]

    # ---------------- inputs
    def subscribe_inputs(self):
        for s in self.subs:
            self.destroy_subscription(s)
        ns = self.ns
        # IMU and GPS on their own thread with deep queues: a scan's ICP takes longer than five IMU samples,
        # and a scan needs the gyro samples up to its own stamp before it can be registered
        deep = lambda n: QoSProfile(depth=n, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs = [
            self.create_subscription(Imu, f'{ns}/mavros/imu/data_raw', self.on_imu, deep(500), callback_group=self.inputs_cg),
            self.create_subscription(PointCloud2, f'{ns}/velodyne_points', self.on_cloud, qos_profile_sensor_data,
                                     callback_group=self.cloud_cg)]
        if self.use_gps:
            self.subs.append(self.create_subscription(NavSatFix, f'{ns}/mavros/global_position/raw/fix', self.on_fix,
                                                      deep(100), callback_group=self.inputs_cg))

    def watch_inputs(self):
        if time.time() - self.t_cloud > 15.0:
            self.get_logger().warning(f'no scan for {time.time() - self.t_cloud:.0f} s: re-creating the input subscriptions')
            self.subscribe_inputs()
            self.t_cloud = time.time()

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

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        a = m.linear_acceleration
        w = m.angular_velocity
        if ((self.imu_stamp is not None and t <= self.imu_stamp)
                or not all(map(math.isfinite, (a.x, a.y, a.z, w.x, w.y, w.z)))):
            return
        self.imu_stamp, self.t_imu = t, time.time()
        if self.R0 is None:
            self.acc = (self.acc + [(a.x, a.y, a.z)])[-50:]
        self.gyro.append((t, w.x, w.y, w.z))
        if len(self.gyro) > 1000:
            del self.gyro[:200]
        self.acc_hist.append((t, a.x, a.y, a.z))
        if len(self.acc_hist) > 1000:
            del self.acc_hist[:200]
        self.track_up(t, (w.x, w.y, w.z), (a.x, a.y, a.z))

    def track_up(self, t, w, a):
        """Gravity's direction in the body frame: the gyro carries it through starts, stops and turns, and the
        accelerometer pulls it back (time constant 1/imu_up_gain s, 0.5 s for the first 3 s) only while it reads
        close to 1 g. The accelerometer's mean alone tilts by the rover's own acceleration: on a badger drive
        its 1 s mean was 3.3 deg off at p90 and 7.8 at p99 (1.4-3.4 m of height at the 25 m the elevation map
        reaches); this was 0.8 / 1.2."""
        a = np.asarray(a, float)
        n = float(np.linalg.norm(a))
        if self.up is None or not 0.0 < t - self.t_up < 0.5:
            self.t_up = t
            if 8.0 < n < 11.6:
                self.up, self.t_up0 = a / n, t
            return
        dt, self.t_up = t - self.t_up, t
        u = self.up - np.cross(w, self.up) * dt     # a world-fixed direction seen from a body turning at w
        if abs(n - 9.81) < 0.5:
            g = 2.0 if t - self.t_up0 < 3.0 else self.up_gain
            u = u + min(g * dt, 1.0) * (a / n - u)
        self.up = u / np.linalg.norm(u)
        self.up_hist.append((t, *self.up))
        if len(self.up_hist) > 1000:
            del self.up_hist[:200]

    def up_at(self, t):
        for s in reversed(list(self.up_hist)):
            if s[0] <= t + 0.05:
                return np.array(s[1:]) if t - s[0] < 0.1 else None
        return None

    def levelled(self, T, pts, t):
        """Body points rotated into the gravity-levelled, heading-aligned frame, and the body's height.
        Tilt from track_up at the scan's time; KISS-ICP's attitude only without an IMU, and then the height is
        NaN: such a keyframe still maps obstacles but stays out of the elevation map (a degree of tilt is
        0.2 m at 12 m, which made flat ground read rough after badger's IMU stopped arriving)."""
        u = self.up_at(t)
        zb = float((self.R0 @ T[:3, 3])[2])
        if u is not None:
            Rlev = level_from(u)
        else:
            Rw = self.R0 @ T[:3, :3]
            psi = math.atan2(Rw[1, 0], Rw[0, 0])
            c, s = math.cos(psi), math.sin(psi)
            Rlev = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) @ Rw
            zb = float('nan')
            self.unlevelled += 1
        return voxel_down(pts + self.lidar_xyz, 0.3) @ Rlev.T, zb

    def register(self, pts, Rg):
        """KissICP.register_frame (kiss_icp 1.x), with ICP's rotation held to the gyro's (Rg, None without)
        within icp_rotation_gate_deg before the scan goes into the local map."""
        k = self.kiss
        frame = k.preprocessor.preprocess(pts, np.zeros(len(pts)), k.last_delta)
        source, frame_down = k.voxelize(frame)
        sigma = k.adaptive_threshold.get_threshold()
        guess = k.last_pose @ k.last_delta
        new = k.registration.align_points_to_map(points=source, voxel_map=k.local_map, initial_guess=guess,
                                                 max_correspondance_distance=3 * sigma, kernel=sigma)
        if Rg is not None:
            D = k.last_pose[:3, :3].T @ new[:3, :3]
            dev = wrap(math.atan2(D[1, 0], D[0, 0]) - math.atan2(Rg[1, 0], Rg[0, 0]))
            self.gyro_dev = (self.gyro_dev + [abs(math.degrees(dev))])[-200:]
            if abs(dev) > self.icp_rot_gate:
                new = new.copy()
                new[:3, :3] = guess[:3, :3]
        dev_T = np.linalg.inv(guess) @ new
        self.icp_stats = (self.icp_stats + [(sigma, float(np.linalg.norm(dev_T[:3, 3])), len(source))])[-200:]
        k.adaptive_threshold.update_model_deviation(dev_T)
        k.local_map.update(frame_down, new)
        k.last_delta = np.linalg.inv(k.last_pose) @ new
        k.last_pose = new

    def on_cloud(self, m):
        with self.timed('scan'):
            self.scan(m)

    def scan(self, m):
        self.t_cloud = time.time()
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None and t < self.last_stamp.sec + self.last_stamp.nanosec * 1e-9 - 2.0:
            # a simulation reset puts the rover back at its spawn: start over rather than graft a new run on
            self.get_logger().warning('scan stamps went back (simulation reset); exiting to start a fresh map')
            os._exit(3)
        if self.last_stamp is not None and t <= self.last_stamp.sec + self.last_stamp.nanosec * 1e-9:
            # a bridge with more than one route delivers each scan more than once; ICP would read the
            # repeat as a stop and replay that in its velocity
            self.dup_scans += 1
            return
        self.last_stamp = m.header.stamp
        if self.R0 is None:
            # odometry starts once the IMU has said which way is up (or after 5 s without one)
            self.t_first = self.t_first or time.time()
            if len(self.acc) >= 20:
                self.R0 = level_from(np.mean(self.acc[-20:], axis=0))
                tilt = math.degrees(math.acos(min(1.0, self.R0[2, 2])))
                self.get_logger().info(f'levelled from the IMU: rover tilted {tilt:.1f} deg at start')
            elif time.time() - self.t_first > 5.0:
                self.R0 = np.eye(3)
                self.get_logger().warning('no IMU on mavros/imu/data_raw: elevation assumes the rover starts level')
            else:
                return
        pts = cloud_xyz(m)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r > 1.0) & (r < 60.0)]
        if len(pts) < 200:
            return
        Rg = None
        if self.gyro_prior and self.t_scan is not None:
            t_wait = time.time()
            while self.gyro and self.gyro[-1][0] < t - 0.02 and time.time() - t_wait < 0.2:
                time.sleep(0.005)
            Rg = gyro_rotation([s for s in list(self.gyro) if self.t_scan - 0.1 <= s[0] <= t + 0.1], self.t_scan, t)
            if Rg is not None:
                self.kiss.last_delta[:3, :3] = Rg            # the lidar is not rotated on the body
            else:
                self.gyro_miss += 1
        self.t_scan = t
        self.register(pts, Rg)
        T = self.kiss.last_pose.copy()                      # odom <- lidar
        T[:3, 3] -= T[:3, :3] @ self.lidar_xyz              # odom <- body (lidar is not rotated)
        odom = gtsam.Pose2(T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0]))
        self.scans += 1
        fix = self.fix_at(t)
        if not self.kfs:
            if self.kf_q.empty() and (fix is not None or not self.use_gps):
                self.kf_q.put((t, odom, *self.levelled(T, pts, t), fix))
                self.kf_put += 1
                self.queued_odom, self.queued_t, self.queued_fix = odom, t, fix
            return
        d = self.queued_odom.between(odom)
        qf = getattr(self, 'queued_fix', None)
        # the first few keyframes come on time as well, so a rover at rest still builds a first map;
        # GPS movement makes one too, or a stalled ICP would stop the graph (and its GPS factors) altogether
        if (math.hypot(d.x(), d.y()) >= 1.0 or abs(d.theta()) >= math.radians(10)
                or (fix is not None and qf is not None and math.hypot(fix[1] - qf[1], fix[2] - qf[2]) >= 1.0)
                or (len(self.kfs) + self.kf_q.qsize() < 5 and t - self.queued_t >= 1.0)):
            # the fix is taken here: the worker can lag the scans by longer than the fix buffer holds
            self.kf_q.put((t, odom, *self.levelled(T, pts, t), fix))
            self.kf_put += 1
            self.queued_odom, self.queued_t = odom, t
            if fix is not None:
                self.queued_fix = fix
        snap = self.snap
        if snap is not None:
            z = 0.0
            if self.publish_z:
                zb = float((self.R0 @ T[:3, 3])[2])
                self.zb0 = zb if getattr(self, 'zb0', None) is None else self.zb0   # odometry starts at the lidar
                z = self.init_z + zb - self.zb0
            self.publish_pose(m.header.stamp, snap[0].compose(snap[1].between(odom)), z)
            now = time.monotonic()
            if self.t_pose_pub is not None:
                self.pose_gap = max(self.pose_gap, now - self.t_pose_pub)
            self.t_pose_pub = now
        # Set after any queue insertion, with the number queued so far: once the worker has finished that
        # many keyframes, all map work up to this scan is complete, including when the rover is stationary
        # and no new keyframe is needed.
        if self.up_at(t) is not None:
            self.ready = (t, self.kf_put)

    # ---------------- graph
    def init_graph(self, t, odom, body, zb, f):
        if f is None and self.use_gps:
            return
        if self.use_gps:
            _, e, n = f
            yaw, frac = self.search_heading(body, e, n)
            sig = [self.gps_sigma, self.gps_sigma, math.radians(5) if frac > 0.5 else math.pi]
        else:
            e, n, yaw = self.init_pose
            frac, sig = 0.0, [0.01, 0.01, math.radians(0.1)]
        g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
        x0 = gtsam.Pose2(e, n, yaw)
        g.add(gtsam.PriorFactorPose2(0, x0, gtsam.noiseModel.Diagonal.Sigmas(np.array(sig))))
        v.insert(0, x0)
        self.isam.update(g, v)
        self.est = self.isam.calculateEstimate()
        self.kfs.append({'stamp': t, 'odom': odom, 'pts': body, 'zb': zb, 'used': (e, n), 'fix': (e, n) if f else None})
        self.integrate(body, x0, zb)
        self.get_logger().info(f'initialised at E {e:.1f} N {n:.1f}{"" if self.use_gps else " (GPS-denied, given pose)"}, heading search {math.degrees(yaw):.0f} deg (ENU), structure on map {100 * frac:.0f}%')

    def add_keyframe(self, t, odom, body, zb, d, f):
        k = len(self.kfs)
        g, v = gtsam.NonlinearFactorGraph(), gtsam.Values()
        dist = math.hypot(d.x(), d.y())
        pf = self.kfs[-1].get('fix')
        sig_xy = 0.05 + 0.03 * dist
        guess = self.est.atPose2(k - 1).compose(d)
        if f is not None and pf is not None:
            g_d = math.hypot(f[1] - pf[0], f[2] - pf[1])
            # driving forward on an arc, the body-frame step is the GPS chord turned by half the rotation
            chord = (g_d * math.cos(d.theta() / 2), g_d * math.sin(d.theta() / 2))
            off = math.hypot(d.x() - chord[0], d.y() - chord[1]) if self.gps_course else abs(dist - g_d)
            if off > 0.5 + 0.3 * g_d:
                # ICP stalled or is replaying its constant-velocity guess (it can run on after a stop, or
                # backwards after a turn): keep its gyro-held rotation, let GPS carry the translation
                sig_xy = self.gps_sigma
                if self.gps_course:
                    d = gtsam.Pose2(chord[0], chord[1], d.theta())
                guess = gtsam.Pose2(f[1], f[2], guess.theta())
                self.counts['odom_weak'] += 1
        g.add(gtsam.BetweenFactorPose2(k - 1, k, d, gtsam.noiseModel.Diagonal.Sigmas(
            np.array([sig_xy, sig_xy, math.radians(1.0) + 0.03 * abs(d.theta())]))))
        self.counts['odom'] += 1
        if f is not None:
            # position only: a Pose2 prior with a loose heading still pulls the heading through SE(2)'s log map
            g.add(gtsam.PoseTranslationPrior2D(k, gtsam.Point2(f[1], f[2]), gtsam.noiseModel.Isotropic.Sigma(2, self.gps_sigma)))
            self.counts['gps'] += 1
            course = self.course_heading(k, f, odom) if self.gps_course else None
            if course is not None:
                th, sig = course
                g.add(gtsam.PriorFactorPose2(k, gtsam.Pose2(guess.x(), guess.y(), th), gtsam.noiseModel.Robust.Create(
                    gtsam.noiseModel.mEstimator.Huber.Create(1.345),
                    gtsam.noiseModel.Diagonal.Sigmas(np.array([1e3, 1e3, sig])))))
                self.counts['course'] += 1
                if abs(wrap(guess.theta() - th)) > math.radians(30):
                    guess = gtsam.Pose2(guess.x(), guess.y(), th)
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
        self.kfs.append({'stamp': t, 'odom': odom, 'pts': body, 'zb': zb})
        if f is not None:
            self.kfs[-1]['fix'] = (f[1], f[2])
        moved = max((math.hypot(self.est.atPose2(i).x() - kf.get('used', (0, 0))[0], self.est.atPose2(i).y() - kf.get('used', (0, 0))[1])
                     for i, kf in enumerate(self.kfs[:-1]) if 'used' in kf), default=0.0)
        # a rebuild costs every keyframe again: at most one per rebuild_s, in between integrate incrementally
        if (moved > 1.0 or k - self.last_rebuild >= 25) and time.time() - self.t_rebuild >= self.rebuild_s:
            self.rebuild()
            self.t_rebuild = time.time()
        else:
            self.integrate(body, self.est.atPose2(k), zb)
            self.kfs[-1]['used'] = (self.est.atPose2(k).x(), self.est.atPose2(k).y())

    def course_heading(self, k, f, odom, min_m=1.2, max_turn=math.radians(60), lookback=8):
        """(heading, sigma) for keyframe k from the GPS course since the latest earlier keyframe at least
        min_m back (within lookback), if odometry turned less than max_turn in between; else None.
        On an arc of constant curvature the chord points along the heading halfway round, so the heading
        is the course plus half the turn; sigma grows with the turn for arcs that are not constant."""
        for j in range(len(self.kfs) - 1, max(-1, len(self.kfs) - 1 - lookback), -1):
            pf = self.kfs[j].get('fix')
            if pf is None:
                continue
            de, dn = f[1] - pf[0], f[2] - pf[1]
            g_d = math.hypot(de, dn)
            if g_d < min_m:
                continue
            turn = self.kfs[j]['odom'].between(odom).theta()
            if abs(turn) >= max_turn:
                return None
            return wrap(math.atan2(dn, de) + turn / 2), max(math.radians(3), math.atan2(0.5, g_d)) + 0.25 * abs(turn)
        return None

    # ---------------- map alignment (the semantic layer's localisation factor)
    def usable_prior(self, near, radius=70.0):
        return [b for b in self.prior if b['bldg'] and np.linalg.norm(b['c'] - near) < radius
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

    @staticmethod
    def above_local_ground(body, half=64):
        """Height of each point above the lowest return in its 1 m cell and the 8 around it."""
        ij = np.floor(body[:, :2]).astype(np.int64) + half
        ok = (ij >= 0).all(1) & (ij < 2 * half).all(1)
        g = np.full((2 * half, 2 * half), np.inf)
        np.minimum.at(g, (ij[ok, 1], ij[ok, 0]), body[ok, 2])
        g = ndimage.minimum_filter(g, size=3, mode='constant', cval=np.inf)
        h = body[:, 2].copy()
        h[ok] -= g[ij[ok, 1], ij[ok, 0]]
        return h

    def integrate_elevation(self, body, x, y, th, zb):
        """Lowest return per cell within elevation_range_m; a cell keeps the value from its nearest look
        (rings thin out with range), refreshed by any look not much farther away. Not from a keyframe
        levelled without the accelerometer (zb NaN)."""
        if not math.isfinite(zb):
            return
        rng = np.hypot(body[:, 0], body[:, 1])
        sel = rng < self.elev_range
        if not sel.any():
            return
        c = self.cell(self.to_world(body[sel, :2], x, y, th))
        ok = (c >= 0).all(1) & (c < self.n).all(1)
        flat = c[ok, 1] * self.n + c[ok, 0]
        zmin = np.full(self.n * self.n, np.inf, np.float32)
        rmin = np.full(self.n * self.n, np.inf, np.float32)
        np.minimum.at(zmin, flat, (body[sel, 2] + zb)[ok])
        np.minimum.at(rmin, flat, rng[sel][ok])
        E, Er = self.E.reshape(-1), self.Er.reshape(-1)
        # KISS-ICP's height drifts on open ground; register the keyframe's heights to the map where both
        # saw the ground from close by
        both = np.isfinite(zmin) & np.isfinite(E) & (rmin < 12.0) & (Er < 12.0)
        if both.sum() >= 30:
            zmin += np.float32(np.median(E[both] - zmin[both]))
        upd = np.isfinite(zmin) & (rmin <= Er + 2.0)
        E[upd] = zmin[upd]
        Er[upd] = np.minimum(Er[upd], rmin[upd])

    def integrate(self, body, pose, zb=0.0):
        with self.obj_lock:
            self.integrate_locked(body, pose, zb)

    def integrate_locked(self, body, pose, zb=0.0):
        x, y, th = pose.x(), pose.y(), pose.theta()
        self.integrate_elevation(body, x, y, th, zb)
        if self.use_3d:
            self.obj3d.add(body, x, y, th, self.lidar_xyz[:2])
        z = body[:, 2] if self.ground == 'plane' else self.above_local_ground(body)
        keep = z < 6.0
        body, z = body[keep], z[keep]
        world = self.to_world(body[:, :2], x, y, th)
        occ = z > 0.3
        sensor = self.to_world(self.lidar_xyz[None, :2], x, y, th)[0]
        ends = world.copy()
        vec = ends - sensor
        L = np.linalg.norm(vec, axis=1)
        L = np.where(occ, L - 0.3, L)
        ze = z
        ends = ends[L > 0.3]; vec = vec[L > 0.3]; Lk = L[L > 0.3]; ze = ze[L > 0.3]
        if len(ends) > 2500:
            sel = np.linspace(0, len(ends) - 1, 2500).astype(int)
            ends, vec, Lk, ze = ends[sel], vec[sel], Lk[sel], ze[sel]
        steps = np.arange(0, 60.0, self.res)
        tt = steps[None, :] / np.maximum(np.linalg.norm(vec, axis=1), 1e-6)[:, None]
        # free only where the ray runs low: a ray passing over a car or a barrier below the lidar says
        # nothing about the cells under it
        zs = self.lidar_xyz[2] + (ze[:, None] - self.lidar_xyz[2]) * tt
        mask = (steps[None, :] < Lk[:, None]) & (zs < FREE_BELOW_M)
        free_xy = sensor + (vec[:, None, :] * tt[..., None])[mask]
        Lf, Hf, n = self.L.reshape(-1), self.Hz.reshape(-1), self.n
        fc = self.cell(free_xy)
        fc = fc[(fc >= 0).all(1) & (fc < n).all(1)]
        if len(fc):
            hit = np.zeros(n * n, bool)              # each cell once per scan, however many rays cross it
            hit[fc[:, 1] * n + fc[:, 0]] = True
            Lf[hit] += L_FREE
        oc = self.cell(world[occ])
        ok = (oc >= 0).all(1) & (oc < n).all(1)
        oc, oz = oc[ok], z[occ][ok]
        if len(oc):
            flat = oc[:, 1] * n + oc[:, 0]
            hit = np.zeros(n * n, bool)
            hit[flat] = True
            Lf[hit] += L_OCC
            np.maximum.at(Hf, flat, oz)
        np.clip(self.L, L_MIN, L_MAX, out=self.L)

    def rebuild(self):
        # one hold of the lock: find_objects must not read a half-rebuilt map (the ground map is safe, it is
        # published from the copy taken after the keyframe)
        with self.timed('rebuild'), self.obj_lock:
            self.L[:] = 0; self.Hz[:] = 0; self.E[:] = np.nan; self.Er[:] = np.inf
            self.obj3d.reset()
            for i, kf in enumerate(self.kfs):
                p = self.est.atPose2(i)
                self.integrate_locked(kf['pts'], p, kf['zb'])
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
        cx, cy = self.o[0] + (gx + 0.5) * self.res, self.o[1] + (gy + 0.5) * self.res
        c, s = math.cos(-b['yaw']), math.sin(-b['yaw'])
        dx, dy = cx - c0[0], cy - c0[1]
        lx, ly = dx * c - dy * s, dx * s + dy * c
        outside = np.maximum(np.abs(lx) - hx, np.abs(ly) - hy)
        m = (outside > lo_d) & (outside < hi_d)
        return gy[m], gx[m]

    def buildings_state(self, occ, known, here):
        out = {}
        for b in self.prior:
            if not b['bldg'] or np.linalg.norm(b['c'] - here) > 70:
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
        low = None
        cap = np.full(occ.shape, np.inf, np.float32)     # heights above this are a known crown's
        if self.use_3d:
            try:
                low = self.obj3d.low_cells(self.n, self.o, self.res)
            except Exception as e:
                self.get_logger().error(f'objects3d: {e!r}')
        for b in self.prior:
            if not b['bldg']:
                # a known tree, shrub or car: its footprint and a little slack are explained already
                if low is not None and float(b['size'][2]) < 0.5:
                    continue                             # flat (a pool): whatever stands on it is new
                band = self.band_cells(b, lo_d=-1e9, hi_d=0.8)
                if band is None:
                    continue
                if low is not None and b.get('category') == 'tree':
                    # a crown explains its trunk and what is up in it, not a car parked under it
                    cap[band] = 2.2
                    cx, cy = self.o[0] + (band[1] + 0.5) * self.res, self.o[1] + (band[0] + 0.5) * self.res
                    under = low[band] & (np.hypot(cx - b['c'][0], cy - b['c'][1]) > 1.2)
                    band = (band[0][~under], band[1][~under])
                mask[band] = False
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
        feats = {}
        if self.use_3d:
            try:
                feats = self.obj3d.describe(lab, self.o, self.res, cap)
            except Exception as e:                       # the footprint rules still label the objects
                self.get_logger().error(f'objects3d: {e!r}')
        objs = []
        for i in range(1, n + 1):
            ys, xs = np.nonzero(lab == i)
            if len(xs) < 4:
                continue
            pts = np.c_[self.o[0] + (xs + 0.5) * self.res, self.o[1] + (ys + 0.5) * self.res]
            c = pts.mean(0)
            ev, evec = np.linalg.eigh(np.cov((pts - c).T) + 1e-6 * np.eye(2))
            ax = evec[:, 1]
            proj = (pts - c) @ evec
            L_, W_ = float(np.ptp(proj[:, 1]) + self.res), float(np.ptp(proj[:, 0]) + self.res)
            h = float(self.Hz[ys, xs].max())
            if L_ > 25:
                continue
            p_ex = float(np.mean(1 / (1 + np.exp(-self.L[ys, xs]))))
            o = {'center': [round(float(c[0]), 2), round(float(c[1]), 2)], 'length': round(L_, 2), 'width': round(W_, 2),
                 'height': round(h, 2), 'yaw': round(math.atan2(ax[1], ax[0]), 3), 'cells': int(len(xs)),
                 'p_exists': round(p_ex, 3), 'category': self.classify_object(L_, W_, h)}
            f = feats.get(i)
            if f:
                o.update(category_2d=o['category'], height=f['top'], top=f['top'], bands=f['bands'], looks=f['looks'],
                         trunk=f['trunk'], category=o3.classify(L_, W_, f['top'], f['bands'], f['trunk']))
                if o['category'] == 'tree' and f['trunk']:
                    o['center'] = [f['trunk']['e'], f['trunk']['n']]      # the trunk, not the crown's footprint
            objs.append(o)
        prev = list(self.objects)
        for o in objs:
            m = min(prev, key=lambda q: math.dist(q['center'], o['center']), default=None)
            if m is not None and math.dist(m['center'], o['center']) < 2.5:
                o['id'], o['first_seen'] = m['id'], m['first_seen']
                prev.remove(m)
            else:
                o['id'], o['first_seen'] = f'obj_{self.next_id}', round(time.time() - self.t0, 1)
                self.next_id += 1
        if feats:
            self.promoter.update(objs)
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
            out.append({'center': [round(float(self.o[0] + (xs.mean() + 0.5) * self.res), 2), round(float(self.o[1] + (ys.mean() + 0.5) * self.res), 2)],
                        'cells': int(len(xs))})
        self.frontiers = sorted(out, key=lambda f: -f['cells'])[:60]

    # ---------------- outputs
    def publish_pose(self, stamp, p, z=0.0):
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = stamp, 'map'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p.x(), p.y(), z
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p.theta() / 2), math.cos(p.theta() / 2)
        self.pose_pub.publish(m)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = m.header, self.base_frame
        tf.transform.translation.x, tf.transform.translation.y = p.x(), p.y()
        tf.transform.rotation = m.pose.orientation
        self.tfb.sendTransform(tf)

    def publish_ground(self):
        """Occupancy, elevation and the local costmap, stamped with how far the map work has got: the newest
        levelled scan once every keyframe queued up to it is in the copy, else the last keyframe integrated."""
        snap, ready = self.map_snap, self.ready
        if snap is None or snap['L'] is None:
            return
        watermark = ready[0] if ready is not None and snap['done'] >= ready[1] else snap['t']
        if watermark is not None:
            self.map_t = max(watermark, self.map_t if self.map_t is not None else watermark)
        if self.map_t is None:
            return  # do not publish occupancy/elevation as current without usable ground data
        stamp = Time(nanoseconds=round(self.map_t * 1e9)).to_msg()
        L = snap['L']
        self.grid_pub.publish(so.grid_msg(so.occupancy_values(L), self.res, self.o[0], self.o[1], stamp))
        em = Image()
        em.header.stamp, em.header.frame_id = stamp, 'map'
        em.height = em.width = self.n
        em.encoding, em.step = '32FC1', self.n * 4
        em.data = snap['E'].astype(np.float32).tobytes()
        self.elev_pub.publish(em)
        lc, lx, ly = so.local_costmap(L, self.res, self.o, np.array(snap['pose'][:2]))
        self.local_pub.publish(so.grid_msg(lc, self.res, lx, ly, stamp))

    def publish_scene(self, cloud=False):
        with self.scene_lock:
            self.publish_scene_locked(cloud)

    def publish_scene_locked(self, cloud):
        snap = self.map_snap
        if snap is None or snap['L'] is None or self.map_t is None:
            return
        L = snap['L']
        occ, free = L > 0.85, L < -0.85
        known = occ | free
        here = np.array(snap['pose'][:2])
        cur = gtsam.Pose2(*snap['pose'])
        with self.timed('buildings'):
            self.bstate = self.buildings_state(occ, known, here)
        with self.timed('frontiers'):
            self.find_frontiers(free, ~known)
        with self.timed('objects'), self.obj_lock:   # holds the worker off the object cloud while it reads it
            self.find_objects(self.L > 0.85)
        stamp = Time(nanoseconds=round(self.map_t * 1e9)).to_msg()
        self.marker_pub.publish(so.markers(self.prior, self.bstate, self.objects, self.frontiers, stamp))
        poses = self.kf_poses()
        self.path_pub.publish(so.path_msg(poses, stamp))
        self.n_maps += 1
        if self.n_maps % 5 == 1 or cloud:
            with self.timed('cloud'):
                self.cloud_pub.publish(so.cloud_msg(so.world_cloud(self.kfs[:len(poses)], poses), stamp))
        doc = {'pose': {'e': round(cur.x(), 2), 'n': round(cur.y(), 2), 'yaw_enu_deg': round(math.degrees(cur.theta()), 1)},
               'keyframes': len(self.kfs), 'factors': self.counts, 'align': self.align_last,
               'known_m2': round(float(known.sum()) * self.res ** 2, 1), 'buildings': self.bstate,
               'objects': self.objects, 'frontiers': self.frontiers,
               'imu_age_s': round(time.time() - self.t_imu, 1) if self.t_imu else None,
               'unlevelled_keyframes': self.unlevelled}
        self.obj_pub.publish(String(data=json.dumps(doc)))
        self.status_pub.publish(String(data=json.dumps({k: doc[k] for k in ('pose', 'keyframes', 'factors', 'align', 'known_m2',
                                                                            'imu_age_s', 'unlevelled_keyframes')})))
        if self.t_imu and time.time() - self.t_imu > 2.0 and int(time.time() - self.t0) % 10 < 2:
            self.get_logger().error(f'no IMU for {time.time() - self.t_imu:.0f} s: keyframes are levelled by lidar '
                                    f'odometry and kept out of the elevation map ({self.unlevelled} so far)')
        if time.time() - self.t_log >= 10.0:
            self.t_log = time.time()
            states = {}
            for v in self.bstate.values():
                states[v['state']] = states.get(v['state'], 0) + 1
            self.get_logger().info(f"scans {self.scans} kf {len(self.kfs)} queued {self.kf_put - self.kf_done} factors {self.counts} known {doc['known_m2']} m2 buildings {states} "
                                   f"objects {len(self.objects)} frontiers {len(self.frontiers)} align {self.align_last}"
                                   + (f" icp-gyro yaw p50/max {np.median(self.gyro_dev):.2f}/{max(self.gyro_dev):.2f} deg, "
                                      f"gyro kept {np.mean(np.radians(self.gyro_dev) > self.icp_rot_gate):.0%}"
                                      if self.gyro_dev else '')
                                   + f" gyro missing for {self.gyro_miss} scans"
                                   + (f", {self.unlevelled} keyframes unlevelled (no accelerometer)" if self.unlevelled else '')
                                   + (f", {self.dup_scans} repeated scans dropped" if self.dup_scans else '')
                                   + (" icp sigma/correction/points p50 %.3f m / %.3f m / %d" %
                                      tuple(np.median(np.array(self.icp_stats), axis=0)) if self.icp_stats else '')
                                   + '; ' + self.cost_report())


def main():
    rclpy.init()
    n = Mapper()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
