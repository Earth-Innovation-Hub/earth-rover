#!/usr/bin/env python3
"""Earth rover HUD debug image: what navigation, SLAM and semantic SLAM are deciding, drawn over the cameras.

Publishes <ns>/hud/debug_image (bgr8, about 3 Hz) for rqt_image_view. Panels:
  main    wide (left) camera with: KLT tracks and ORB corners (SLAM front end), the narrow lens footprint
          (semantic fovea), map-prior buildings as 3D boxes coloured by lidar confirmation, lidar points by
          class, the path corridor to the carrot (green clear / red blocked), and the carrot itself
  right   narrow (right) camera, and a north-up mini-map: buildings, lidar classes, trail, orbit, FOV wedges
  text    NAV / SLAM / SEMANTIC decisions with the numbers behind them

Pose is the rover's own estimate (PX4 local position + attitude), not simulator truth. The SLAM back end
is shown only if something publishes <ns>/slam/pose (geometry_msgs/PoseStamped); otherwise the front-end
health is a preview of what ORB-SLAM3 would see, not ORB-SLAM3 itself.

Parameters: ns (the twin's callsign namespace), world (gz world SDF for the map prior), rate_hz (3.0).
Sensor geometry matches twin/earth_rover.model.sdf (body = base_link, FLU, origin on the ground)."""
import json, math, time, xml.etree.ElementTree as ET
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from px4_msgs.msg import VehicleOdometry, VehicleStatus, TrajectorySetpoint

W, H = 1024, 768
CAM_L = np.array([0.15, 0.14, 1.575])     # body FLU, metres
CAM_R = np.array([0.15, -0.14, 1.575])
LIDAR = np.array([0.15, 0.0, 1.65])
F_L = 512 / math.tan(1.0716 / 2)           # 862.3 px
F_R = 512 / math.tan(0.637 / 2)            # 1552.8 px
CX, CY = 512.0, 384.0
NAV_STATES = {0: 'MANUAL', 1: 'ALTCTL', 2: 'POSCTL', 3: 'AUTO_MISSION', 4: 'AUTO_LOITER', 5: 'AUTO_RTL',
              14: 'OFFBOARD', 17: 'AUTO_TAKEOFF', 18: 'AUTO_LAND'}
GREEN, YELLOW, RED, CYAN, WHITE, GREY, ORANGE, MAGENTA = (
    (80, 220, 80), (0, 220, 255), (60, 60, 255), (255, 220, 0), (255, 255, 255), (150, 150, 150), (0, 150, 255), (255, 80, 255))


def quat_to_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def load_prior_json(path):
    try:
        doc = json.load(open(path))
    except (OSError, ValueError):
        return []
    return [{'name': o['id'], 'c': np.array(o['center'], float), 'yaw': float(o['yaw']), 's': np.array(o['size'], float)}
            for o in doc.get('objects', []) if o.get('category') == 'building']


def load_buildings(path):
    out = []
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return out
    for m in root.iter('model'):
        name = m.get('name', '')
        if not name.startswith('prop_building'):
            continue
        pose = [float(v) for v in m.findtext('pose', '0 0 0 0 0 0').split()]
        size = m.find('.//visual/geometry/box/size')
        if size is None:
            continue
        sx, sy, sz = (float(v) for v in size.text.split())
        out.append({'name': name.replace('prop_', ''), 'c': np.array(pose[:3]), 'yaw': pose[5], 's': np.array([sx, sy, sz])})
    return out


class Hud(Node):
    def __init__(self):
        super().__init__('rover_hud')
        self.ns = self.declare_parameter('ns', '/rover').value.rstrip('/')
        world = self.declare_parameter('world', '').value
        prior = self.declare_parameter('prior', '').value
        rate = float(self.declare_parameter('rate_hz', 3.0).value)
        self.buildings = load_prior_json(prior) if prior else load_buildings(world)
        self.get_logger().info(f'{len(self.buildings)} map-prior buildings from {prior or world}')
        self.mapdoc, self.grid = None, None
        q = qos_profile_sensor_data
        ns = self.ns
        self.img_l = self.img_r = self.cloud = None
        self.lpos = self.att = self.status = self.setpoint = self.slam = None
        self.cmd, self.event, self.event_t = None, '', 0.0
        self.create_subscription(Image, f'{ns}/stereo/left/image_raw', lambda m: setattr(self, 'img_l', m), q)
        self.create_subscription(Image, f'{ns}/stereo/right/image_raw', lambda m: setattr(self, 'img_r', m), q)
        self.create_subscription(PointCloud2, f'{ns}/velodyne_points', lambda m: setattr(self, 'cloud', m), q)
        self.odom_buf = deque(maxlen=1500)
        self.corr, self.align = np.zeros(3), {}            # map-alignment correction (dyaw rad ENU, dE, dN)
        self.create_subscription(VehicleOdometry, f'{ns}/fmu/out/vehicle_odometry', self.on_odom, q)
        self.create_subscription(VehicleStatus, f'{ns}/fmu/out/vehicle_status_v1', lambda m: setattr(self, 'status', m), q)
        self.create_subscription(TrajectorySetpoint, f'{ns}/fmu/in/trajectory_setpoint', self.on_sp, q)
        self.create_subscription(PoseStamped, f'{ns}/slam/pose', lambda m: setattr(self, 'slam', (time.time(), m)), 10)
        self.create_subscription(String, f'{ns}/mission_supervisor/command', self.on_cmd, 10)
        self.create_subscription(String, f'{ns}/mission_supervisor/event', self.on_event, 10)
        self.create_subscription(String, f'{ns}/map/objects', self.on_mapdoc, 1)
        self.create_subscription(OccupancyGrid, f'{ns}/map/occupancy', self.on_grid, 1)
        self.pub = self.create_publisher(Image, f'{ns}/hud/debug_image', 2)
        self.orb = cv2.ORB_create(1500, 1.2, 8, 31, 0, 2, cv2.ORB_HARRIS_SCORE, 31, 20)
        self.prev_gray, self.pts, self.tracks = None, None, []
        self.kf_pts, self.kf_n, self.kf_count, self.kf_flash = None, 0, 0, 0
        self.last_stamp, self.trail = None, deque(maxlen=900)
        self.sp_t = 0.0
        self.create_timer(1.0 / rate, self.tick)

    # ---------- inputs
    def on_odom(self, m):
        if not np.all(np.isfinite(m.position)) or not np.all(np.isfinite(m.q)):
            return
        self.lpos = m
        self.odom_buf.append((m.timestamp_sample * 1e-6, np.array(m.position, float), [float(v) for v in m.q]))

    def on_mapdoc(self, m):
        try:
            self.mapdoc = (time.time(), json.loads(m.data))
        except ValueError:
            pass

    def on_grid(self, m):
        a = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        self.grid = (a, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

    def on_sp(self, m):
        if not math.isnan(m.position[0]):
            self.setpoint, self.sp_t = (float(m.position[0]), float(m.position[1])), time.time()

    def on_cmd(self, m):
        try:
            self.cmd = json.loads(m.data)
        except ValueError:
            pass

    def on_event(self, m):
        self.event, self.event_t = m.data, time.time()

    # ---------- geometry (world ENU <-> body <-> cameras)
    def pose(self, t=None):
        """EKF pose at sim time t (s): PX4 SITL stamps in simulator time, as the gz sensors do.
        Position is interpolated; attitude is the nearest sample (250 Hz)."""
        if not self.odom_buf:
            return None
        bt = np.array([x[0] for x in self.odom_buf])
        if t is None or t < bt[0] - 0.2 or t > bt[-1] + 0.5:
            self.pose_dt = None if t is None else float(t - bt[-1])
            _, p, q = self.odom_buf[-1]
        else:
            self.pose_dt = 0.0
            P = np.array([x[1] for x in self.odom_buf])
            p = np.array([np.interp(t, bt, P[:, i]) for i in range(3)])
            q = self.odom_buf[int(np.argmin(np.abs(bt - t)))][2]
        return p, quat_to_R(*q)                              # body FRD -> NED

    @staticmethod
    def corrected(pose, corr):
        """Apply a map-alignment correction: rotate the world about the rover by dyaw (ENU, CCW) and shift."""
        p, R = pose
        a = -corr[0]                                         # ENU CCW = NED rotation about down by -dyaw
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        return p + np.array([corr[2], corr[1], 0.0]), Rz @ R

    def map_score(self, en, bl):
        hit = np.zeros(len(en), bool)
        for b in bl:
            d = en - b['c'][:2]
            c, s = math.cos(-b['yaw']), math.sin(-b['yaw'])
            lx, ly = d[:, 0] * c - d[:, 1] * s, d[:, 0] * s + d[:, 1] * c
            hit |= (np.abs(lx) < b['s'][0] / 2 + 0.3) & (np.abs(ly) < b['s'][1] / 2 + 0.3)
        return int(hit.sum())

    def map_align(self, body_pts, pose):
        """Search heading (+-15 deg) then position (+-1 m) so that lidar structure lands on map-prior footprints.
        Result is smoothed over scans; it is the measurement a map/object alignment factor would add."""
        p, _ = pose
        rover = np.array([p[1], p[0]])
        enu = self.body_to_world(body_pts, pose)
        en = enu[(enu[:, 2] > 0.4) & (enu[:, 2] < 6.0), :2]
        if len(en) > 1500:
            en = en[np.linspace(0, len(en) - 1, 1500).astype(int)]
        bl = [b for b in self.buildings if np.linalg.norm(b['c'][:2] - rover) < 70]
        if len(en) < 50 or not bl:
            self.align = {'ok': False, 'why': 'too little structure'}
            return
        rel = en - rover

        def moved(dyaw, de=0.0, dn=0.0):
            c, s = math.cos(dyaw), math.sin(dyaw)
            return np.c_[rel[:, 0] * c - rel[:, 1] * s, rel[:, 0] * s + rel[:, 1] * c] + rover + [de, dn]

        raw = self.map_score(en, bl)
        best = max((self.map_score(moved(math.radians(d)), bl), math.radians(d)) for d in np.arange(-15, 15.5, 1.0))
        dy = best[1]
        fine = max((self.map_score(moved(dy + math.radians(d)), bl), dy + math.radians(d)) for d in (-0.5, -0.25, 0, 0.25, 0.5))
        dy = fine[1]
        shift = max((self.map_score(moved(dy, de, dn), bl), de, dn) for de in (-1, -0.5, 0, 0.5, 1) for dn in (-1, -0.5, 0, 0.5, 1))
        n_best = shift[0]
        ok = n_best >= 0.4 * len(en) and n_best > raw
        if ok:
            new = np.array([dy, shift[1], shift[2]])
            self.corr = new if not self.align.get('ok') else 0.6 * self.corr + 0.4 * new
        self.align = {'ok': ok, 'raw': raw / len(en), 'best': n_best / len(en), 'n': len(en)}

    def world_to_body(self, enu, pose):
        p, R = pose
        ned = np.c_[enu[:, 1], enu[:, 0], -enu[:, 2]]
        frd = (ned - p) @ R
        return frd * np.array([1, -1, -1])

    def body_to_world(self, flu, pose):
        p, R = pose
        ned = (flu * np.array([1, -1, -1])) @ R.T + p
        return np.c_[ned[:, 1], ned[:, 0], -ned[:, 2]]

    @staticmethod
    def body_to_px(flu, cam, f):
        c = flu - cam
        o = np.c_[-c[:, 1], -c[:, 2], c[:, 0]]
        z = o[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            uv = np.c_[f * o[:, 0] / z + CX, f * o[:, 1] / z + CY]
        return uv, z

    def project_world(self, enu, pose, cam=CAM_L, f=F_L):
        return self.body_to_px(self.world_to_body(np.atleast_2d(enu), pose), cam, f)

    def draw_segment(self, img, a, b, pose, color, th=1):
        """World segment a-b clipped at the near plane, drawn on the wide image."""
        fa, fb = self.world_to_body(np.array([a, b]), pose) - CAM_L
        za, zb = fa[0], fb[0]
        near = 0.3
        if za < near and zb < near:
            return
        if za < near:
            fa = fa + (fb - fa) * (near - za) / (zb - za)
        elif zb < near:
            fb = fb + (fa - fb) * (near - zb) / (za - zb)
        uv, _ = self.body_to_px(np.array([fa, fb]) + CAM_L, CAM_L, F_L)
        if np.all(np.isfinite(uv)) and np.abs(uv).max() < 1e5:
            cv2.line(img, tuple(int(v) for v in uv[0]), tuple(int(v) for v in uv[1]), color, th, cv2.LINE_AA)

    # ---------- sensors
    @staticmethod
    def to_gray(m):
        if m is None:
            return None
        a = np.frombuffer(bytes(m.data), np.uint8)
        if m.encoding in ('mono8', '8UC1'):
            return a.reshape(m.height, m.step)[:, :m.width]
        if m.encoding in ('rgb8', 'bgr8'):
            return cv2.cvtColor(a.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3), cv2.COLOR_BGR2GRAY)
        return None

    def lidar_points(self):
        m = self.cloud
        if m is None:
            return None
        f = {x.name: x.offset for x in m.fields}
        if not all(k in f for k in 'xyz'):
            return None
        dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [f['x'], f['y'], f['z']], 'itemsize': m.point_step})
        a = np.frombuffer(bytes(m.data), dt, count=m.width * m.height)
        p = np.c_[a['x'], a['y'], a['z']].astype(np.float64)
        p = p[np.isfinite(p).all(1)]
        r = np.linalg.norm(p, axis=1)
        p = p[(r > 0.5) & (r < 60)]
        return p + LIDAR

    def classify(self, enu):
        """ground / building:<i> / unmapped for lidar points in the world frame."""
        cls = np.full(len(enu), -2, int)                     # -2 unmapped, -1 ground, i building
        cls[enu[:, 2] < 0.25] = -1
        for i, b in enumerate(self.buildings):
            d = enu[:, :2] - b['c'][:2]
            c, s = math.cos(-b['yaw']), math.sin(-b['yaw'])
            lx, ly = d[:, 0] * c - d[:, 1] * s, d[:, 0] * s + d[:, 1] * c
            inside = (np.abs(lx) < b['s'][0] / 2 + 0.6) & (np.abs(ly) < b['s'][1] / 2 + 0.6) & (enu[:, 2] >= 0.25)
            cls[inside] = i
        return cls

    # ---------- SLAM front end preview
    def front_end(self, gray, img):
        small = cv2.resize(gray, (W // 2, H // 2), interpolation=cv2.INTER_AREA)
        kp = self.orb.detect(gray, None)
        for k in kp[::2]:
            cv2.circle(img, (int(k.pt[0]), int(k.pt[1])), 2, CYAN, 1, cv2.LINE_AA)
        n_track, parallax, kf = 0, 0.0, False
        if self.prev_gray is not None and self.pts is not None and len(self.pts):
            nxt, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, small, self.pts, None, winSize=(21, 21), maxLevel=3)
            back, st2, _ = cv2.calcOpticalFlowPyrLK(small, self.prev_gray, nxt, None, winSize=(21, 21), maxLevel=3)
            ok = (st[:, 0] == 1) & (st2[:, 0] == 1) & (np.linalg.norm(back - self.pts, axis=2)[:, 0] < 1.0)
            new_tracks = []
            for keep, t, p in zip(ok, self.tracks, nxt[:, 0]):
                if keep:
                    t.append((float(p[0]) * 2, float(p[1]) * 2))
                    new_tracks.append(t[-12:])
            self.tracks, self.pts = new_tracks, nxt[ok]
            n_track = len(self.tracks)
            if self.kf_pts is not None and n_track:
                # parallax since the last keyframe, over tracks that survived since then
                d = [math.hypot(t[-1][0] - t[0][0], t[-1][1] - t[0][1]) for t in self.tracks if len(t) > 1]
                parallax = float(np.median(d)) if d else 0.0
            ratio = n_track / max(self.kf_n, 1)
            if self.kf_pts is None or ratio < 0.7 or parallax > 40:
                kf = True
        else:
            kf = True
        if self.pts is None or len(self.pts) < 250:
            mask = np.full(small.shape, 255, np.uint8)
            for t in self.tracks:
                cv2.circle(mask, (int(t[-1][0] / 2), int(t[-1][1] / 2)), 8, 0, -1)
            add = cv2.goodFeaturesToTrack(small, 400 - len(self.tracks), 0.01, 8, mask=mask)
            if add is not None:
                self.pts = add.astype(np.float32) if self.pts is None or not len(self.pts) else np.vstack([self.pts, add.astype(np.float32)])
                self.tracks += [[(float(p[0][0]) * 2, float(p[0][1]) * 2)] for p in add]
        if kf:
            self.kf_pts, self.kf_n, self.kf_count, self.kf_flash = True, max(len(self.tracks), 1), self.kf_count + 1, 2
            self.tracks = [[t[-1]] for t in self.tracks]
        self.prev_gray = small
        for t in self.tracks:
            if len(t) > 1:
                L = math.hypot(t[-1][0] - t[0][0], t[-1][1] - t[0][1])
                col = (0, int(min(255, 80 + 6 * L)), int(max(0, 255 - 6 * L)))
                cv2.polylines(img, [np.array(t, np.int32)], False, col, 1, cv2.LINE_AA)
                cv2.circle(img, (int(t[-1][0]), int(t[-1][1])), 2, col, -1)
        health = 'LOST' if n_track < 30 and self.kf_count > 1 else 'WEAK' if n_track < 80 and self.kf_count > 1 else 'OK'
        return {'orb': len(kp), 'tracks': n_track, 'parallax': parallax, 'kf': kf, 'health': health}

    # ---------- the frame
    def tick(self):
        m = self.img_l
        if m is None:
            return
        stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        gray = self.to_gray(m)
        if gray is None or gray.shape != (H, W):
            return
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        pose = self.pose(stamp[0] + stamp[1] * 1e-9)          # EKF, at the image time
        fe = self.front_end(gray, img)
        nav, sem, pose_map = {}, {}, None
        if pose is not None:
            p, R = pose
            self.trail.append((p[1], p[0]))
            cloud_pose, body = None, self.lidar_points()
            if body is not None and len(body):
                cs = self.cloud.header.stamp
                cloud_pose = self.pose(cs.sec + cs.nanosec * 1e-9) or pose
                self.map_align(body, cloud_pose)
            pose_map = self.corrected(pose, self.corr)
            sem = self.semantics(img, pose_map, body, None if cloud_pose is None else self.corrected(cloud_pose, self.corr), cloud_pose)
            nav = self.navigation(img, pose, sem)
            self.fovea(img)
        canvas = np.zeros((H, W + 384, 3), np.uint8)
        canvas[:, :W] = img
        self.side_panels(canvas, pose_map, sem, nav)
        self.text(canvas, fe, nav, sem, pose, pose_map)
        out = Image()
        out.header.stamp, out.header.frame_id = m.header.stamp, 'hud'
        out.height, out.width, out.encoding, out.step = canvas.shape[0], canvas.shape[1], 'bgr8', canvas.shape[1] * 3
        out.data = canvas.tobytes()
        self.pub.publish(out)

    def fovea(self, img):
        """Narrow (right) lens footprint in the wide image, at 15 m and 40 m."""
        for depth, style in ((15.0, 1), (40.0, 2)):
            corners = []
            for u, v in ((0, 0), (W, 0), (W, H), (0, H)):
                ray = np.array([(u - CX) / F_R, (v - CY) / F_R, 1.0]) * depth   # right optical
                flu = np.array([ray[2], -ray[0], -ray[1]]) + CAM_R
                uv, z = self.body_to_px(flu[None], CAM_L, F_L)
                corners.append(uv[0])
            pts = np.array(corners, np.int32)
            cv2.polylines(img, [pts], True, MAGENTA, style, cv2.LINE_AA)
        cv2.putText(img, 'narrow lens (fovea)', tuple(int(v) for v in pts[0] + [4, 16]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, MAGENTA, 1, cv2.LINE_AA)

    def semantics(self, img, pose, pts, cloud_pose_map, cloud_pose_ekf):
        """pose / cloud_pose_map: map-aligned; cloud_pose_ekf: the EKF's own, for the navigation corridor."""
        sem = {'lidar': 0, 'hits': {}, 'unmapped_cells': [], 'in_view': [], 'cls': None, 'enu': None, 'enu_ekf': None}
        if pts is not None and len(pts) and cloud_pose_map is not None:
            pts = pts[::2]
            enu = self.body_to_world(pts, cloud_pose_map)
            cls = self.classify(enu)
            sem.update(lidar=len(pts), cls=cls, enu=enu, enu_ekf=self.body_to_world(pts, cloud_pose_ekf))
            for i in cls[cls >= 0]:
                sem['hits'][int(i)] = sem['hits'].get(int(i), 0) + 1
            un = enu[(cls == -2) & (enu[:, 2] < 3.0)]
            if len(un):
                cells, counts = np.unique(np.floor(un[:, :2]).astype(int), axis=0, return_counts=True)
                sem['unmapped_cells'] = [c + 0.5 for c, n in zip(cells, counts) if n >= 3]
            uv, z = self.body_to_px(pts, CAM_L, F_L)
            vis = (z > 0.5) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
            for (u, v), c, zz in zip(uv[vis][::2], cls[vis][::2], z[vis][::2]):
                col = GREY if c == -1 else GREEN if c >= 0 else RED
                cv2.circle(img, (int(u), int(v)), 1 if c == -1 else 2, col, -1)
        # map-prior buildings: box wireframes, coloured by whether the lidar confirms them
        p, _ = pose
        here = np.array([p[1], p[0]])
        for i, b in enumerate(self.buildings):
            dist = np.linalg.norm(b['c'][:2] - here) - b['s'][:2].max() / 2
            if dist > 60:
                continue
            c, s = math.cos(b['yaw']), math.sin(b['yaw'])
            hx, hy, hz = b['s'] / 2
            base = b['c'] - np.array([0, 0, hz])
            corners = [base + np.array([c * dx - s * dy, s * dx + c * dy, z]) for z in (0, 2 * hz) for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
            uv, z = self.project_world(np.array(corners), pose)
            in_front = (z > 0.3) & (uv[:, 0] > -200) & (uv[:, 0] < W + 200)
            if not in_front.any():
                continue
            hits = sem['hits'].get(i, 0)
            state = 'confirmed' if hits >= 20 else 'prior only' if dist > 45 else 'unconfirmed'
            col = GREEN if state == 'confirmed' else YELLOW if state == 'unconfirmed' else GREY
            mst = self.map_building(b['name'])
            if mst.get('state') == 'missing':
                state, col = 'MISSING (mapper)', MAGENTA
            elif mst.get('state') == 'shifted':
                state, col = f"SHIFTED E{mst['shift_e']:+.1f} N{mst['shift_n']:+.1f} (mapper)", ORANGE
            sem['in_view'].append((dist, b['name'], state, hits, i))
            for a, bb in ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)):
                self.draw_segment(img, corners[a], corners[bb], pose, col, 1)
            top = uv[in_front]
            lab = top[np.argmin(top[:, 1])]
            if 0 <= lab[0] < W - 150 and 20 <= lab[1] < H:
                cv2.putText(img, f"{b['name']} {state} {dist:.0f}m", (int(lab[0]), int(lab[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1, cv2.LINE_AA)
        sem['in_view'].sort()
        self.draw_map_objects(img, pose)
        for cell in sem['unmapped_cells']:
            uv, z = self.project_world(np.array([[cell[0], cell[1], 0.5]]), pose)
            if z[0] > 0.5 and 0 <= uv[0, 0] < W and 0 <= uv[0, 1] < H:
                cv2.drawMarker(img, tuple(int(v) for v in uv[0]), RED, cv2.MARKER_TILTED_CROSS, 14, 2)
        return sem

    def map_doc(self):
        return self.mapdoc[1] if self.mapdoc and time.time() - self.mapdoc[0] < 10 else {}

    def map_building(self, name):
        return self.map_doc().get('buildings', {}).get(name, {})

    def draw_map_objects(self, img, pose):
        """The mapper's new objects (not in the prior) as labelled 3D boxes."""
        cols = {'car': (0, 140, 255), 'tree': (60, 200, 60), 'container': (0, 90, 220), 'barrier': (255, 255, 0), 'unknown': RED}
        for o in self.map_doc().get('objects', []):
            c, L, wd, h, yaw = np.array(o['center']), o['length'], o['width'], max(o['height'], 0.3), o['yaw']
            ca, sa = math.cos(yaw), math.sin(yaw)
            corners = [[c[0] + ca * dx - sa * dy, c[1] + sa * dx + ca * dy, z]
                       for z in (0.0, h) for dx, dy in ((L / 2, wd / 2), (-L / 2, wd / 2), (-L / 2, -wd / 2), (L / 2, -wd / 2))]
            uv, z = self.project_world(np.array(corners), pose)
            if not ((z > 0.5) & (uv[:, 0] > -100) & (uv[:, 0] < W + 100)).any():
                continue
            col = cols.get(o['category'], RED)
            for a, b in ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)):
                self.draw_segment(img, corners[a], corners[b], pose, col, 2)
            top = uv[z > 0.5]
            lab = top[np.argmin(top[:, 1])]
            if 0 <= lab[0] < W - 120 and 30 <= lab[1] < H:
                cv2.putText(img, f"NEW {o['category']} p{o['p_exists']:.2f} {o['id']}", (int(lab[0]), int(lab[1]) - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

    def navigation(self, img, pose, sem):
        p, R = pose
        nav = {'carrot': None}
        st = self.status
        nav['mode'] = NAV_STATES.get(st.nav_state, str(st.nav_state)) if st else '?'
        nav['armed'] = (st.arming_state == 2) if st else False
        v = self.lpos.velocity
        nav['speed'] = math.hypot(v[0], v[1]) if np.all(np.isfinite(v[:2])) else 0.0
        if self.setpoint and time.time() - self.sp_t < 3.0:
            n, e = self.setpoint
            nav['carrot'] = (n, e)
            d = np.array([n - p[0], e - p[1]])
            nav['dist'] = float(np.linalg.norm(d))
            yaw = math.atan2(R[1, 0], R[0, 0])
            nav['hdg_err'] = math.degrees((math.atan2(d[1], d[0]) - yaw + math.pi) % (2 * math.pi) - math.pi)
            # corridor 0.9 m either side of the straight line to the carrot, first 8 m
            L = min(nav['dist'], 8.0)
            u = d / max(nav['dist'], 1e-6)
            nrm = np.array([-u[1], u[0]])
            start = p[:2]
            pts_ne = None
            if sem.get('enu_ekf') is not None:
                enu = sem['enu_ekf']
                obst = (sem['cls'] != -1) & (enu[:, 2] < 2.0)
                ne = np.c_[enu[obst, 1], enu[obst, 0]] - start
                along, across = ne @ u, ne @ nrm
                inc = (along > 0.3) & (along < L) & (np.abs(across) < 0.9)
                pts_ne = along[inc]
            clear = pts_ne is None or len(pts_ne) == 0
            nav['clear'] = clear
            nav['blocked_at'] = None if clear else float(pts_ne.min())
            col = GREEN if clear else RED
            for side in (-0.9, 0.9):
                a = start + nrm * side
                b = start + u * L + nrm * side
                self.draw_segment(img, [a[1], a[0], 0.02], [b[1], b[0], 0.02], pose, col, 2)
            for k in np.linspace(0, L, 6)[1:]:
                a, b = start + u * k - nrm * 0.9, start + u * k + nrm * 0.9
                self.draw_segment(img, [a[1], a[0], 0.02], [b[1], b[0], 0.02], pose, col, 1)
            uv, z = self.project_world(np.array([[e, n, 0.0], [e, n, 1.5]]), pose)
            if z[0] > 0.5:
                cv2.line(img, tuple(int(v) for v in uv[0]), tuple(int(v) for v in uv[1]), ORANGE, 3, cv2.LINE_AA)
                cv2.circle(img, tuple(int(v) for v in uv[1]), 7, ORANGE, -1)
                cv2.putText(img, f"carrot {nav['dist']:.1f}m", (int(uv[1, 0]) + 10, int(uv[1, 1])), cv2.FONT_HERSHEY_SIMPLEX, 0.5, ORANGE, 1, cv2.LINE_AA)
        cmd = self.cmd or {}
        if cmd.get('type') == 'orbit':
            cn, ce, r = float(cmd['n']), float(cmd['e']), float(cmd.get('radius_m', 10))
            ring = [[ce + r * math.sin(a), cn + r * math.cos(a), 0.02] for a in np.linspace(0, 2 * math.pi, 73)]
            for a, b in zip(ring[:-1], ring[1:]):
                self.draw_segment(img, a, b, pose, ORANGE, 1)
        return nav

    def side_panels(self, canvas, pose, sem, nav):
        x0 = W
        g = self.to_gray(self.img_r)
        if g is not None:
            canvas[0:288, x0:x0 + 384] = cv2.cvtColor(cv2.resize(g, (384, 288), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
        cv2.rectangle(canvas, (x0, 0), (x0 + 383, 287), MAGENTA, 1)
        cv2.putText(canvas, 'narrow lens (right) - semantic fovea', (x0 + 6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, MAGENTA, 1, cv2.LINE_AA)
        # mini-map, north up, rover centred, 60 m across
        y0, S = 288, 384
        mm = np.full((S, S, 3), 24, np.uint8)
        if pose is not None:
            p, R = pose
            yaw = math.atan2(R[1, 0], R[0, 0])
            ce, cn = p[1], p[0]
            k = S / 60.0
            to_px = lambda e, n: (int(S / 2 + (e - ce) * k), int(S / 2 - (n - cn) * k))
            if self.grid is not None:
                a, res, ox, oy = self.grid
                ii, jj = np.meshgrid(np.arange(S), np.arange(S))
                ge = ce + (ii - S / 2) / k
                gn = cn - (jj - S / 2) / k
                gx, gy = ((ge - ox) / res).astype(int), ((gn - oy) / res).astype(int)
                ok = (gx >= 0) & (gy >= 0) & (gx < a.shape[1]) & (gy < a.shape[0])
                v = np.full((S, S), -1, np.int16)
                v[ok] = a[gy[ok], gx[ok]]
                mm[(v >= 0) & (v < 35)] = (58, 58, 58)
                mm[v >= 65] = (210, 210, 210)
            doc = self.map_doc()
            for f in doc.get('frontiers', [])[:15]:
                cv2.circle(mm, to_px(*f['center']), max(2, min(6, f['cells'] // 20)), (255, 140, 0), 1, cv2.LINE_AA)
            for i, b in enumerate(self.buildings):
                c, s = math.cos(b['yaw']), math.sin(b['yaw'])
                hx, hy = b['s'][0] / 2, b['s'][1] / 2
                poly = [to_px(b['c'][0] + c * dx - s * dy, b['c'][1] + s * dx + c * dy) for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
                hits = sem.get('hits', {}).get(i, 0)
                col = (40, 110, 40) if hits >= 20 else (60, 60, 60)
                cv2.fillPoly(mm, [np.array(poly, np.int32)], col)
                cv2.polylines(mm, [np.array(poly, np.int32)], True, GREEN if hits >= 20 else GREY, 1)
            if sem.get('enu') is not None:
                for (e, n, _), c in zip(sem['enu'][::3], sem['cls'][::3]):
                    if c != -1:
                        cv2.circle(mm, to_px(e, n), 1, GREEN if c >= 0 else RED, -1)
            for cell in sem.get('unmapped_cells', []):
                cv2.drawMarker(mm, to_px(cell[0], cell[1]), RED, cv2.MARKER_TILTED_CROSS, 7, 1)
            if len(self.trail) > 1:
                cv2.polylines(mm, [np.array([to_px(e, n) for e, n in self.trail], np.int32)], False, CYAN, 1, cv2.LINE_AA)
            cmd = self.cmd or {}
            if cmd.get('type') == 'orbit':
                cv2.circle(mm, to_px(float(cmd['e']), float(cmd['n'])), int(float(cmd.get('radius_m', 10)) * k), ORANGE, 1, cv2.LINE_AA)
            if nav.get('carrot'):
                n, e = nav['carrot']
                cv2.circle(mm, to_px(e, n), 4, ORANGE, -1)
            # FOV wedges: yaw is NED heading (0 = north, clockwise)
            for half, rng, col in ((1.0716 / 2, 20, CYAN), (0.637 / 2, 30, MAGENTA)):
                a1, a2 = yaw - half, yaw + half
                pts = [to_px(ce, cn), to_px(ce + rng * math.sin(a1), cn + rng * math.cos(a1)), to_px(ce + rng * math.sin(a2), cn + rng * math.cos(a2))]
                cv2.polylines(mm, [np.array(pts, np.int32)], True, col, 1, cv2.LINE_AA)
            tip = to_px(ce + 2.5 * math.sin(yaw), cn + 2.5 * math.cos(yaw))
            cv2.arrowedLine(mm, (S // 2, S // 2), tip, WHITE, 2, cv2.LINE_AA, tipLength=0.4)
            for o in doc.get('objects', []):
                cv2.circle(mm, to_px(*o['center']), 4, (0, 140, 255), 1, cv2.LINE_AA)
            if self.slam and time.time() - self.slam[0] < 3:
                sp = self.slam[1].pose
                yaw_s = 2 * math.atan2(sp.orientation.z, sp.orientation.w)
                a0 = to_px(sp.position.x, sp.position.y)
                cv2.arrowedLine(mm, a0, to_px(sp.position.x + 2.5 * math.cos(yaw_s), sp.position.y + 2.5 * math.sin(yaw_s)),
                                YELLOW, 2, cv2.LINE_AA, tipLength=0.4)
        cv2.putText(mm, 'N^ 60 m  grid / prior / frontiers / SLAM(yellow)', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, WHITE, 1, cv2.LINE_AA)
        canvas[y0:y0 + S, x0:x0 + S] = mm
        leg = [('ground', GREY), ('map+lidar', GREEN), ('unmapped', RED), ('corners', CYAN), ('plan', ORANGE)]
        for j, (t, c) in enumerate(leg):
            cv2.putText(canvas, t, (x0 + 6 + (j % 3) * 126, y0 + S + 22 + (j // 3) * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)

    def text(self, canvas, fe, nav, sem, pose, pose_map=None):
        lines = []
        if pose is None:
            lines.append(('NAV  no PX4 pose yet', RED))
        else:
            arm = 'ARMED' if nav.get('armed') else 'disarmed'
            cmd = self.cmd or {}
            lines.append((f"NAV  {nav.get('mode', '?')} {arm}  cmd {cmd.get('type', '-')} {cmd.get('target_id', '')}  v {nav.get('speed', 0):.1f} m/s", WHITE))
            if nav.get('carrot'):
                dec = 'PROCEED: corridor clear' if nav.get('clear') else f"SLOW/REPLAN: obstacle {nav['blocked_at']:.1f} m ahead"
                lines.append((f"     carrot {nav['dist']:.1f} m, heading err {nav['hdg_err']:+.0f} deg -> {dec}", GREEN if nav.get('clear') else RED))
            else:
                lines.append(('     no active setpoint (holding or idle)', GREY))
            if self.event and time.time() - self.event_t < 30:
                lines.append((f"     event: {self.event[:90]}", GREY))
        hc = {'OK': GREEN, 'WEAK': YELLOW, 'LOST': RED}[fe['health']]
        kf = '  KEYFRAME' if self.kf_flash > 0 else ''
        self.kf_flash -= 1
        lines.append((f"SLAM front end {fe['health']}: ORB {fe['orb']}, KLT tracks {fe['tracks']}, parallax {fe['parallax']:.0f}px, KFs {self.kf_count}{kf}", hc))
        doc = self.map_doc()
        if self.slam and time.time() - self.slam[0] < 3.0 and pose is not None:
            sp = self.slam[1].pose
            p, R = pose
            yaw_s = math.degrees(2 * math.atan2(sp.orientation.z, sp.orientation.w))
            hdg_s, hdg_e = (90 - yaw_s) % 360, math.degrees(math.atan2(R[1, 0], R[0, 0])) % 360
            d = math.hypot(sp.position.x - p[1], sp.position.y - p[0])
            f = doc.get('factors', {})
            lines.append((f"     back end (lidar graph): kf {doc.get('keyframes', 0)}, factors odom {f.get('odom', 0)} gps {f.get('gps', 0)} "
                          f"map-align {f.get('align', 0)}; SLAM vs EKF {d:.1f} m, heading {hdg_s:.1f} vs {hdg_e:.1f}", GREEN))
        else:
            lines.append(('     back end: no slam/pose yet (mapper not running)', GREY))
        if doc:
            st = {}
            for v in doc.get('buildings', {}).values():
                st[v['state']] = st.get(v['state'], 0) + 1
            cats = {}
            for o in doc.get('objects', []):
                cats[o['category']] = cats.get(o['category'], 0) + 1
            lines.append((f"MAP  known {doc.get('known_m2', 0):.0f} m2; new objects {cats or 0}; prior buildings {st}; "
                          f"frontiers {len(doc.get('frontiers', []))}", CYAN))
        al = self.align
        if pose is not None and al.get('n'):
            hdg = lambda P: math.degrees(math.atan2(P[1][1, 0], P[1][0, 0])) % 360
            dyaw, de, dn = math.degrees(self.corr[0]), self.corr[1], self.corr[2]
            txt = (f"MAP-ALIGN heading EKF {hdg(pose):.1f} -> map {hdg(pose_map):.1f} (d {-dyaw:+.1f} deg), shift E {de:+.1f} N {dn:+.1f} m; "
                   f"lidar on map {100 * al['raw']:.0f}% -> {100 * al['best']:.0f}%")
            big = abs(dyaw) > 3 or math.hypot(de, dn) > 0.75
            lines.append((txt, (YELLOW if big else GREEN) if al.get('ok') else GREY))
            if big and al.get('ok'):
                lines.append(('     decision: EKF heading disagrees with the map -> add map-alignment factor; overlays use the aligned pose', YELLOW))
        elif pose is not None:
            lines.append((f"MAP-ALIGN waiting for lidar structure ({al.get('why', 'no scan')})", GREY))
        if sem:
            iv = sem.get('in_view', [])
            conf = sum(1 for x in iv if x[2] == 'confirmed')
            unc = [x for x in iv if x[2] == 'unconfirmed']
            lines.append((f"SEM  lidar {sem.get('lidar', 0)} pts; map objects in view {len(iv)}: {conf} confirmed, {len(unc)} unconfirmed; "
                          f"unmapped cells {len(sem.get('unmapped_cells', []))}", WHITE))
            if unc:
                tgt = unc[0]
                lines.append((f"     next look: {tgt[1]} at {tgt[0]:.0f} m (prior, no lidar support yet) -> point the fovea / add a view", YELLOW))
            elif sem.get('unmapped_cells'):
                lines.append(('     new landmark candidates: unmapped obstacles -> add to map after repeated sightings', RED))
            else:
                lines.append(('     map and lidar agree in view', GREEN))
        h = 20 * len(lines) + 10
        over = canvas[:h, :W].copy()
        cv2.rectangle(over, (0, 0), (W, h), (0, 0, 0), -1)
        canvas[:h, :W] = cv2.addWeighted(over, 0.55, canvas[:h, :W], 0.45, 0)
        for j, (t, c) in enumerate(lines):
            cv2.putText(canvas, t, (8, 20 + 20 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)


def main():
    rclpy.init()
    n = Hud()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
