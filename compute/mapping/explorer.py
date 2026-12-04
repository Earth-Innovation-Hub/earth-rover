#!/usr/bin/env python3
"""Frontier exploration for the rover, through the mission executor.

Each cycle: take the mapper's frontiers (map/objects) and build a 0.25 m grid from map/occupancy plus
the prior footprints (buildings and houses, missing ones dropped and shifted ones moved; cars, shrubs,
ground panels and tree trunks), as metres of clearance to the nearest obstacle. Grow a car-like RRT*
tree (rrt_star.RRTStarCar) from the rover's rear axle and heading, biased toward the frontiers: the
rover is a forward-only Ackermann trike (PX4 rover_ackermann, 1.3 m wheelbase, 30 deg steering, no
reverse in offboard), so every edge is an arc of at least turn_radius_m then a straight, and the body
(body_x_min..body_x_max by body_width about base_link, as circles) must clear the map at every pose.
On map/elevation every pose must also be statically stable (rrt_star.Terrain): the three wheel contacts
dropped on the ground set the attitude, and the tip-over margin about each edge of the support triangle,
with the CoG and the turn's centrifugal load, must stay over tip_margin_min_deg; pitch and belly clearance
are checked too, and edges cost more the nearer they come to tipping. The margin table is computed per
plan on the GPU when CuPy has one, otherwise pose by pose on the CPU. Over the first escape_m (the lidar's
blind zone) poses need only escape_margin_min_deg, or the margin the accelerometer (mavros/imu/data_raw)
says the rover stands at now less 3 deg.
Unknown cells are allowed at a cost. Each frontier's path cost is the cheapest tree node near it. Pick
the frontier with the most gain for the cost (cells x exp(-cost / lambda)), shortcut its tree path, send
one waypoint (the farthest point along it within step_m that one forward arc-and-straight from the
rover reaches cleanly, which is what PX4's pursuit drives) as a goto, and replan on arrival. Frontiers
that are unreachable, fail, or survive a visit are dropped. With no frontier left (or the budget spent)
it drives home on the same planner, holds, and asks the mapper to save the map (map/save).

Outputs: <ns>/explore/plan (nav_msgs/Path), <ns>/explore/tree (visualization_msgs/Marker, the RRT*
tree), <ns>/explore/status (String, JSON), <ns>/explore/summary (String, JSON: the map as objects,
building changes and frontiers, with a plain-text rendering for a language model).
  explorer.py --ros-args -p ns:=/<callsign> -p prior:=/config/map_prior.json -p save_dir:=/tmp/maps/run

With service:=true it waits for JSON on <ns>/explore/command instead of starting on its own:
  {"type": "explore", "session": s, "budget_s", "max_radius_m", "focus": {"e", "n", "radius_m"}, "return_home"}
  {"type": "navigate", "session": s, "e", "n"} or {"type": "navigate", "session": s, "object_id"}
  {"type": "stop", "session": s}            {"type": "leg_rejected", "session": s, "target_id", "reason"}
and asks for each leg on <ns>/explore/leg (the goto or hold, tagged with the session) rather than
commanding the executor, so the mission supervisor checks every leg and can take control back at any
time. A session ends in state 'done' with a result on explore/status, then the explorer stands by.
Timers run on the SLAM pose stamps (sim time); a stamp jumping back (simulation reset) exits the
process for its restart policy to bring back fresh."""
import json, math, os, time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from rrt_star import Footprint, RRTStarCar, Terrain, cs_path, cs_poses

RES = 0.25
BUILDINGS = ('building', 'house')


def in_polygon(x, y, poly):
    """Even-odd test of points (arrays x, y) against polygon vertices poly (n x 2)."""
    inside = np.zeros(x.shape, bool)
    for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
        crosses = (y0 > y) != (y1 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            xi = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
        inside ^= crosses & (x < xi)
    return inside


class Explorer(Node):
    def __init__(self):
        super().__init__('rover_explorer')
        P = lambda n, d: self.declare_parameter(n, d).value
        self.ns = P('ns', '/rover').rstrip('/')
        prior = P('prior', '')
        self.prior = [b for b in (json.load(open(prior)).get('objects', []) if prior else [])
                      if b.get('category') in BUILDINGS or b.get('collision', False)]
        self.max_r = float(P('max_radius_m', 45.0))
        self.budget = float(P('budget_s', 1500.0))
        # body about base_link (Earth Rover twin: nose wheel to battery pad, outer rear wheels)
        self.axle = float(P('rear_axle_x', -0.40))
        self.fp = Footprint(float(P('body_x_min', -0.95)) - self.axle, float(P('body_x_max', 1.23)) - self.axle,
                            float(P('body_width', 1.06)), margin=float(P('body_margin_m', 0.25)))
        self.turn_r = float(P('turn_radius_m', 2.6))   # 1.3 m / tan(30 deg) = 2.25, plus room for pursuit
        # stability on the elevation map (rrt_star.Terrain), about base_link: wheel contacts (nose wheel,
        # outer rear wheels), centre of gravity (from the model's link masses), spine underside
        self.use_terrain = bool(P('terrain', True))
        fx, rx, rt = float(P('front_wheel_x', 0.90)), float(P('rear_wheel_x', -0.40)), float(P('rear_half_track', 0.47))
        bx0, bx1 = float(P('belly_x_min', -0.625)), float(P('belly_x_max', 0.925))
        self.terrain_kw = dict(
            contacts=[(fx - self.axle, 0.0), (rx - self.axle, rt), (rx - self.axle, -rt)],
            cog=(float(P('cog_x', 0.08)) - self.axle, float(P('cog_z', 0.45))),
            belly=tuple(np.linspace(bx0, bx1, 5) - self.axle), belly_z=float(P('belly_z', 0.53)),
            # 20 deg static: badger1 rolled over at 11-15 deg of static margin, driving at 1.2 m/s onto a mound
            speed=float(P('plan_speed', 1.2)), margin_min=math.radians(float(P('tip_margin_min_deg', 20.0))),
            pitch_max=math.radians(float(P('pitch_max_deg', 20.0))),
            # over the first escape_m the map is what the lidar saw from farther off (it cannot see the ground
            # within ~5 m), so poses there need only this, or the margin the IMU measures now less 3 deg
            escape_min=math.radians(float(P('escape_margin_min_deg', 12.0))))
        self.escape_m = float(P('escape_m', 5.0))
        self.terrain_cost = float(P('terrain_cost', 2.0))
        # lowest-return cells from sparse rings jump 0.3 m on ground of a few degrees, about 10 deg of attitude
        # between wheels 1.3 m apart: a 1.25 m median and a 0.25 m Gaussian (averaging over a contact patch)
        # still flag the 0.4 m mound badger1 tipped on 0.9 m ahead; a 0.5 m Gaussian no longer does
        self.elev_median = float(P('elevation_median_m', 1.25))
        self.elev_blur = float(P('elevation_blur_m', 0.25))
        self.acc = []
        self.elev, self.terrain, self.plan_margin = None, None, None
        self.tip_now = None                   # tip_state() after the latest plan (the status timer runs beside planning)
        self.min_cells = int(P('min_frontier_cells', 12))
        self.step = float(P('step_m', 8.0))
        self.lam = float(P('lambda_m', 20.0))
        self.wp_timeout = float(P('waypoint_timeout_s', 150.0))
        self.rrt_samples = int(P('rrt_samples', 2500))
        self.rrt_step = float(P('rrt_step_m', 4.0))
        self.rrt_bias = float(P('rrt_goal_bias', 0.2))
        self.rrt_time = float(P('rrt_time_s', 0.0))   # wall seconds; 0 = always draw rrt_samples
        self.stuck_s = float(P('stuck_s', 30.0))
        self.save_dir = P('save_dir', '')
        self.service = bool(P('service', False))
        self.nav_budget = float(P('navigate_budget_s', 600.0))
        # back home is anywhere this close: home is often in clutter (pads, trees, the tower), and driving
        # deeper into it for the last metre is how a rover without reverse gets wedged
        self.home_r = float(P('home_radius_m', 5.0))
        self.max_r0, self.budget0 = self.max_r, self.budget
        ns = self.ns
        self.grid = self.doc = self.pose = None
        self.yaw = 0.0
        self.sim_t = None                         # latest slam/pose stamp (s): the explorer's clock
        self.create_subscription(OccupancyGrid, f'{ns}/map/occupancy', lambda m: setattr(self, 'grid', m), 1)
        self.create_subscription(String, f'{ns}/map/objects', self.on_doc, 1)
        self.create_subscription(PoseStamped, f'{ns}/slam/pose', self.on_pose, 10)
        self.create_subscription(Image, f'{ns}/map/elevation', lambda m: setattr(self, 'elev', m), 1)
        self.create_subscription(Imu, f'{ns}/mavros/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, f'{ns}/mission_supervisor/event', self.on_event, 10)
        self.cmd_pub = self.create_publisher(String, f'{ns}/mission_supervisor/command', 10)
        self.plan_pub = self.create_publisher(Path, f'{ns}/explore/plan', 1)
        self.tree_pub = self.create_publisher(Marker, f'{ns}/explore/tree', 1)
        self.plan_stats = {}
        self.status_pub = self.create_publisher(String, f'{ns}/explore/status', 1)
        self.save_pub = self.create_publisher(String, f'{ns}/map/save', 1)
        self.summary_pub = self.create_publisher(String, f'{ns}/explore/summary', 1)
        self.cmd_sub, self.t_cmd_sub = None, time.time()
        if self.service:
            self.leg_pub = self.create_publisher(String, f'{ns}/explore/leg', 10)
            self.subscribe_command()
        self.base, self.k = int(time.time()) % 100000 * 100, 0
        self.driven, self.last_xy = 0.0, None
        self.session, self.mode, self.result = None, 'explore', None
        self.home = self.target = (0.0, 0.0)  # where a session ends: home, a goal point, or None (stay put)
        self.focus, self.object_id, self.arrive_r = None, None, 3.0
        self.reset_session()
        self.state, self.t0 = ('standby' if self.service else 'waiting'), None
        self.t_done, self.t_summary = 0.0, 0.0
        # planning takes seconds: tick on its own thread, so poses (and the sim clock) keep coming meanwhile
        self.create_timer(1.0, self.tick, callback_group=MutuallyExclusiveCallbackGroup())
        # its own group: status keeps flowing while tick plans (tens of seconds on a loaded host),
        # or the supervisor takes the silence for a dead explorer
        self.create_timer(1.0, self.publish_status, callback_group=MutuallyExclusiveCallbackGroup())

    def subscribe_command(self):
        """(Re)create the command subscription. A zenoh-ros2dds bridge between here and the supervisor
        can drop its route to us when a restart's old subscription retires after the new one announced;
        a fresh subscription is announced again, so this is redone once after start and then in standby."""
        if self.cmd_sub is not None:
            self.destroy_subscription(self.cmd_sub)
        self.cmd_sub = self.create_subscription(String, f'{self.ns}/explore/command', self.on_command, 10)
        self.t_cmd_sub, self.cmd_resubs = time.time(), getattr(self, 'cmd_resubs', -1) + 1

    def reset_session(self):
        self.goal = self.wp = None                # goal (frontier, ENU) and current waypoint (ENU)
        self.t_wp = self.t_sent = 0.0
        self.dropped, self.visited, self.log = [], [], []
        self.homing, self.driven0 = False, self.driven
        self.d_sent = self.best_d = self.t_best = 0.0
        self.recoveries, self.stuck_at = 0, []
        self.replans = 0                      # cycles in a row whose tree reached nothing useful
        self.plan_margin = None

    def clock(self):
        return self.sim_t if self.sim_t is not None else time.time()

    # ---------------- inputs
    def on_doc(self, m):
        try:
            self.doc = json.loads(m.data)
        except ValueError:
            pass

    def on_imu(self, m):
        a = m.linear_acceleration
        self.acc = (self.acc + [(a.x, a.y, a.z)])[-100:]

    def start_margin(self):
        """Tip-over margin (rad) the rover stands at now, from the accelerometer; None without one."""
        if self.terrain is None or len(self.acc) < 20:
            return None
        return self.terrain.margin_for_up(np.mean(self.acc, axis=0))

    def on_pose(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.sim_t is not None and t < self.sim_t - 2.0:
            self.get_logger().warning(f'sim time went back {self.sim_t - t:.0f} s (simulation reset); exiting to start fresh')
            os._exit(3)
        self.sim_t = max(t, self.sim_t or t)
        xy = (m.pose.position.x, m.pose.position.y)
        q = m.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.last_xy is not None:
            self.driven += math.dist(xy, self.last_xy)
        self.pose, self.last_xy = xy, xy

    def on_event(self, m):
        try:
            ev = json.loads(m.data)
        except ValueError:
            return
        if self.state not in ('driving', 'homing') or ev.get('target_id') != self.tid():
            return
        if ev.get('type') == 'arrived':
            self.arrived()
        elif ev.get('type') == 'failed':
            self.get_logger().warning(f"waypoint failed: {ev.get('reason')}; dropping goal")
            self.drop_goal()

    def on_command(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        kind, sid = c.get('type'), c.get('session')
        if kind in ('stop', 'leg_rejected'):
            if sid != self.session or self.state in ('standby', 'done'):
                return
            if kind == 'stop':
                self.get_logger().info(f'session {sid} stopped by the supervisor')
                self.result, self.state, self.t_done = 'stopped', 'done', time.time()
            elif c.get('target_id') in (None, self.tid()):
                self.get_logger().warning(f"supervisor rejected leg {self.tid()}: {c.get('reason')}")
                self.finish(f"leg rejected: {c.get('reason')}", hold=False)
            return
        if kind not in ('explore', 'navigate') or not sid:
            return
        if sid == self.session and self.state not in ('standby', 'done'):
            return                                    # the supervisor repeats the start until it sees it taken
        if self.pose is None or self.doc is None or self.grid is None:
            self.session, self.mode, self.state, self.t_done = sid, kind, 'done', time.time()
            self.result = 'no map yet: the mapper is not publishing'
            return
        self.reset_session()
        self.session, self.mode, self.result = sid, kind, None
        self.t0, self.state = self.clock(), 'idle'
        self.focus, self.object_id, self.arrive_r = None, None, 3.0
        self.max_r = float(c.get('max_radius_m') or self.max_r0)
        if kind == 'explore':
            self.budget = float(c.get('budget_s') or self.budget0)
            f = c.get('focus') or None
            if f:
                self.focus = (float(f['e']), float(f['n']), float(f.get('radius_m') or 15.0))
            self.target = self.home if c.get('return_home', True) else None
            self.arrive_r = self.home_r
            what = f'explore for {self.budget:.0f} s within {self.max_r:.0f} m' + (
                f', around ({self.focus[0]:.1f}, {self.focus[1]:.1f}) r {self.focus[2]:.0f} m' if self.focus else '')
        else:
            self.budget = float(c.get('budget_s') or self.nav_budget)
            self.homing = True
            if c.get('object_id'):
                o = next((o for o in self.doc.get('objects', []) if o.get('id') == c['object_id']), None)
                if o is None:
                    self.finish(f"unknown object {c['object_id']}", hold=False)
                    return
                self.object_id = o['id']
                self.target = tuple(o['center'][:2])
                self.arrive_r = 0.5 * math.hypot(o['length'], o['width']) + 2.5
            else:
                self.target = (float(c['e']), float(c['n']))
                self.arrive_r = float(c.get('arrive_radius_m') or 3.0)
            self.max_r = max(self.max_r, math.hypot(*self.target) + 10.0)
            what = f'navigate to {self.object_id or ""} ({self.target[0]:.1f}, {self.target[1]:.1f})'
        self.get_logger().info(f'session {sid}: {what}')

    # ---------------- executor
    def tid(self):
        return f'explore_{self.base + self.k}'

    def command(self, cmd):
        """A goto or hold: to the supervisor as a leg request (service), else straight to the executor."""
        if self.service:
            self.leg_pub.publish(String(data=json.dumps({**cmd, 'session': self.session})))
        else:
            self.cmd_pub.publish(String(data=json.dumps(cmd)))

    def hold(self, reason):
        self.command({'type': 'hold', 'reason': f'explorer: {reason}'})

    def send(self, xy, repeat=False):
        if not repeat:
            self.k += 1
            self.t_wp = self.t_best = self.clock()
            self.d_sent = self.best_d = math.dist(self.pose, xy) if self.pose else 0.0
        cmd = {'type': 'goto', 'target_id': self.tid(), 'cycle': self.base + self.k, 'new_mission': self.k == 1,
               'n': round(xy[1], 2), 'e': round(xy[0], 2), 'arrive_radius_m': 2.0}
        if repeat:
            cmd['repeat'] = True
        self.command(cmd)
        self.t_sent = time.time()

    def arrived(self):
        if self.state == 'homing':
            if self.target is not None and math.dist(self.pose, self.target) < self.arrive_r:
                self.finish('arrived' if self.mode == 'navigate' else None)
            else:
                self.state = 'idle'
                self.homing = True
            return
        if self.goal and math.dist(self.pose, self.goal) < 3.0:
            self.visited.append(self.goal)
            self.goal = None
        self.state = 'idle'

    def drop_goal(self):
        if self.goal:
            self.dropped.append(self.goal)
        self.goal, self.state = None, 'idle'

    def finish(self, result=None, hold=True):
        if result is None:
            result = 'explored' + (', back home' if self.target is not None and self.pose is not None
                                   and math.dist(self.pose, self.target) < self.arrive_r else '')
        if hold:
            self.hold(f'{self.mode} done: {result}')
        self.state, self.t_done, self.result = 'done', time.time(), result
        el = self.clock() - self.t0 if self.t0 is not None else 0.0
        self.get_logger().info(f'{self.mode} done ({result}) after {el:.0f} s, {self.driven - self.driven0:.0f} m; '
                               f'{len(self.visited)} frontiers visited, {len(self.dropped)} dropped; map save -> {self.save_dir}')

    # ---------------- planning
    def cost_grid(self):
        g = self.grid
        w, h, r0 = g.info.width, g.info.height, g.info.resolution
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        v = np.array(g.data, np.int16).reshape(h, w)
        f = int(round(RES / r0))
        H, W = h // f, w // f
        v = v[:H * f, :W * f].reshape(H, f, W, f)
        occ = (v >= 65).any(axis=(1, 3))
        unknown = (v < 0).all(axis=(1, 3))
        yy, xx = np.mgrid[0:H, 0:W]
        cx, cy = ox + (xx + 0.5) * RES, oy + (yy + 0.5) * RES
        states = (self.doc or {}).get('buildings', {})
        for b in self.prior:
            st = states.get(b['id'], {})
            if st.get('state') == 'missing':
                continue
            c = np.array(b['center'][:2]) + (np.array([st['shift_e'], st['shift_n']]) if st.get('state') == 'shifted' else 0)
            if b.get('polygon'):                      # pools: a kerb too low for the lidar to see up close
                occ |= in_polygon(cx, cy, np.asarray(b['polygon'], float)[:, :2])
                continue
            hx, hy = b['size'][0] / 2, b['size'][1] / 2
            if b.get('category') == 'tree':
                hx = hy = 0.5                         # the trunk; the crown is above the rover
            co, si = math.cos(-b['yaw']), math.sin(-b['yaw'])
            dx, dy = cx - c[0], cy - c[1]
            occ |= (np.abs(dx * co - dy * si) < hx) & (np.abs(dx * si + dy * co) < hy)
        # max_radius_m bounds the goals; the rover may drive a little past it on the way
        occ |= np.hypot(cx, cy) > self.max_r + 10.0
        # cell centre to the nearest obstacle cell's edge
        return np.maximum(ndimage.distance_transform_edt(~occ) * RES - RES / 2, 0.0), unknown, (ox, oy), self.elevation(H, W, f)

    def elevation(self, H, W, f):
        """map/elevation on the planning grid, gaps up to 1 m filled from the nearest known cell (the lidar's
        rings leave stripes between them at range), median-filtered over elevation_median_m and blurred by
        elevation_blur_m; None without one."""
        m = self.elev
        if not self.use_terrain or m is None or m.width != self.grid.info.width or m.height != self.grid.info.height:
            return None
        e = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width).astype(float)
        e = e[:H * f, :W * f].reshape(H, f, W, f).min(axis=(1, 3)) if f > 1 else e[:H, :W]
        gap = ~np.isfinite(e)
        if gap.all():
            return e
        ii = jj = None
        if gap.any():
            d, (ii, jj) = ndimage.distance_transform_edt(gap, return_indices=True)
            fill = gap & (d * RES <= 1.0)
            e[fill] = e[ii[fill], jj[fill]]
        known = np.isfinite(e)
        full = e[ii, jj] if ii is not None else e.copy()       # the filters must not see NaN
        k = int(round(self.elev_median / RES)) | 1
        if k > 1:
            full = ndimage.median_filter(full, size=k)
        if self.elev_blur > 0:
            full = ndimage.gaussian_filter(full, sigma=self.elev_blur / RES)
        return np.where(known, full, np.nan)

    def axle_pose(self):
        """(rear axle xy, heading): the point the car model turns about."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.pose[0] + self.axle * c, self.pose[1] + self.axle * s), self.yaw

    def to_base(self, p, h):
        return (p[0] - self.axle * math.cos(h), p[1] - self.axle * math.sin(h))

    def candidates(self):
        out, outside = [], []
        for f in (self.doc or {}).get('frontiers', []):
            c = tuple(f['center'])
            if f['cells'] < self.min_cells or math.hypot(*c) > self.max_r:
                continue
            if any(math.dist(c, q) < 4.0 for q in self.dropped + self.visited):
                continue
            if self.focus and math.dist(c, self.focus[:2]) > self.focus[2]:
                outside.append((c, f['cells']))
                continue
            out.append((c, f['cells']))
        if not out and outside and math.dist(self.pose, self.focus[:2]) > self.focus[2]:
            # the focus area is not mapped enough to have frontiers of its own: work toward it
            out = sorted(outside, key=lambda q: math.dist(q[0], self.focus[:2]))[:3]
        return out

    def approach(self, clearance, org, c, r):
        """A free point r from c (an object's centre), the nearest to the rover; c itself if none is free."""
        best = None
        for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
            p = (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
            i, j = int((p[1] - org[1]) / RES), int((p[0] - org[0]) / RES)
            if not (0 <= i < clearance.shape[0] and 0 <= j < clearance.shape[1]) or clearance[i, j] < 1.0:
                continue
            d = math.dist(p, self.pose)
            if best is None or d < best[0]:
                best = (d, p)
        return best[1] if best else c

    def plan(self, clearance, unknown, org, targets, elev=None):
        start, yaw = self.axle_pose()
        t0 = time.time()
        self.terrain, gpu, t_ter = None, False, 0.0
        if elev is not None:
            self.terrain = Terrain(elev, org, RES, **self.terrain_kw)
            gpu = self.terrain.precompute((-1.0 / self.turn_r, 0.0, 1.0 / self.turn_r))
            t_ter = time.time() - t0
        tree = RRTStarCar(clearance, org, RES, self.fp, self.turn_r, unknown=unknown, step=self.rrt_step,
                          unknown_cost=1.5, max_nodes=self.rrt_samples + 1, ds=0.25,
                          terrain=self.terrain, terrain_cost=self.terrain_cost)
        m0 = self.start_margin()
        tree.grow(start, yaw, targets, self.rrt_samples, self.rrt_bias, start_skip=self.escape_m, start_margin=m0,
                  time_limit=self.rrt_time)
        self.plan_stats = {'nodes': tree.n, 'edge_checks': tree.checks, 'plan_ms': round(1000 * (time.time() - t0)),
                           'terrain': 'gpu' if gpu else ('cpu' if self.terrain else 'off'), 'terrain_ms': round(1000 * t_ter),
                           'imu_margin_deg': None if m0 is None else round(math.degrees(m0), 1)}
        return tree

    def tip_state(self):
        """(margin, pitch, roll) in degrees where the rover stands, from the map; None if unknown."""
        if self.terrain is None or self.pose is None:
            return None
        start, yaw = self.axle_pose()
        return self.terrain.state_at((start[0], start[1], yaw))

    def plan_margin_deg(self, dense):
        """Smallest tip-over margin along the planned curve (degrees), or None."""
        t = self.terrain
        if t is None:
            return None
        kap = t.curvature(dense)
        if t.table is not None:
            m = t.lookup(dense, kap)
        else:
            z = t.height(*t.world_contacts(dense))
            known = np.isfinite(z).all(1)
            m = np.full(len(dense), np.nan)
            if known.any():
                mk, pitch, _, gap = t.attitude(dense[known], kap[known], z[known])
                m[known] = t.hazard_margin(mk, pitch, gap)
        m = m[np.isfinite(m) | np.isneginf(m)]
        if not len(m):
            return None
        return round(math.degrees(float(m.min())), 1) if np.isfinite(m.min()) else float('-inf')

    def next_waypoint(self, dense, tree):
        """Rear-axle pose along the driven curve at up to step_m of arc, pulled back until one forward
        arc-and-straight from the rover reaches it cleanly (the shape PX4's pursuit drives); never closer
        than MIN_WP along the curve unless the goal itself is closer (PX4 stops inside its own
        acceptance radius, up to RA_ACC_RAD_MAX = 4 m)."""
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(dense[:, :2], axis=0).T))])
        if s[-1] <= self.MIN_WP:
            return dense[-1]
        start, yaw = self.axle_pose()
        for k in np.flatnonzero((s <= self.step) & (s >= self.MIN_WP))[::-1][::2]:
            if math.isfinite(tree.car_edge(start, yaw, dense[k, :2], self.escape_m)[0]):
                return dense[k]
        return dense[int(np.searchsorted(s, self.MIN_WP))]

    MIN_WP = 5.0
    BOXED_IN = 20                                     # tree nodes under which the rover could not get out

    def choose(self, tree, cands):
        best = None
        for c, cells in cands:
            cost, node = tree.cost_near(c, 3.0)
            if node < 0:
                continue
            if cost < 2.5:                            # already at the closest reachable point: seen what can be seen
                self.visited.append(c)
                continue
            cost, node = tree.cost_near_safe(c, 4.0)  # and somewhere it can turn round and leave
            if node < 0:
                continue
            score = cells * math.exp(-cost / self.lam)
            if self.goal and math.dist(c, self.goal) < 4.0:
                score *= 1.5                          # hysteresis: keep the current goal unless clearly beaten
            if best is None or score > best[0]:
                best = (score, c, node, cost, cells)
        return best

    def tree_msg(self, tree):
        m = Marker()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'rrt_star', 0, Marker.LINE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 0.3, 0.8, 1.0, 0.5
        for k in range(1, tree.n):                    # the edges as driven: arc then straight
            p = tree.parent[k]
            cs = cs_path(tree.P[p], tree.H[p], tree.P[k], tree.R)
            if cs is None:
                continue
            pts = cs_poses(tree.P[p], tree.H[p], cs, tree.R, 0.75)
            for a, b in zip(pts, pts[1:]):
                m.points += [Point(x=float(a[0]), y=float(a[1]), z=0.1), Point(x=float(b[0]), y=float(b[1]), z=0.1)]
        return m

    def summary(self, status):
        doc = self.doc or {}
        objs = sorted((o for o in doc.get('objects', []) if o.get('p_exists', 1.0) >= 0.6), key=lambda o: -o.get('cells', 0))[:20]
        counts, changes = {}, []
        for bid, st in sorted(doc.get('buildings', {}).items()):
            s = st.get('state', 'unknown')
            counts[s] = counts.get(s, 0) + 1
            if s == 'missing':
                changes.append({'id': bid, 'state': s})
            elif s == 'shifted':
                changes.append({'id': bid, 'state': s, 'de': round(st['shift_e'], 1), 'dn': round(st['shift_n'], 1)})
        out = {'t': round(time.time(), 1), 'sim_t': self.sim_t, 'pose': doc.get('pose'), 'known_m2': doc.get('known_m2'),
               'frontiers': len(doc.get('frontiers', [])), 'n_objects': len(doc.get('objects', [])),
               'objects': [{'id': o['id'], 'category': o['category'], 'e': o['center'][0], 'n': o['center'][1],
                            'size_m': [o['length'], o['width'], o['height']], 'p_exists': o.get('p_exists')} for o in objs],
               'buildings': counts, 'building_changes': changes,
               'explorer': {k: status[k] for k in ('state', 'session', 'mode', 'result', 'elapsed_s', 'budget_s',
                                                   'driven_m', 'visited', 'dropped', 'target', 'object_id')}}
        out['text'] = self.summary_text(out)
        return out

    @staticmethod
    def summary_text(s):
        """The summary as a paragraph for a language model; positions are metres east, north of home."""
        p = s.get('pose')
        if not p:
            return 'Map: the SLAM mapper has not published a map yet.'
        heading = (90.0 - p['yaw_enu_deg']) % 360.0
        out = [f"Map (rover SLAM; positions are metres east, north of home): rover at ({p['e']:.1f} E, {p['n']:.1f} N) "
               f"heading {heading:.0f} deg; {s['known_m2']:.0f} m2 mapped, {s['frontiers']} unexplored frontiers."]
        if s['objects']:
            more = s['n_objects'] - len(s['objects'])
            out.append('Objects found that are not on the prior map: ' + '; '.join(
                f"{o['id']} {o['category']} at ({o['e']:.1f} E, {o['n']:.1f} N), "
                f"{o['size_m'][0]:.1f} x {o['size_m'][1]:.1f} m, {o['size_m'][2]:.1f} m tall" for o in s['objects'])
                + (f'; and {more} smaller or less certain' if more > 0 else '') + '.')
        else:
            out.append('No objects found beyond the prior map.')
        if s['buildings']:
            out.append('Prior-map structures: ' + ', '.join(f'{n} {k}' for k, n in sorted(s['buildings'].items())) + '.')
        for c in s['building_changes']:
            out.append(f"{c['id']} looks missing." if c['state'] == 'missing' else
                       f"{c['id']} looks moved by ({c['de']:.1f} E, {c['dn']:.1f} N).")
        x = s['explorer']
        if x['state'] in ('standby', 'done'):
            out.append('Explorer: idle' + (f" (last {x['mode']}: {x['result']})." if x.get('result') else '.'))
        elif x['mode'] == 'navigate':
            t = x.get('target') or (0, 0)
            out.append(f"Explorer: navigating to {x.get('object_id') or 'a point'} at ({t[0]:.1f} E, {t[1]:.1f} N), "
                       f"{x['elapsed_s']} of {x['budget_s']} s used.")
        else:
            out.append(f"Explorer: exploring, {x['elapsed_s']} of {x['budget_s']} s used, {x['driven_m']:.0f} m driven, "
                       f"{x['visited']} frontiers visited.")
        return ' '.join(out)

    def publish_status(self):
        if self.service and self.state == 'standby' and \
                time.time() - self.t_cmd_sub > (20.0 if self.cmd_resubs == 0 else 120.0):
            self.subscribe_command()
        el = self.clock() - self.t0 if self.t0 is not None else 0.0
        status = {'state': self.state, 'session': self.session, 'mode': self.mode, 'result': self.result,
                  'service': self.service, 'elapsed_s': round(el), 'budget_s': round(self.budget),
                  'driven_m': round(self.driven - self.driven0, 1), 'goal': self.goal, 'target': self.target,
                  'object_id': self.object_id, 'sim_t': self.sim_t,
                  'waypoint': self.wp, 'visited': len(self.visited), 'dropped': len(self.dropped),
                  'frontiers': len((self.doc or {}).get('frontiers', [])), 'known_m2': (self.doc or {}).get('known_m2'),
                  'recoveries': self.recoveries, 'planner': 'rrt_star', **self.plan_stats,
                  'tip_margin_min_deg': round(math.degrees(self.terrain_kw['margin_min']), 1),
                  'tip_now': self.tip_now, 'plan_tip_margin_deg': self.plan_margin}
        self.status_pub.publish(String(data=json.dumps(status)))
        if time.time() - self.t_summary >= 2.0:
            self.t_summary = time.time()
            self.summary_pub.publish(String(data=json.dumps(self.summary(status))))

    def tick(self):
        el = self.clock() - self.t0 if self.t0 is not None else 0.0
        if self.state == 'done':
            if self.save_dir and time.time() - self.t_done < 4.0:
                self.save_pub.publish(String(data=self.save_dir))     # repeated: one message can race discovery
            if self.service and time.time() - self.t_done > 10.0:
                self.state = 'standby'
            return
        if self.state == 'standby' or self.grid is None or self.doc is None or self.pose is None:
            return
        if self.t0 is None:
            self.t0, el = self.clock(), 0.0
        if self.state in ('driving', 'homing'):
            now, d = self.clock(), math.dist(self.pose, self.wp)
            if d < self.best_d - 0.3:
                self.best_d, self.t_best = d, now
            if d < 3.5 and now - self.t_best > 5.0:
                # PX4 stops inside its own acceptance radius, which can sit outside the executor's
                # arrival radius (and SLAM can disagree by a metre): close enough and no longer closing in
                self.arrived()
                return
            if d > self.d_sent + 4.0:
                self.get_logger().warning(f'running away from the waypoint ({d:.1f} m, sent at {self.d_sent:.1f} m); '
                                          'holding and replanning')
                self.hold('off course')
                self.homing = self.homing or self.state == 'homing'
                self.state = 'idle'
                return
            if now - self.t_best > self.stuck_s:
                self.stuck_at = [p for p in self.stuck_at if math.dist(p, self.pose) < 1.5] + [self.pose]
                if len(self.stuck_at) >= 3:
                    # PX4's offboard pursuit does not reverse, so a rover jammed nose-first stays jammed
                    self.get_logger().error(f'wedged at ({self.pose[0]:.1f}, {self.pose[1]:.1f}) after 3 attempts; '
                                            'stopping and saving the map')
                    self.finish('wedged: no progress after 3 attempts')
                    return
                # no backing out along the track: without reverse that is a U-turn nobody planned
                self.recoveries += 1
                self.get_logger().warning(f'no progress for {self.stuck_s:.0f} s at ({self.pose[0]:.1f}, {self.pose[1]:.1f}); '
                                          'dropping the goal and replanning from here')
                self.hold('stuck')
                if self.state == 'homing':
                    self.homing, self.state = True, 'idle'
                else:
                    self.drop_goal()
                return
            if now - self.t_wp > self.wp_timeout:
                self.get_logger().warning('waypoint timed out; dropping goal')
                if self.state == 'homing':
                    self.state = 'idle'
                else:
                    self.drop_goal()
            elif time.time() - self.t_sent > 5.0:
                self.send(self.wp, repeat=True)
            return
        if self.doc.get('keyframes', 0) < 5 or (el < 30 and not self.service):
            return                                    # the first map is still being built
        over = el > self.budget
        if over and self.mode == 'navigate':
            self.finish('timed out')
            return
        homing = over or self.homing
        cands = [] if homing else self.candidates()
        if not cands:
            homing = self.homing = True
        if homing and self.target is None:
            self.finish('budget spent' if over else 'explored')
            return
        if homing and math.dist(self.pose, self.target) < self.arrive_r:
            self.finish('arrived' if self.mode == 'navigate' else ('budget spent, back home' if over else None))
            return
        started = (self.session, self.state)          # a stop or a new session can arrive while this plans
        clearance, unknown, org, elev = self.cost_grid()
        T = self.approach(clearance, org, self.target, self.arrive_r - 1.0) if self.object_id else self.target
        where = 'home' if self.mode == 'explore' else 'target'
        targets = [T] if homing else [c for c, _ in cands]
        tree = self.plan(clearance, unknown, org, targets, elev)
        self.tree_pub.publish(self.tree_msg(tree))
        pick = None if homing else self.choose(tree, cands)
        tail = None
        if pick is None and not homing and self.replans < 3:
            # a tree stunted by one bad pose or a half-built map is no reason to give up on the frontiers
            self.replans += 1
            self.get_logger().warning(f'no frontier reachable this cycle (tree of {tree.n} nodes); '
                                      f'holding and replanning ({self.replans}/3)')
            self.hold('replanning')
            return
        if pick is None:
            homing = self.homing = True
            if self.target is not None and math.dist(self.pose, self.target) < self.arrive_r:
                self.finish('arrived' if self.mode == 'navigate' else None)   # it got there while this planned
                return
            if self.target is None:
                # a tree that never left the rover means it is parked where no forward arc gets out
                self.finish('explored' if tree.n >= self.BOXED_IN else
                            f'boxed in: no forward way out from here (tree of {tree.n} nodes)')
                return
            if targets != [T]:
                tree = self.plan(clearance, unknown, org, [T], elev)
                self.tree_pub.publish(self.tree_msg(tree))
            # stop where it can turn round and leave: home is often cluttered (pads, the tower), and a
            # rover without reverse parked nose-in at it cannot start the next session
            # measured from the target, as arrival is, so the node it stops at counts as arrived
            cost, node = tree.cost_near_safe(self.target, max(self.arrive_r - 0.5, 1.0))
            tail = None
            if node < 0:
                cost, node = tree.connect(T, 6.0)   # a car reaches a point from a few metres back, not beside it
                tail = T
            if node < 0:
                cost, node = tree.cost_near(T, 3.0)
                tail = None
            if node < 0 and tree.n > 1:
                # the target is past what this tree reached: go to its node nearest it and plan again from there
                d = np.hypot(tree.P[:tree.n, 0] - T[0], tree.P[:tree.n, 1] - T[1])
                for k in np.argsort(d):
                    if d[k] >= math.dist(self.pose, T) - 3.0:
                        break
                    if tree.loopable(int(k)):
                        node, cost = int(k), float(tree.cost[k])
                        self.get_logger().info(f'{where} not reached by the tree; heading for its nearest safe node, '
                                               f'{d[k]:.1f} m from {where}')
                        break
            if node < 0 and self.replans < 6:
                self.replans += 1
                self.get_logger().warning(f'{where} not reachable this cycle (tree of {tree.n} nodes); '
                                          f'holding and replanning ({self.replans}/6)')
                self.hold('replanning')
                return
            if node < 0:
                self.get_logger().error(f'{where} unreachable on the map (tree of {tree.n} nodes); holding')
                self.finish(f'{where} unreachable on the map')
                return
            goal = T
        else:
            _, goal, node, cost, cells = pick
        if (self.session, self.state) != started:
            return
        self.replans = 0
        dense = tree.densify(tree.shortcut(tree.path_poses(node, tail=tail), self.escape_m))
        self.goal = None if homing else goal
        w = self.next_waypoint(dense, tree)
        self.wp = self.to_base(w[:2], w[2])
        self.plan_pub.publish(self.path_msg(dense))
        self.plan_margin = self.plan_margin_deg(dense)
        self.tip_now = self.tip_state()
        self.state = 'homing' if homing else 'driving'
        self.send(self.wp)
        what = where if homing else f'frontier ({goal[0]:.1f}, {goal[1]:.1f}) {cells} cells'
        tip = (f', terrain {self.plan_stats["terrain"]} {self.plan_stats["terrain_ms"]} ms, '
               f'tip margin now {self.plan_stats["imu_margin_deg"]} (imu) {self.tip_now} (map) / '
               f'plan min {self.plan_margin} deg') if self.terrain else ''
        self.get_logger().info(f'{what}: RRT* cost {cost:.1f} m ({self.plan_stats["nodes"]} nodes, '
                               f'{self.plan_stats["plan_ms"]} ms{tip}), waypoint ({self.wp[0]:.1f}, {self.wp[1]:.1f}) '
                               f'[{el:.0f} s, {self.driven:.0f} m, known {self.doc.get("known_m2")} m2]')

    def path_msg(self, dense):
        """The planned curve as base_link poses (the planner works at the rear axle)."""
        p = Path()
        p.header.frame_id, p.header.stamp = 'map', self.get_clock().now().to_msg()
        for x, y, h in dense[::2]:
            m = PoseStamped()
            m.header = p.header
            m.pose.position.x, m.pose.position.y = map(float, self.to_base((x, y), h))
            m.pose.orientation.z, m.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            p.poses.append(m)
        return p


def main():
    rclpy.init()
    n = Explorer()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        while rclpy.ok() and (n.service or n.state != 'done' or time.time() - n.t_done < 6.0):
            ex.spin_once(timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():                        # a stop signal shuts rclpy down under spin_once
            raise


if __name__ == '__main__':
    main()
