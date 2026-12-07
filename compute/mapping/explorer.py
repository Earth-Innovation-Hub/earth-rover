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
rover reaches cleanly, which is what PX4's pursuit drives) as a goto. Plans run on a worker thread:
within preplan_m of a waypoint the next leg can be planned from that waypoint's pose, but it is
only taken after confirmed arrival and a check against the latest map. Frontiers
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
import json, math, os, time, warnings
import multiprocessing as mp
from concurrent.futures import ThreadPoolExecutor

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

from nav_safety import GroundEvidence, MeshBoundary, stop_fan
from rrt_star import Footprint, RRTStarCar, Terrain, cs_path, cs_poses

RES = 0.25
BUILDINGS = ('building', 'house')


def _grow_one(conn, make, grow, seed):
    """Forked RRT* worker (Explorer.grow_forked): (True, the grown tree) or (False, the error) down conn."""
    try:
        # on a loaded host the simulator and SLAM come first; a tree only grows fewer nodes in its time
        os.nice(10)
        conn.send((True, grow(make(seed)).export()))
    except BaseException as e:
        conn.send((False, repr(e)))
    finally:
        conn.close()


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
            gravity=float(P('gravity', 9.81)),
            # over the first escape_m the map is what the lidar saw from farther off (it cannot see the ground
            # within ~5 m), so poses there need only this, or the margin the IMU measures now less 3 deg
            escape_min=math.radians(float(P('escape_margin_min_deg', 12.0))),
            # unseen ground costs like ground halfway to the limit: badger rolled on a mound whose far side the
            # map had never seen and whose top it had filled in from the lower ground around it
            unknown_risk=float(P('unknown_terrain_risk', 0.5)),
            escape_hazard_m=float(P('escape_hazard_m', 1.0)))
        # the relaxed zone is what the rover stands on and just ahead of it (the lidar does not see the ground
        # under the body); at 5 m most of every leg was checked at 12 deg with hazards excused, and badger
        # rolled inside it. A leg planned ahead starts at a waypoint the map saw from a distance: no relaxation.
        self.escape_m = float(P('escape_m', 2.0))
        self.ahead_escape_m = 0.0
        # speed: PX4's offboard position mode drives at RO_SPEED_LIM, so the twin's speed governor sets it from
        # <ns>/explore/speed; legs whose worst margin is under slow_margin_deg (or mostly unseen) go slow, the
        # rest at the vehicle's own limit (speed_mps null)
        self.slow_margin = float(P('slow_margin_deg', 25.0))
        self.slow_speed, self.cruise_speed = float(P('slow_speed_mps', 0.7)), None
        self.speed_cmd, self.speed_why = None, ''
        # the accelerometer is the only measure of the rover's own attitude here: without it the map is
        # levelled by drifting lidar odometry and a rover on its roof reads level
        self.imu_timeout = float(P('imu_timeout_s', 1.0))
        # holding still is safe, so wait out a bridge that drops the IMU for 20 s after a restart before ending
        self.imu_fault_s = float(P('imu_fault_s', 30.0))
        self.tipped_deg = float(P('tipped_deg', 45.0))
        self.t_imu, self.t_imu_lost, self.imu_stamp = 0.0, None, None
        # drop-offs: ground the lidar should have seen from where the rover has been (see void_cells). A Puck LITE
        # 1 m up sees the ground from ~3.7 m out.
        self.evidence = GroundEvidence(float(P('lidar_blind_m', 4.5)), float(P('void_range_m', 10.0)),
                                       float(P('void_min_gap_m', .75)))
        self.trail, self.trail_anchor = [], None
        boundary = P('mesh_clearance_file', '')
        self.boundary = MeshBoundary(boundary) if boundary else None
        self.edge_buffer = float(P('mesh_edge_buffer_m', 3.5))
        self.boundary_grid = None
        self.track_error = float(P('max_track_error_m', 0.9))
        self.stop_distance = max(.5, self.terrain_kw['speed'] * float(P('stop_latency_s', 1.0))
                                 + self.terrain_kw['speed'] ** 2 / (2 * float(P('stop_decel_mps2', .75))))
        # share of a waypoint's turn-out circle that may be ground not seen yet (it is seen on the way there;
        # a drop-off, an obstacle or a known tip hazard on the circle still rules the waypoint out)
        # At 0.25 no waypoint ever passed from a standing start: the 5 m round the rover is the lidar's blind zone.
        self.exit_unknown = float(P('exit_unknown_frac', 0.75))
        self.require_hold_ack = bool(P('require_hold_ack', False))
        self.hold_id = 0
        # the mapper stops publishing while its keyframe queue backs up; a plan on that map is a plan on ground
        # the rover has already left behind
        self.map_stale_s = float(P('map_stale_s', 6.0))            # to send a leg
        self.map_leg_stale_s = float(P('map_leg_stale_s', 30.0))   # to keep driving one already checked
        self.pose_stale_s = float(P('pose_stale_s', 1.5))
        self.map_stamp, self.t_map, self.t_pose, self.map_data = None, 0., 0., None
        self.stale_reason = None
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
        self.rrt_time = float(P('rrt_time_s', 0.0))   # wall seconds after a target is reached; 0 = no wall
        # stop regardless after this (0 = only rrt_samples bounds a plan whose tree reaches no target)
        self.rrt_cap = float(P('rrt_time_cap_s', 2.0 * self.rrt_time))
        self.rrt_patience = int(P('rrt_patience', 120))  # samples without a target getting cheaper
        # once a target is in the tree, keep polishing at most this long (0 = use only time_limit/patience)
        self.rrt_polish = float(P('rrt_polish_s', 1.5))
        # independent trees, each in a forked process; the one reaching the most targets most cheaply wins
        self.rrt_trees = max(1, int(P('rrt_trees', 4)))
        # plan the next leg from the waypoint before arrival (0 = plan on arrival). Dispatch only
        # after confirmed arrival, near the predicted start, and after rechecking on the live map.
        self.preplan_m = float(P('preplan_m', 6.0))
        self.handover_m = float(P('handover_m', 3.0))
        self._plan_terrain, self._plan_terrain_src = None, (None, None, None)   # margin table kept across plans
        # between cycles whose tree reached nothing: a stunted tree takes well under a second, and the replan
        # limits are there to let the map and the SLAM pose settle, not to be spent within a few seconds
        self.replan_wait = float(P('replan_wait_s', 3.0))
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
        self.control = MutuallyExclusiveCallbackGroup()
        self.create_subscription(OccupancyGrid, f'{ns}/map/occupancy', lambda m: setattr(self, 'grid', m), 1)
        self.create_subscription(String, f'{ns}/map/objects', self.on_doc, 1)
        self.create_subscription(PoseStamped, f'{ns}/slam/pose', self.on_pose, 10, callback_group=self.control)
        self.create_subscription(Image, f'{ns}/map/elevation', lambda m: setattr(self, 'elev', m), 1)
        self.imu_sub, self.t_imu_sub = None, 0.0
        self.subscribe_imu()
        self.create_subscription(String, f'{ns}/mission_supervisor/event', self.on_event, 10,
                                 callback_group=self.control)
        self.cmd_pub = self.create_publisher(String, f'{ns}/mission_supervisor/command', 10)
        self.plan_pub = self.create_publisher(Path, f'{ns}/explore/plan', 1)
        self.tree_pub = self.create_publisher(Marker, f'{ns}/explore/tree', 1)
        self.debug_pub = self.create_publisher(String, f'{ns}/explore/debug', 1)
        self.plan_stats = {}
        self.status_pub = self.create_publisher(String, f'{ns}/explore/status', 1)
        self.save_pub = self.create_publisher(String, f'{ns}/map/save', 1)
        self.summary_pub = self.create_publisher(String, f'{ns}/explore/summary', 1)
        self.speed_pub = self.create_publisher(String, f'{ns}/explore/speed', 1)
        self.lease_pub = self.create_publisher(String, f'{ns}/explore/lease', 1)
        self.cmd_sub, self.t_cmd_sub = None, time.time()
        if self.service:
            self.leg_pub = self.create_publisher(String, f'{ns}/explore/leg', 10)
            self.subscribe_command()
        self.base, self.k = int(time.time()) % 100000 * 100, 0
        self.driven, self.last_xy = 0.0, None
        self.session, self.mode, self.result = None, 'explore', None
        # where a session ends: home, a goal point, or None (stay put). Home and the centre of the explore
        # radius are the map origin unless set (a map frame that is not centred on the rover's start)
        self.home = self.target = tuple(float(v) for v in P('home', [0.0, 0.0]))
        self.focus, self.object_id, self.arrive_r = None, None, 3.0
        self.reset_session()
        self.state, self.t0 = ('standby' if self.service else 'waiting'), None
        self.t_done, self.t_summary = 0.0, 0.0
        # plans run on their own thread (plan_job), so tick keeps watching the leg being driven meanwhile
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.create_timer(0.25, self.tick, callback_group=self.control)
        # its own group: status keeps flowing while tick plans (tens of seconds on a loaded host),
        # or the supervisor takes the silence for a dead explorer
        self.create_timer(1.0, self.publish_status, callback_group=MutuallyExclusiveCallbackGroup())

    def subscribe_command(self):
        """(Re)create the command subscription. A zenoh-ros2dds bridge between here and the supervisor
        can drop its route to us when a restart's old subscription retires after the new one announced;
        a fresh subscription is announced again, so this is redone once after start and then in standby."""
        if self.cmd_sub is not None:
            self.destroy_subscription(self.cmd_sub)
        self.cmd_sub = self.create_subscription(String, f'{self.ns}/explore/command', self.on_command, 10,
                                                callback_group=self.control)
        self.t_cmd_sub, self.cmd_resubs = time.time(), getattr(self, 'cmd_resubs', -1) + 1

    def subscribe_imu(self):
        """(Re)create the IMU subscription: the zenoh route to it can be lost like the command's."""
        if self.imu_sub is not None:
            self.destroy_subscription(self.imu_sub)
        self.imu_sub = self.create_subscription(Imu, f'{self.ns}/mavros/imu/data_raw', self.on_imu,
                                                qos_profile_sensor_data)
        self.t_imu_sub = time.monotonic()

    def reset_session(self):
        self.goal = self.wp = None                # goal (frontier, ENU) and current waypoint (ENU)
        self.t_wp = self.t_sent = 0.0
        self.dropped, self.visited, self.log = [], [], []
        self.homing, self.driven0 = False, self.driven
        self.d_sent = self.best_d = self.t_best = 0.0
        self.recoveries, self.stuck_at = 0, []
        self.replans = 0                      # cycles in a row whose tree reached nothing useful
        self.t_replan = 0.0                   # clock() at the latest of them
        self.plan_margin = None
        self.job = None                       # (request, future) of the plan in progress or not yet used
        self.wp_axle = None                   # rear-axle pose (x, y, heading) the current leg ends at
        self.active_arc, self.holding = None, None
        self.ahead_k = self.arrived_k = -1    # the leg last planned ahead of, and the leg last arrived at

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
        stamp = self.stamp(m)
        acc = (a.x, a.y, a.z)
        if (self.imu_stamp is not None and stamp <= self.imu_stamp) or not all(map(math.isfinite, acc)):
            return
        self.acc = (self.acc + [acc])[-100:]
        self.imu_stamp, self.t_imu = stamp, time.monotonic()

    def imu_fresh(self):
        return time.monotonic() - self.t_imu < self.imu_timeout and len(self.acc) >= 20

    def tilt_deg(self):
        """Body tilt from vertical (deg) from the accelerometer's mean over its last 0.5 s; None if stale."""
        if not self.imu_fresh():
            return None
        a = np.mean(self.acc[-50:], axis=0)
        n = float(np.linalg.norm(a))
        return math.degrees(math.acos(max(-1.0, min(1.0, a[2] / n)))) if n > 1.0 else None

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def motion_fault(self):
        if time.monotonic() - self.t_pose > self.pose_stale_s:
            return 'SLAM pose stopped advancing'
        tilt = self.tilt_deg()
        if tilt is None:
            return 'IMU unavailable'
        if tilt > self.tipped_deg:
            return 'rover tilted beyond its limit'
        # a leg is at most step_m long and was checked end to end on a fresh map when it was sent; the mapper
        # publishes nothing while it has three keyframes queued, 10-15 s at a time when the rover moves (a dead
        # mapper also stops the pose, which holds within pose_stale_s), and holding at map_stale_s stopped every leg part-way
        active = self.state in ('driving', 'homing') and self.active_arc is not None
        limit = self.map_leg_stale_s if active else self.map_stale_s
        if (self.map_stamp is None or time.monotonic() - self.t_map > limit
                or self.sim_t - self.map_stamp > limit):
            return 'integrated ground map stopped advancing'
        return None

    def tilt_round(self):
        t = self.tilt_deg()
        return None if t is None else round(t, 1)

    def attitude_guard(self):
        """Stop a session that has lost the IMU (hold at once, end it after imu_fault_s) or has tipped over.
        True while it must not plan or drive."""
        if self.state not in ('idle', 'driving', 'homing'):
            self.t_imu_lost = None
            return False
        if not self.imu_fresh():
            now = time.time()
            if self.t_imu_lost is None:
                self.t_imu_lost = now
                self.get_logger().error(f'no IMU on mavros/imu/data_raw for {self.imu_timeout:.0f} s: holding '
                                        '(the map is not levelled and the rover cannot tell it is tipping)')
                self.pause_motion('IMU lost')
            elif now - self.t_imu_lost > self.imu_fault_s:
                self.finish(f'IMU lost for {now - self.t_imu_lost:.0f} s: not driving blind')
            elif now - self.t_imu_lost > 3.0 and time.monotonic() - self.t_imu_sub > 5.0:
                self.subscribe_imu()
            return True
        if self.t_imu_lost is not None:
            self.get_logger().info(f'IMU back after {time.time() - self.t_imu_lost:.1f} s')
            self.t_imu_lost = None
        tilt = self.tilt_deg()
        if tilt is not None and tilt > self.tipped_deg:
            self.get_logger().error(f'tipped over: body {tilt:.0f} deg from vertical; stopping')
            self.finish(f'tipped over ({tilt:.0f} deg from vertical)')
            return True
        return False

    def leg_speed(self, arc):
        """(speed m/s, why) for the checked command arc: slow where the worst margin along it is under
        slow_margin_deg or most of it is on ground the map has not seen."""
        if self.live_tree.terrain is None:
            return self.cruise_speed, 'no terrain map'
        distance = float(np.linalg.norm(np.diff(arc[:, :2], axis=0), axis=1).sum())
        m = self.margins(arc, self.live_tree.terrain)
        known = np.isfinite(m) | np.isneginf(m)
        worst = math.degrees(float(m[known].min())) if known.any() else None
        if worst is not None and worst < self.slow_margin:
            return self.slow_speed, f'margin {worst:.0f} deg within {distance:.0f} m'
        if known.mean() < 0.5:
            return self.slow_speed, f'{100 * (1 - known.mean()):.0f}% of the leg on unseen ground'
        return self.cruise_speed, f'margin {worst:.0f} deg' if worst is not None else 'flat'

    def publish_speed(self):
        active = self.state in ('driving', 'homing', 'idle')
        self.speed_pub.publish(String(data=json.dumps({'session': self.session, 'speed_mps': self.speed_cmd if active else None,
                                                       'why': self.speed_why if active else 'not driving'})))

    def on_pose(self, m):
        t = self.stamp(m)
        if self.sim_t is not None and t < self.sim_t - 2.0:
            self.get_logger().warning(f'sim time went back {self.sim_t - t:.0f} s (simulation reset); exiting to start fresh')
            os._exit(3)
        xy = (m.pose.position.x, m.pose.position.y)
        q = m.pose.orientation
        if ((self.sim_t is not None and t <= self.sim_t)
                or not all(math.isfinite(v) for v in (*xy, q.w, q.x, q.y, q.z))):
            return
        self.sim_t, self.t_pose = t, time.monotonic()
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.last_xy is not None:
            self.driven += math.dist(xy, self.last_xy)
        self.pose, self.last_xy = xy, xy
        if self.trail_anchor is None or math.dist(xy, self.trail_anchor) >= 1.0:
            self.trail_anchor = xy
            self.trail.append((t, xy))
            if len(self.trail) > 5000:
                del self.trail[:1000]

    def on_event(self, m):
        try:
            ev = json.loads(m.data)
        except ValueError:
            return
        if ev.get('type') == 'held':
            if self.holding and ev.get('hold_id') == self.holding[0]:
                self.holding = None
            return
        if self.state not in ('driving', 'homing') or ev.get('target_id') != self.tid():
            return
        if ev.get('type') == 'arrived':
            self.arrived()
        elif ev.get('type') == 'failed':
            self.get_logger().warning(f"waypoint failed: {ev.get('reason')}; dropping goal")
            self.pause_motion('waypoint failed')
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
            self.max_r = max(self.max_r, math.dist(self.target, self.home) + 10.0)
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

    def pause_motion(self, reason):
        """Invalidate the checked leg and wait for confirmation before replacing it."""
        self.job = self.active_arc = None
        if self.state not in ('driving', 'homing'):
            return
        self.homing = self.homing or self.state == 'homing'
        self.state = 'idle'
        self.hold_id += 1
        tag = f'{self.session or self.base}-{self.hold_id}'
        self.holding = (tag, time.monotonic(), reason)
        self.t_hold = 0.
        self.check_hold()

    def check_hold(self):
        if self.holding is None:
            return False
        tag, started, reason = self.holding
        now = time.monotonic()
        if not self.require_hold_ack and now - started >= 1.5:
            self.holding = None
            return False
        if now - started > 8.:
            self.finish(f'hold not acknowledged: {reason}')
            return True
        if now - self.t_hold >= 1.:
            self.t_hold = now
            self.hold(f'[hold:{tag}] {reason}')  # supervisor forwards reason unchanged
        return True

    def leg_path(self):
        """The checked arc as the points the vehicle origin passes, [[n, e], ...] about 0.25 m apart, for the
        executor to steer along: PX4's offboard position mode heads straight for whatever point it is given,
        so given only the waypoint it cuts every curve and leaves the corridor that was checked."""
        arc = self.active_arc
        if arc is None or len(arc) < 2:
            return None
        spacing = float(np.median(np.linalg.norm(np.diff(arc[:, :2], axis=0), axis=1)))
        step = max(1, int(round(0.25 / max(spacing, 0.02))))
        keep = np.r_[np.arange(0, len(arc) - 1, step), len(arc) - 1]
        c, s = np.cos(arc[keep, 2]), np.sin(arc[keep, 2])
        e, n = arc[keep, 0] - self.axle * c, arc[keep, 1] - self.axle * s
        if not (np.isfinite(e).all() and np.isfinite(n).all()):
            return None
        return [[round(float(a), 2), round(float(b), 2)] for a, b in zip(n, e)]

    def lease(self):
        doc = {'target_id': self.tid(), 'issued': time.time()}
        # with every lease, so the executor has the path before it accepts the leg and after a lost message
        path = self.leg_path() if self.state in ('driving', 'homing') else None
        if path is not None:
            doc['path'] = path
        self.lease_pub.publish(String(data=json.dumps(doc)))

    def send(self, xy, repeat=False):
        if self.holding is not None or self.motion_fault() is not None:
            return False
        if not repeat:
            self.k += 1
            self.t_wp = self.t_best = self.clock()
            self.d_sent = self.best_d = math.dist(self.pose, xy) if self.pose else 0.0
        cmd = {'type': 'goto', 'target_id': self.tid(), 'cycle': self.base + self.k, 'new_mission': self.k == 1,
               'n': round(xy[1], 2), 'e': round(xy[0], 2), 'arrive_radius_m': 2.0}
        if repeat:
            cmd['repeat'] = True
        self.lease()
        self.command(cmd)
        self.t_sent = time.time()
        return True

    def arrived(self):
        self.arrived_k = self.k
        self.active_arc = None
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
            if self.dropped and not self.visited and self.driven - self.driven0 < 1.0:
                result = f'could not leave the start: no safe leg to any of {len(self.dropped)} frontiers'
        if hold:
            self.hold(f'{self.mode} done: {result}')
        self.job = self.active_arc = self.holding = None
        self.state, self.t_done, self.result = 'done', time.time(), result
        el = self.clock() - self.t0 if self.t0 is not None else 0.0
        self.get_logger().info(f'{self.mode} done ({result}) after {el:.0f} s, {self.driven - self.driven0:.0f} m; '
                               f'{len(self.visited)} frontiers visited, {len(self.dropped)} dropped; map save -> {self.save_dir}')

    # ---------------- planning
    def refresh_map(self):
        g, e = self.grid, self.elev
        if g is None or (self.use_terrain and e is None):
            return
        stamp = self.stamp(g)
        if (stamp <= 0 or (self.map_stamp is not None and (stamp < self.map_stamp
                or stamp == self.map_stamp and self.map_radius == self.max_r))
                or (self.use_terrain and (self.stamp(e) != stamp or e.header.frame_id != g.header.frame_id))):
            return
        data = self.cost_grid(g, e, stamp)
        if data is not None:
            if self.map_stamp != stamp:
                self.t_map = time.monotonic()
            self.map_stamp, self.map_radius, self.map_data = stamp, self.max_r, data
            clearance, unknown, org, elev, void = data
            terrain = Terrain(elev, org, RES, **self.terrain_kw, stride=1, void=void) if elev is not None else None
            self.live_tree = RRTStarCar(clearance, org, RES, self.fp, self.turn_r, unknown=unknown, ds=0.25,
                                        max_nodes=1, terrain=terrain)

    def cost_grid(self, g, e, stamp):
        w, h, r0 = g.info.width, g.info.height, g.info.resolution
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        v = np.array(g.data, np.int16).reshape(h, w)
        if not math.isfinite(r0) or r0 <= 0:
            return None
        f = int(round(RES / r0))
        if f < 1 or not math.isclose(f * r0, RES, abs_tol=1e-5):
            return None
        H, W = h // f, w // f
        v = v[:H * f, :W * f].reshape(H, f, W, f)
        occ = (v >= 65).any(axis=(1, 3))
        seen_occ = occ.copy()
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
        occ |= np.hypot(cx - self.home[0], cy - self.home[1]) > self.max_r + 10.0
        # cell centre to the nearest obstacle cell's edge
        org = ox, oy
        raw = self.raw_elevation(e, h, w, H, W, f) if self.use_terrain else None
        if self.use_terrain and (raw is None or not np.isfinite(raw).any()):
            return None
        void = None
        if raw is not None:
            observers = [p for t, p in self.trail if t <= stamp]
            self.trail = [(t, p) for t, p in self.trail if t > stamp]
            void = self.evidence.update(raw, org, RES, observers, seen_occ)
            if void.any():
                void = ndimage.distance_transform_edt(~void) * RES <= .5
        elev = self.elevation(raw, void) if raw is not None else None
        if self.boundary is not None:
            key = org, H, W
            if self.boundary_grid is None or self.boundary_grid[0] != key:
                self.boundary_grid = key, self.boundary.sample(cx, cy) < self.edge_buffer
            static = self.boundary_grid[1]
            void = static if void is None else void | static
            occ |= static
        return (np.maximum(ndimage.distance_transform_edt(~occ) * RES - RES / 2, 0.0), unknown, (ox, oy), elev,
                void)

    @staticmethod
    def raw_elevation(m, h, w, H, W, f):
        if (m is None or (m.height, m.width) != (h, w) or m.encoding != '32FC1'
                or m.step != 4 * w or len(m.data) != 4 * w * h):
            return None
        e = np.frombuffer(bytes(m.data), '>f4' if m.is_bigendian else '<f4').reshape(h, w).astype(float)
        if f > 1:
            cells = e[:H * f, :W * f].reshape(H, f, W, f)
            e = np.where(np.isfinite(cells), cells, np.inf).min(axis=(1, 3))
        e[~np.isfinite(e)] = np.nan
        return e

    def elevation(self, raw, void):
        """map/elevation on the planning grid, gaps up to 1 m filled from the highest known cell within 1 m (the
        lidar's rings leave stripes between them at range, and the gap behind a crest is the crest's far side:
        filling it from the low side made a mound read as a plain), median-filtered over elevation_median_m and
        blurred by elevation_blur_m; None without one."""
        e = raw.copy()
        gap = ~np.isfinite(e)
        if gap.all():
            return e
        ii = jj = None
        if gap.any():
            d, (ii, jj) = ndimage.distance_transform_edt(gap, return_indices=True)
            fill = gap & (d * RES <= 1.0)
            if void is not None:
                fill &= ~void
            r = int(round(1.0 / RES))
            disk = np.hypot(*np.mgrid[-r:r + 1, -r:r + 1]) <= r
            e[fill] = ndimage.grey_dilation(np.where(gap, -np.inf, e), footprint=disk)[fill]
        known = np.isfinite(e)
        full = np.where(known, e, e[ii, jj]) if ii is not None else e.copy()   # the filters must not see NaN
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
            if f['cells'] < self.min_cells or math.dist(c, self.home) > self.max_r:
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

    def approach(self, clearance, org, c, r, frm):
        """A free point r from c (an object's centre), the nearest to frm; c itself if none is free."""
        best = None
        for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
            p = (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
            i, j = int((p[1] - org[1]) / RES), int((p[0] - org[0]) / RES)
            if not (0 <= i < clearance.shape[0] and 0 <= j < clearance.shape[1]) or clearance[i, j] < 1.0:
                continue
            d = math.dist(p, frm)
            if best is None or d < best[0]:
                best = (d, p)
        return best[1] if best else c

    def plan(self, clearance, unknown, org, targets, elev, q, void=None):
        """(tree, stats, terrain) grown from the request's start pose."""
        t0 = time.time()
        terrain, gpu, t_ter = None, False, 0.0
        if elev is not None:
            # the same map (these very arrays): keep the GPU margin table (precompute is ~100-500 ms). Held
            # by reference and compared with `is`: an id() can come back on the next map's arrays
            src = self._plan_terrain_src
            if self._plan_terrain is not None and src[0] is elev and src[1] is void and src[2] == org:
                terrain, gpu = self._plan_terrain, self._plan_terrain.table is not None
            else:
                terrain = Terrain(elev, org, RES, **self.terrain_kw, void=void)
                gpu = terrain.precompute((-1.0 / self.turn_r, 0.0, 1.0 / self.turn_r))
                t_ter = time.time() - t0
                self._plan_terrain, self._plan_terrain_src = terrain, (elev, void, org)
        # the tip-over margin the rover stands at now, from the accelerometer (not where a plan ahead starts)
        m0 = terrain.margin_for_up(q['acc']) if terrain is not None and q['acc'] is not None else None
        kw = dict(unknown=unknown, step=self.rrt_step, unknown_cost=1.5, max_nodes=self.rrt_samples + 1,
                  ds=0.25, terrain=terrain, terrain_cost=self.terrain_cost)

        def make(seed):
            tr = RRTStarCar(clearance, org, RES, self.fp, self.turn_r, seed=seed, **kw)
            # a goal is only where this leg aims; the waypoint actually driven to is held to exit_unknown
            # (next_waypoint), and stricter here ruled out two frontiers in three, all at the edge of the seen
            tr.stop_unknown = self.exit_unknown
            return tr

        def grow(tr):
            return tr.grow(q['start'], q['yaw'], targets, self.rrt_samples, self.rrt_bias, start_skip=q['escape'],
                           start_margin=m0, time_limit=self.rrt_time, time_cap=self.rrt_cap,
                           patience=self.rrt_patience, polish_s=self.rrt_polish)

        trees, n_trees = None, 1
        if self.rrt_trees > 1 and targets:
            seeds = [int(s) for s in np.random.default_rng().integers(0, 2 ** 62, self.rrt_trees)]
            trees = self.grow_forked(make, grow, seeds)
        if trees is None:
            tree = grow(make(None))
        else:
            goals, n_trees = np.asarray(targets, float).reshape(-1, 2), len(trees)

            def score(tr):
                g = tr.goal_costs(goals, 6.0)
                hit = np.isfinite(g)
                # prefer any tree that reached a target, then the cheapest total among those reached
                return (int(hit.sum()), -float(g[hit].sum()) if hit.any() else 0.0, tr.n)

            tree = max(trees, key=score)
        stats = {'nodes': tree.n, 'edge_checks': tree.checks, 'plan_ms': round(1000 * (time.time() - t0)),
                 'stop': tree.stop, 'ahead': q['ahead'], 'trees': n_trees,
                 'terrain': 'gpu' if gpu else ('cpu' if terrain else 'off'), 'terrain_ms': round(1000 * t_ter),
                 'imu_margin_deg': None if m0 is None else round(math.degrees(m0), 1)}
        return tree, stats, terrain

    FORK_SLACK_S = 10.0

    def grow_forked(self, make, grow, seeds):
        """One tree per seed, each in its own forked process (Python threads share one core: four
        threaded trees grew a quarter of the nodes one tree did). The maps and the margin table reach the
        workers copy-on-write; only the grown trees come back. None if the workers fail."""
        ctx, jobs = mp.get_context('fork'), []
        # every tree stops by time_cap; a worker past that is wedged (forked mid-lock), not slow
        deadline = time.time() + (self.rrt_cap if self.rrt_cap > 0 else 30.0) + self.FORK_SLACK_S
        try:
            with warnings.catch_warnings():
                # forking a threaded process: the workers run numpy only (no ROS, no CUDA, no logging)
                warnings.simplefilter('ignore', DeprecationWarning)
                for s in seeds:
                    r, w = ctx.Pipe(duplex=False)
                    p = ctx.Process(target=_grow_one, args=(w, make, grow, s), daemon=True)
                    p.start()
                    w.close()
                    jobs.append((p, r))
            grown = []
            for p, r in jobs:
                if not r.poll(max(0.0, deadline - time.time())):
                    raise TimeoutError('worker overran its time cap')
                ok, got = r.recv()
                if not ok:
                    raise RuntimeError(got)
                grown.append(got)
        except Exception as e:
            self.get_logger().error(f'forked RRT* failed ({e!r}); growing one tree here')
            return None
        finally:
            for p, r in jobs:
                r.close()
                if p.is_alive():
                    p.kill()
                p.join(1.0)
        return [make(s).adopt(g) for s, g in zip(seeds, grown)]

    def tip_state(self):
        """(margin, pitch, roll) in degrees where the rover stands, from the map; None if unknown."""
        if self.terrain is None or self.pose is None:
            return None
        start, yaw = self.axle_pose()
        return self.terrain.state_at((start[0], start[1], yaw))

    def plan_margin_deg(self, dense):
        """Smallest tip-over margin along the planned curve (degrees), or None."""
        if self.terrain is None:
            return None
        m = self.margins(dense)
        m = m[np.isfinite(m) | np.isneginf(m)]
        if not len(m):
            return None
        return round(math.degrees(float(m.min())), 1) if np.isfinite(m.min()) else float('-inf')

    def margins(self, dense, t=None):
        """Tip-over margin per pose of a curve (radians; NaN unknown ground, -inf a pitch or belly hazard)."""
        t = t or self.terrain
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
        m[t.in_void(dense)] = -np.inf
        return m

    def stopping_clear(self, pose, tree):
        samples = stop_fan(pose, self.stop_distance, min(self.turn_r, 2.2)).reshape(-1, 3)
        ter = tree.terrain
        if ter is not None and ter.in_void(samples).any():
            return False
        return (self.boundary is None or
                bool((self.boundary.sample(samples[:, 0], samples[:, 1]) >= self.edge_buffer).all()))

    def current_margin(self, tree):
        if tree.terrain is not None:
            tree.start_margin = tree.terrain.margin_for_up(np.mean(self.acc[-50:], axis=0))

    def next_waypoint(self, dense):
        """Recheck the steerable approach and stopping area on the latest coherent map."""
        tree = self.live_tree
        start, yaw = self.axle_pose()
        if not self.stopping_clear((*start, yaw), tree):
            self.waypoint_rejection = 'current braking corridor intersects a drop-off'
            return None
        self.current_margin(tree)
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(dense[:, :2], axis=0), axis=1))]
        candidates = [len(dense) - 1] if s[-1] <= self.MIN_WP else np.flatnonzero(
            (s <= self.step) & (s >= self.MIN_WP))[::-1][::2]
        rejected = dict(near=0, arc=0, exit=0, braking=0)
        for k in candidates:
            xy = dense[k, :2]
            if math.dist(start, xy) < 1.5:
                rejected['near'] += 1
                continue
            cost, heading, arc = tree.car_edge(start, yaw, xy, self.escape_m)
            if not math.isfinite(cost):
                rejected['arc'] += 1
                continue
            # The executor may acknowledge arrival before the exact waypoint.
            stop_sites = arc[np.r_[np.flatnonzero(np.linalg.norm(arc[:, :2] - xy, axis=1) <= 2.0)[::4],
                                   len(arc) - 1]]
            if not all(tree.loopable_pose(p[:2], p[2], self.exit_unknown) for p in stop_sites):
                rejected['exit'] += 1
                continue
            if not all(self.stopping_clear(p, tree) for p in stop_sites):
                rejected['braking'] += 1
                continue
            self.waypoint_rejection = ''
            return (xy[0], xy[1], heading), arc
        self.waypoint_rejection = f'{len(candidates)} candidates: ' + ', '.join(
            f'{key}={value}' for key, value in rejected.items())
        return None

    def monitor_arc(self):
        """The executor steers along the checked arc; hold only if the axle has left that corridor.

        Heading alone is not enough: an Ackermann rover on the path lags the path tangent by tens of
        degrees into a turn (PX4's yaw loop), and that used to stop every curved leg within a second
        while the cross-track was still centimetres."""
        if self.active_arc is None:
            return 'no checked arc for active waypoint'
        arc, tree = self.active_arc, self.live_tree
        xy, yaw = self.axle_pose()
        distances = np.linalg.norm(arc[:, :2] - xy, axis=1)
        k = int(np.argmin(distances))
        if distances[k] > self.track_error:
            return 'left the checked waypoint corridor'
        if not self.stopping_clear((*xy, yaw), tree):
            return 'drop-off in braking corridor'
        self.current_margin(tree)
        travelled = float(np.linalg.norm(np.diff(arc[:k + 1, :2], axis=0), axis=1).sum())
        if not tree.clear_at(arc[k:], max(0., self.escape_m - travelled)):
            return 'active waypoint is no longer clear on the current map'
        return None

    MIN_WP = 5.0
    BOXED_IN = 20                                     # tree nodes under which the rover could not get out

    def choose(self, tree, cands):
        """(best (score, frontier, node, cost, cells) or None, frontiers already as close as they get,
        what was decided about each frontier: [{c, cells, status, cost, score}] for the HUD)."""
        best, seen, why = None, [], []
        for c, cells in cands:
            row = {'c': [round(float(c[0]), 2), round(float(c[1]), 2)], 'cells': int(cells)}
            why.append(row)
            cost, node = tree.cost_near(c, 3.0)
            if node < 0:
                row['status'] = 'unreached'
                continue
            if cost < 2.5:                            # already at the closest reachable point: seen what can be seen
                seen.append(c)
                row['status'] = 'seen'
                continue
            cost, node = tree.cost_near_safe(c, 4.0)  # and somewhere it can turn round and leave
            if node < 0:
                row['status'] = 'no safe stop'
                continue
            if cost < 2.5:                            # that place is where it stands: a 0 m leg, the same pick again
                seen.append(c)
                row['status'] = 'seen'
                continue
            score = cells * math.exp(-cost / self.lam)
            if self.goal and math.dist(c, self.goal) < 4.0:
                score *= 1.5                          # hysteresis: keep the current goal unless clearly beaten
            row.update(status='scored', cost=round(float(cost), 1), score=round(float(score), 1))
            if best is None or score > best[0]:
                best = (score, c, node, cost, cells)
        if best is not None:
            for row in why:
                if row.get('score') == round(float(best[0]), 1) and row['c'] == [round(float(best[1][0]), 2), round(float(best[1][1]), 2)]:
                    row['status'] = 'chosen'
        return best, seen, why

    @staticmethod
    def tree_lines(tree):
        """Each node's edge from its parent as driven (arc then straight): [(k, [[x, y], ...])]."""
        out = []
        for k in range(1, tree.n):
            p = tree.parent[k]
            cs = cs_path(tree.P[p], tree.H[p], tree.P[k], tree.R)
            if cs is None:
                continue
            out.append((k, [[round(float(a[0]), 2), round(float(a[1]), 2)] for a in cs_poses(tree.P[p], tree.H[p], cs, tree.R, 0.75)]))
        return out

    def tree_msg(self, lines):
        m = Marker()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'rrt_star', 0, Marker.LINE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 0.3, 0.8, 1.0, 0.5
        for _, pts in lines:
            for a, b in zip(pts, pts[1:]):
                m.points += [Point(x=a[0], y=a[1], z=0.1), Point(x=b[0], y=b[1], z=0.1)]
        return m

    def debug_msg(self, q, r, lines, dense=None):
        """What one planning cycle saw and chose, for the HUD (<ns>/explore/debug, JSON): the tree's edges
        with their cost-to-come, the samples that did not join it and why, the verdict on every frontier,
        and the leg taken (base_link points, as path_msg)."""
        tree, st = r['tree'], r['stats']
        doc = {'t': round(time.time(), 2), 'session': q['session'], 'kind': r['kind'], 'ahead': q['ahead'],
               'homing': bool(r.get('homing', q['homing'])), 'stop': st.get('stop'), 'nodes': st.get('nodes'),
               'plan_ms': st.get('plan_ms'), 'root': [round(v, 2) for v in (*q['start'], q['yaw'])],
               'edges': [pts for _, pts in lines], 'edge_cost': [round(float(tree.cost[k]), 1) for k, _ in lines],
               'rejected': [[round(x, 2), round(y, 2), w] for x, y, w in getattr(tree, 'rejected', [])],
               'n_rejected': getattr(tree, 'n_rejected', {}), 'choices': r.get('choices', []),
               'msg': r.get('msg') or r.get('result') or ''}
        if r['kind'] == 'go':
            g = r['goal']
            doc.update(goal=[round(float(g[0]), 2), round(float(g[1]), 2)], cost=round(float(r['cost']), 1),
                       where=r['where'] if r['homing'] else 'frontier', waypoint=[round(float(v), 2) for v in self.wp],
                       path=[[round(float(v), 2) for v in self.to_base((x, y), h)] for x, y, h in dense[::2]])
        return String(data=json.dumps(doc))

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
                            'size_m': [o['length'], o['width'], o['height']], 'p_exists': o.get('p_exists'),
                            **({'state': o['state']} if 'state' in o else {}),
                            **({'trunk_r_m': o['trunk']['r']} if o.get('trunk') else {})} for o in objs],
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
                f"{o['id']} {o['category']}{' (tentative)' if o.get('state') == 'tentative' else ''} at ({o['e']:.1f} E, {o['n']:.1f} N), "
                f"{o['size_m'][0]:.1f} x {o['size_m'][1]:.1f} m, {o['size_m'][2]:.1f} m tall"
                + (f", trunk {200 * o['trunk_r_m']:.0f} cm across" if 'trunk_r_m' in o else '') for o in s['objects'])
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
                  'planning': self.job is not None and not self.job[1].done(),
                  'tip_margin_min_deg': round(math.degrees(self.terrain_kw['margin_min']), 1),
                  'tip_now': self.tip_now, 'plan_tip_margin_deg': self.plan_margin,
                  'speed_mps': self.speed_cmd, 'speed_why': self.speed_why,
                  'imu_age_s': round(time.monotonic() - self.t_imu, 1) if self.t_imu else None,
                  'tilt_deg': self.tilt_round()}
        self.status_pub.publish(String(data=json.dumps(status)))
        self.publish_speed()                          # the governor falls back to cruise speed when this stops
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
        self.refresh_map()
        if self.check_hold():
            return
        if self.attitude_guard():
            return
        fault = self.motion_fault()
        if fault is not None:
            if fault != self.stale_reason:
                self.get_logger().warning(f'{fault}: holding until inputs recover')
            self.stale_reason = fault
            self.pause_motion(fault)
            return
        self.stale_reason = None
        if self.state in ('driving', 'homing'):
            fault = self.monitor_arc()
            if fault:
                self.get_logger().warning(f'{fault}: holding')
                self.pause_motion(fault)
                return
            now, d = self.clock(), math.dist(self.pose, self.wp)
            if d < self.best_d - 0.3:
                self.best_d, self.t_best = d, now
            if d > self.d_sent + 4.0:
                self.get_logger().warning(f'running away from the waypoint ({d:.1f} m, sent at {self.d_sent:.1f} m); '
                                          'holding and replanning')
                self.pause_motion('off course')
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
                homing = self.state == 'homing'
                self.pause_motion('stuck')
                if not homing:
                    self.drop_goal()
                return
            if now - self.t_wp > self.wp_timeout:
                self.get_logger().warning('waypoint timed out; dropping goal')
                homing = self.state == 'homing'
                self.pause_motion('waypoint timed out')
                if not homing:
                    self.drop_goal()
            elif time.time() - self.t_sent > 5.0:
                self.send(self.wp, repeat=True)
            else:
                self.lease()
            if self.state in ('driving', 'homing'):
                self.drive_ahead(d)
            return
        if self.job is not None:
            q, fut = self.job
            if not fut.done():
                return                                # planning (the rover waits at its last waypoint)
            self.job = None
            r = self.job_result(fut)
            if r is not None and q['session'] == self.session and (not q['ahead'] or self.ahead_usable(q, r)):
                self.apply(q, r)
                return
        if self.doc.get('keyframes', 0) < 5 or (el < 30 and not self.service):
            return                                    # the first map is still being built
        if self.replans and self.clock() - self.t_replan < self.replan_wait:
            return
        q = self.request()
        if q is not None:
            self.job = (q, self.pool.submit(self.plan_job, q))

    def request(self, ahead=False):
        """What to plan: from the rover now, or (ahead) from the end of the leg it is driving. None when there
        is nothing to plan; then, unless ahead, the session is finished here."""
        el = self.clock() - self.t0
        over = el > self.budget
        end = (lambda result: None) if ahead else self.finish
        if over and self.mode == 'navigate':
            return end('timed out')
        homing = over or self.homing
        cands = [] if homing else self.candidates()
        if not cands:
            homing = True
            if not ahead:
                self.homing = True
        if homing and self.target is None:
            return end('budget spent' if over else 'explored')
        start, yaw = (self.wp_axle[:2], self.wp_axle[2]) if ahead else self.axle_pose()
        if homing and math.dist(self.wp if ahead else self.pose, self.target) < self.arrive_r:
            return end('arrived' if self.mode == 'navigate' else ('budget spent, back home' if over else None))
        return {'session': self.session, 'ahead': ahead, 'k': self.k, 'start': tuple(map(float, start)),
                'yaw': float(yaw), 'base': self.wp if ahead else self.pose, 'homing': homing, 'over': over,
                'cands': cands, 'target': self.target, 'object_id': self.object_id, 'arrive_r': self.arrive_r,
                'mode': self.mode, 'replans': self.replans, 'map': self.map_data,
                'escape': self.ahead_escape_m if ahead else self.escape_m,
                'acc': np.mean(self.acc[-50:], axis=0) if not ahead and self.imu_fresh() else None}

    def job_result(self, fut):
        try:
            return fut.result()
        except Exception as e:                        # a planner bug must not take the explorer down
            self.get_logger().error(f'planning failed: {e!r}')
            return None

    def plan_job(self, q):
        """One planning cycle on the planning thread: reads the latest map messages, changes nothing on self.
        Returns {'kind': 'go' | 'replan' | 'finish', ...} for apply()."""
        clearance, unknown, org, elev, void = q['map']
        T = self.approach(clearance, org, q['target'], q['arrive_r'] - 1.0, q['base']) if q['object_id'] else q['target']
        where = 'home' if q['mode'] == 'explore' else 'target'
        homing, notes = q['homing'], []
        targets = [T] if homing else [c for c, _ in q['cands']]
        tree, stats, terrain = self.plan(clearance, unknown, org, targets, elev, q, void)
        pick, seen, why = (None, [], []) if homing else self.choose(tree, q['cands'])
        out = {'notes': notes, 'seen': seen, 'where': where, 'set_homing': False, 'choices': why}
        if pick is None and not homing and q['replans'] < 3:
            # a tree stunted by one bad pose or a half-built map is no reason to give up on the frontiers
            return {**out, 'kind': 'replan', 'limit': 3, 'tree': tree, 'stats': stats, 'terrain': terrain,
                    'msg': f'no frontier reachable this cycle (tree of {tree.n} nodes)'}
        if pick is None:
            homing, out['set_homing'] = True, True
            if q['target'] is not None and math.dist(q['base'], q['target']) < q['arrive_r']:
                return {**out, 'kind': 'finish', 'tree': tree, 'stats': stats, 'terrain': terrain,
                        'result': 'arrived' if q['mode'] == 'navigate' else None}
            if q['target'] is None:
                # a tree that never left the rover means it is parked where no forward arc gets out
                return {**out, 'kind': 'finish', 'tree': tree, 'stats': stats, 'terrain': terrain,
                        'result': 'explored' if tree.n >= self.BOXED_IN else
                        f'boxed in: no forward way out from here (tree of {tree.n} nodes)'}
            if targets != [T]:
                tree, stats, terrain = self.plan(clearance, unknown, org, [T], elev, q, void)
            # stop where it can turn round and leave: home is often cluttered (pads, the tower), and a
            # rover without reverse parked nose-in at it cannot start the next session
            # measured from the target, as arrival is, so the node it stops at counts as arrived
            cost, node = tree.cost_near_safe(q['target'], max(q['arrive_r'] - 0.5, 1.0))
            if node < 0 and tree.n > 1:
                # the target is past what this tree reached: go to its node nearest it and plan again from there
                d = np.hypot(tree.P[:tree.n, 0] - T[0], tree.P[:tree.n, 1] - T[1])
                for k in np.argsort(d):
                    if d[k] >= math.dist(q['base'], T) - 3.0:
                        break
                    if tree.loopable(int(k)):
                        node, cost = int(k), float(tree.cost[k])
                        notes.append(('info', f'{where} not reached by the tree; heading for its nearest safe node, '
                                              f'{d[k]:.1f} m from {where}'))
                        break
            if node < 0 and q['replans'] < 6:
                return {**out, 'kind': 'replan', 'limit': 6, 'tree': tree, 'stats': stats, 'terrain': terrain,
                        'msg': f'{where} not reachable this cycle (tree of {tree.n} nodes)'}
            if node < 0:
                notes.append(('error', f'{where} unreachable on the map (tree of {tree.n} nodes); holding'))
                return {**out, 'kind': 'finish', 'tree': tree, 'stats': stats, 'terrain': terrain,
                        'result': f'{where} unreachable on the map'}
            goal, cells = T, None
        else:
            _, goal, node, cost, cells = pick
        dense = tree.densify(tree.shortcut(tree.path_poses(node), q['escape']))
        bad = self.unsafe_along(dense, tree, terrain, q['escape'])
        if bad is not None:
            limit = 6 if homing else 3
            if q['replans'] < limit:
                return {**out, 'kind': 'replan', 'limit': limit, 'tree': tree, 'stats': stats, 'terrain': terrain,
                        'msg': f'the leg to {where if homing else "the frontier"} crosses {bad}'}
            notes.append(('error', f'every leg planned crosses {bad}; stopping'))
            return {**out, 'kind': 'finish', 'tree': tree, 'stats': stats, 'terrain': terrain,
                    'result': f'no safe leg: {bad}'}
        return {**out, 'kind': 'go', 'tree': tree, 'stats': stats, 'terrain': terrain, 'homing': homing,
                'goal': goal, 'cost': cost, 'cells': cells, 'dense': dense}

    @staticmethod
    def unsafe_along(dense, tree, terrain, escape):
        """What makes the smoothed, densified leg unsafe (shortcutting can cut across a mound the tree went
        round), or None: the planner's own per-pose test, with the relaxed start zone of the request."""
        if len(dense) < 2 or not tree.footprint_clear(dense, escape):
            return 'an invalid or blocked swept path'
        if terrain is None:
            return None
        ok, _ = terrain.evaluate(dense, int(escape / tree.ds) + 1 if escape > 0 else 0, tree.start_margin)
        if ok.all():
            return None
        k = int(np.flatnonzero(~ok)[0])
        s = float(np.sum(np.hypot(*np.diff(dense[:k + 1, :2], axis=0).T))) if k else 0.0
        return f'a tip hazard {s:.1f} m along it at ({dense[k, 0]:.1f}, {dense[k, 1]:.1f})'

    def ahead_usable(self, q, r):
        """A plan made ahead of the leg q['k'] still fits: the rover got to that leg's end, nothing since
        changed what it was planning for, and it picked a goal not already seen."""
        if r['kind'] != 'go' or q['k'] != self.k or self.arrived_k != q['k'] or self.state != 'idle':
            return False
        if q['homing'] != (self.clock() - self.t0 > self.budget or self.homing):
            return False
        if not r['homing'] and (r['goal'] in self.visited or r['goal'] in self.dropped):
            return False
        return math.dist(self.axle_pose()[0], q['start']) < self.handover_m + 1.0

    def drive_ahead(self, d):
        """Speculate from the end of the leg, but never fabricate an arrival to switch."""
        if (self.job is None and 0 < self.preplan_m and d < self.preplan_m
                and self.ahead_k != self.k and self.wp_axle is not None):
            self.ahead_k = self.k
            q = self.request(ahead=True)
            if q is not None:
                self.job = (q, self.pool.submit(self.plan_job, q))

    def publish_debug(self, q, r, lines, dense=None):
        try:
            self.debug_pub.publish(self.debug_msg(q, r, lines, dense))
        except Exception as e:                        # a view of the plan must not stop the rover acting on it
            self.get_logger().error(f'debug message failed: {e!r}')

    def apply(self, q, r):
        """Act on a plan_job result (tick thread)."""
        for level, msg in r['notes']:
            getattr(self.get_logger(), level)(msg)
        self.visited += [c for c in r['seen'] if c not in self.visited]
        self.plan_stats, self.terrain = r['stats'], r['terrain']
        lines = self.tree_lines(r['tree'])
        self.tree_pub.publish(self.tree_msg(lines))
        if r['set_homing']:
            self.homing = True
        if r['kind'] in ('replan', 'finish'):
            self.publish_debug(q, r, lines)
        if r['kind'] == 'replan':
            self.replans += 1
            self.t_replan = self.clock()
            self.get_logger().warning(f"{r['msg']}; holding and replanning ({self.replans}/{r['limit']})")
            self.hold('replanning')
            return
        if r['kind'] == 'finish':
            self.finish(r['result'])
            return
        dense, homing, goal = r['dense'], r['homing'], r['goal']
        self.refresh_map()
        if self.motion_fault():
            return
        checked = self.next_waypoint(dense)
        if checked is None:
            self.replans += 1
            self.t_replan = self.clock()
            if self.replans > 6:
                self.finish('no clear arc to a waypoint with a safe exit')
                return
            if not homing and self.replans >= 2:
                self.dropped.append(goal)
            self.homing = self.homing or homing
            self.get_logger().warning(f'no clear arc to a waypoint with a safe exit ({self.waypoint_rejection}); holding and '
                                      f'replanning ({self.replans}/6)')
            self.hold('no clear arc')
            return
        w, arc = checked
        self.replans = 0
        self.goal = None if homing else goal
        self.wp_axle = tuple(map(float, w))
        self.wp = self.to_base(w[:2], w[2])
        self.plan_pub.publish(self.path_msg(dense))
        self.publish_debug(q, r, lines, dense)
        self.plan_margin = self.plan_margin_deg(dense)
        self.tip_now = self.tip_state()
        self.active_arc = arc
        self.speed_cmd, self.speed_why = self.leg_speed(arc)
        self.state = 'homing' if homing else 'driving'
        self.publish_speed()
        if not self.send(self.wp):
            self.pause_motion('inputs expired before waypoint dispatch')
            return
        el = self.clock() - self.t0
        what = r['where'] if homing else f"frontier ({goal[0]:.1f}, {goal[1]:.1f}) {r['cells']} cells"
        st = self.plan_stats
        tip = (f', terrain {st["terrain"]} {st["terrain_ms"]} ms, '
               f'tip margin now {st["imu_margin_deg"]} (imu) {self.tip_now} (map) / '
               f'plan min {self.plan_margin} deg') if self.terrain else ''
        self.get_logger().info(f'{what}: RRT* cost {r["cost"]:.1f} m ({st["nodes"]} nodes, '
                               f'{st["plan_ms"]} ms, {st["stop"]}{", planned ahead" if q["ahead"] else ""}{tip}), '
                               f'waypoint ({self.wp[0]:.1f}, {self.wp[1]:.1f}) '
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
    finally:
        n.pool.shutdown(wait=False, cancel_futures=True)


if __name__ == '__main__':
    main()
