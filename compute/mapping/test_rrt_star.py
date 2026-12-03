"""python3 -m unittest test_rrt_star (from compute/mapping)."""
import math
import unittest

import numpy as np
from scipy.ndimage import distance_transform_edt

import rrt_star
from rrt_star import Footprint, RRTStar, RRTStarCar, Terrain, cs_path, cs_poses, wrap

RES = 0.5


def wall_with_door(n=80):
    """40 x 40 m, a wall along x = 20 m with a door for y in [30, 34] m."""
    free = np.ones((n, n), bool)
    free[:, 40:42] = False
    free[60:68, 40:42] = True
    return free


class RRTStarTests(unittest.TestCase):
    def test_path_through_the_door_is_free_and_near_optimal(self):
        t = RRTStar(wall_with_door(), (0.0, 0.0), RES, step=3.0, seed=1).grow((5, 5), targets=[(35, 5)], samples=3000)
        c, k = t.connect((35, 5), 3.0)
        self.assertTrue(math.isfinite(c))
        path = t.shortcut(t.path(k, tail=(35, 5)))
        for a, b in zip(path, path[1:]):
            self.assertTrue(math.isfinite(t.edge(a, b)), (a, b))
        best = math.dist((5, 5), (20.5, 30)) + math.dist((20.5, 30), (35, 5))
        self.assertLess(c, 1.15 * best)
        self.assertLess(sum(math.dist(a, b) for a, b in zip(path, path[1:])), 1.1 * best)

    def test_costs_stay_consistent_after_rewiring(self):
        t = RRTStar(wall_with_door(), (0.0, 0.0), RES, seed=2).grow((5, 5), samples=1500)
        for k in range(1, t.n):
            p = t.parent[k]
            self.assertGreaterEqual(p, 0)
            self.assertAlmostEqual(t.cost[k], t.cost[p] + math.dist(t.P[k], t.P[p]), places=6)

    def test_unreachable_side_has_no_nodes(self):
        free = wall_with_door()
        free[60:68, 40:42] = False
        t = RRTStar(free, (0.0, 0.0), RES, seed=3).grow((5, 5), targets=[(35, 5)], samples=1500)
        self.assertFalse((t.P[:t.n, 0] > 20).any())
        self.assertEqual(t.cost_near((35, 5), 3.0), (math.inf, -1))

    def test_unknown_cells_cost_more(self):
        free = np.ones((40, 40), bool)
        unknown = np.zeros_like(free)
        unknown[:, 20:] = True
        t = RRTStar(free, (0.0, 0.0), RES, unknown=unknown, unknown_cost=2.0)
        self.assertAlmostEqual(t.edge((1, 1), (9, 1)), 8.0)
        self.assertAlmostEqual(t.edge((11, 1), (19, 1)), 16.0)


def clearance(free):
    return distance_transform_edt(free) * RES


EARTH_ROVER = Footprint(-0.55, 1.63, 1.06, margin=0.2)        # rear-axle frame
R = 2.6


class CsPathTests(unittest.TestCase):
    def test_straight_ahead(self):
        L, h, *_ = cs_path((0, 0), 0.0, (5, 0), R)
        self.assertAlmostEqual(L, 5.0)
        self.assertAlmostEqual(h, 0.0)

    def test_quarter_turn(self):
        L, h, *_ = cs_path((0, 0), 0.0, (R, R), R)
        self.assertAlmostEqual(L, R * math.pi / 2)
        self.assertAlmostEqual(h, math.pi / 2)

    def test_point_beside_the_rover_needs_a_loop(self):
        L, h, s, arc, _ = cs_path((0, 0), 0.0, (0.0, 1.0), R)    # inside the left turning circle
        self.assertEqual(s, -1.0)                                 # so it goes round the right one
        self.assertGreater(L, math.pi * R)

    def test_poses_follow_the_curve(self):
        cs = cs_path((0, 0), 0.0, (R, R), R)
        p = cs_poses((0, 0), 0.0, cs, R, 0.1)
        self.assertTrue(np.allclose(np.hypot(p[:, 0], p[:, 1] - R), R, atol=1e-6))
        self.assertAlmostEqual(p[-1, 2], math.pi / 2)


class RRTStarCarTests(unittest.TestCase):
    def check_tree(self, t):
        for k in range(1, t.n):
            p = t.parent[k]
            c, h, poses = t.car_edge(t.P[p], t.H[p], t.P[k], 0.3 if p == 0 else 0.0)
            self.assertTrue(math.isfinite(c), k)
            self.assertAlmostEqual(wrap(h - t.H[k]), 0.0, places=6)
            self.assertAlmostEqual(t.cost[k], t.cost[p] + c, places=6)

    def test_corridor_narrower_than_the_body_is_blocked(self):
        free = np.ones((60, 120), bool)                       # 30 x 60 m, wall at x = 30 with a slot
        free[:, 60:62] = False
        free[28:30, 60:62] = True                             # 1.0 m slot: the 1.06 m rover cannot pass
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=4).grow((10, 15), 0.0, targets=[(50, 15)], samples=2500)
        self.assertFalse((t.P[:t.n, 0] > 31).any())
        free[24:34, 60:62] = True                             # 5 m door
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=4).grow((10, 15), 0.0, targets=[(50, 15)], samples=2500)
        self.assertTrue(math.isfinite(t.connect((50, 15), 4.0)[0]))
        self.check_tree(t)

    def test_cannot_turn_round_in_a_narrow_dead_end(self):
        free = np.zeros((40, 120), bool)                      # 20 x 60 m
        free[14:26, 2:118] = True                             # 6 m wide lane, closed both ends
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=5).grow((20, 10), 0.0, targets=[(10, 10)], samples=2500)
        self.assertFalse(math.isfinite(t.connect((10, 10), 1.0)[0]))   # behind the rover: needs a U-turn
        self.assertTrue(math.isfinite(t.connect((45, 10), 2.0)[0]))
        self.check_tree(t)
        free[2:38, 2:118] = True                              # 18 m wide: room to turn
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=5).grow((20, 10), 0.0, targets=[(10, 10)], samples=3000)
        c, k = t.connect((10, 10), 2.0)
        self.assertTrue(math.isfinite(c))
        self.assertGreater(c, math.pi * R)                    # it had to drive a loop
        self.check_tree(t)

    def test_only_poses_with_room_to_turn_round_are_safe(self):
        free = np.zeros((40, 120), bool)
        free[14:26, 2:60] = True                              # 6 m lane...
        free[2:38, 60:118] = True                             # ...opening into an 18 m yard
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=7).grow((5, 10), 0.0, targets=[(45, 10)], samples=2500)
        lane = [k for k in range(t.n) if t.P[k, 0] < 25]
        yard = [k for k in range(t.n) if 36 < t.P[k, 0] < 52 and 5 < t.P[k, 1] < 15]
        self.assertTrue(lane and yard)
        self.assertFalse(any(t.loopable(k) for k in lane))
        self.assertTrue(any(t.loopable(k) for k in yard))
        self.assertEqual(t.cost_near_safe((10, 10), 3.0), (math.inf, -1))

    def test_nose_is_checked_not_just_the_axle(self):
        free = np.ones((40, 40), bool)
        free[:, 26:] = False                                  # wall at x = 13 m
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R)
        self.assertTrue(math.isfinite(t.car_edge((5, 10), 0.0, (10, 10))[0]))
        self.assertFalse(math.isfinite(t.car_edge((5, 10), 0.0, (12, 10))[0]))   # axle clear, nose in the wall

    def test_shortcut_path_is_drivable(self):
        free = np.ones((60, 120), bool)
        free[:, 60:62] = False
        free[24:34, 60:62] = True
        t = RRTStarCar(clearance(free), (0, 0), RES, EARTH_ROVER, R, seed=6).grow((10, 15), 0.0, targets=[(50, 15)], samples=2500)
        c, k = t.connect((50, 15), 4.0)
        poses = t.shortcut(t.path_poses(k, tail=(50, 15)))
        for a, b in zip(poses, poses[1:]):
            c, h, _ = t.car_edge(a[:2], a[2], b[:2], 0.3 if a is poses[0] else 0.0)
            self.assertTrue(math.isfinite(c), (a, b))
            self.assertAlmostEqual(wrap(h - b[2]), 0.0, places=6)
        dense = t.densify(poses)
        self.assertTrue(t.clear_at(dense, 0.3))


# the Earth Rover trike about its rear axle: nose wheel 1.30 m ahead, outer rear wheels 0.47 m out,
# CoG 0.48 m ahead of the axle and 0.45 m up, spine 0.53 m above the ground
TRIKE = dict(contacts=[(1.30, 0.0), (0.0, 0.47), (0.0, -0.47)], cog=(0.48, 0.45),
             belly=(0.0, 0.4, 0.8, 1.2), belly_z=0.53, speed=1.2)
RT = 0.25
FLAT_MARGIN = math.atan(abs(-0.82 * 0.47) / math.hypot(1.30, 0.47) / 0.45)   # about the nose-to-rear-wheel edge


def plane(nx, ny, sx=0.0, sy=0.0):
    """Elevation nx x ny cells (RT) of the plane z = tan(sx) x + tan(sy) y."""
    yy, xx = np.mgrid[0:ny, 0:nx]
    return math.tan(sx) * (xx + 0.5) * RT + math.tan(sy) * (yy + 0.5) * RT


class TerrainTests(unittest.TestCase):
    def margin(self, elev, pose, kappa=0.0):
        t = Terrain(elev, (0, 0), RT, **TRIKE)
        p = np.array([pose], float)
        cx, cy = t.world_contacts(p)
        m, pitch, roll, gap = t.attitude(p, np.array([kappa]), t.height(cx, cy))
        return math.degrees(m[0]), math.degrees(pitch[0]), math.degrees(roll[0]), gap[0]

    def test_flat_ground_margin_is_the_support_triangle(self):
        m, pitch, roll, gap = self.margin(plane(40, 40), (5, 5, 0.3))
        self.assertAlmostEqual(m, math.degrees(FLAT_MARGIN), places=1)
        self.assertAlmostEqual(pitch, 0.0, places=6)
        self.assertAlmostEqual(roll, 0.0, places=6)
        self.assertAlmostEqual(gap, 0.53, places=6)

    def test_margin_from_measured_up_matches_the_map(self):
        t = Terrain(plane(40, 40, 0.0, math.radians(10)), (0, 0), RT, **TRIKE)
        self.assertAlmostEqual(t.margin_for_up([0, 0, 9.81]), t.margin_flat, places=6)
        # heading east on a slope rising to the north: the body's left (+y) side is uphill, so world up
        # leans toward it in the body frame
        s = math.sin(math.radians(10))
        up = [0.0, s, math.cos(math.radians(10))]
        self.assertAlmostEqual(math.degrees(t.margin_for_up(up)), math.degrees(t.margin_at((5, 5, 0.0))), places=3)

    def test_escape_min_caps_what_the_first_poses_need(self):
        t = Terrain(plane(40, 40, 0.0, math.radians(14)), (0, 0), RT, **TRIKE, margin_min=math.radians(20), stride=1)
        poses = np.array([(5.0 + 0.25 * k, 5.0, 0.0) for k in range(8)])
        m = math.degrees(t.margin_at((5, 5, 0.0)))
        self.assertTrue(12 < m < 20)
        self.assertFalse(t.evaluate(poses)[0].any())
        start = math.radians(30)                                  # the IMU says the rover stands well
        self.assertFalse(t.evaluate(poses, escape_n=8, start=start)[0].all())
        t.escape_min = math.radians(12)
        self.assertTrue(t.evaluate(poses, escape_n=8, start=start)[0].all())

    def test_side_slope_and_turning_cost_margin(self):
        flat = math.degrees(FLAT_MARGIN)
        m, _, roll, _ = self.margin(plane(40, 40, sy=math.radians(10)), (5, 5, 0.0))   # left side up
        self.assertAlmostEqual(roll, 10.0, delta=0.3)
        self.assertTrue(flat - 10.1 < m < flat - 5.0, m)
        turn, _, _, _ = self.margin(plane(40, 40), (5, 5, 0.0), kappa=-1 / 2.6)        # right turn at 1.2 m/s
        lat = math.degrees(math.atan(1.2 ** 2 / 2.6 / 9.81))
        self.assertTrue(flat - lat - 0.1 < turn < flat - 0.3 * lat, (turn, lat))

    def test_crossing_a_slope_is_worse_than_climbing_it(self):
        e = plane(40, 40, sx=math.radians(12))
        up, pitch, _, _ = self.margin(e, (5, 5, 0.0))
        across, _, _, _ = self.margin(e, (5, 5, math.pi / 2))
        self.assertAlmostEqual(pitch, -12.0, delta=0.3)                               # nose up
        self.assertGreater(up, across + 5.0)

    def test_rear_wheel_on_a_mound_is_a_hazard(self):
        """badger1's topple: the right rear wheel rode up a 0.4 m mound on a gentle slope."""
        e = plane(80, 80, sx=math.radians(4))
        yy, xx = np.mgrid[0:80, 0:80]
        d = np.hypot((xx + 0.5) * RT - 10.0, (yy + 0.5) * RT - 10.0)
        e = e + np.clip(0.42 * (1 - d / 0.9), 0, None)
        t = Terrain(e, (0, 0), RT, **TRIKE)
        on = np.array([[10.0, 10.47, 0.0]])                                           # right rear contact on top
        ok, risk = t.evaluate(on)
        self.assertFalse(ok[0])
        off = np.array([[10.0, 14.0, 0.0]])
        ok, risk = t.evaluate(off)
        self.assertTrue(ok[0])
        self.assertLess(risk[0], 0.3)

    def test_planner_goes_round_a_steep_cross_slope(self):
        n = 96                                                                        # 24 x 24 m
        e = np.zeros((n, n))
        yy, xx = np.mgrid[0:n, 0:n]
        x, y = (xx + 0.5) * RT, (yy + 0.5) * RT
        band = (x > 10) & (x < 14) & (y < 15)
        e[band] = math.tan(math.radians(28)) * (y[band] - 7.5)                        # 28 deg across the way
        free = np.ones((n, n), bool)
        free[[0, -1], :] = free[:, [0, -1]] = False
        c = distance_transform_edt(free) * RT
        flat = RRTStarCar(c, (0, 0), RT, EARTH_ROVER, R, seed=3).grow((2, 6), 0.0, targets=[(22, 6)], samples=2500)
        cf, _ = flat.connect((22, 6), 4.0)
        ter = Terrain(e, (0, 0), RT, **TRIKE)
        ter.precompute((-1 / R, 0.0, 1 / R))                                          # GPU table when there is one
        t = RRTStarCar(c, (0, 0), RT, EARTH_ROVER, R, seed=3, terrain=ter)
        t.grow((2, 6), 0.0, targets=[(22, 6)], samples=3000)
        ct, k = t.connect((22, 6), 4.0)
        self.assertTrue(math.isfinite(cf) and math.isfinite(ct))
        self.assertGreater(ct, cf + 8.0)                                              # it went round
        dense = t.densify(t.path_poses(k, tail=(22, 6)))
        ok, _ = t.terrain.evaluate(dense)
        self.assertTrue(ok.all())
        inside = (dense[:, 0] > 10) & (dense[:, 0] < 14)
        self.assertTrue((dense[inside, 1] > 15).all())

    @unittest.skipIf(rrt_star.cp is None, 'no CuPy')
    def test_gpu_table_matches_the_direct_solution(self):
        e = plane(80, 80, sx=math.radians(6), sy=math.radians(-3))
        yy, xx = np.mgrid[0:80, 0:80]
        e = e + np.clip(0.42 * (1 - np.hypot((xx + 0.5) * RT - 10.0, (yy + 0.5) * RT - 10.0) / 0.9), 0, None)
        e[:6, :6] = np.nan
        t = Terrain(e, (0, 0), RT, **TRIKE)
        self.assertTrue(t.precompute((-1 / R, 0.0, 1 / R), n_heading=64))
        rng = np.random.default_rng(0)
        i, j, b, a = rng.integers(2, 78, 400), rng.integers(2, 78, 400), rng.integers(0, 64, 400), rng.integers(0, 3, 400)
        poses = np.c_[(j + 0.5) * RT, (i + 0.5) * RT, 2 * math.pi * b / 64]
        kap = np.array([-1 / R, 0.0, 1 / R])[a]
        m_tab = t.lookup(poses, kap)
        z = t.height(*t.world_contacts(poses))
        known = np.isfinite(z).all(1)
        np.testing.assert_array_equal(np.isnan(m_tab), ~known)
        mk, pitch, _, gap = t.attitude(poses[known], kap[known], z[known])
        np.testing.assert_allclose(m_tab[known], t.hazard_margin(mk, pitch, gap), atol=1e-4)


if __name__ == '__main__':
    unittest.main()
