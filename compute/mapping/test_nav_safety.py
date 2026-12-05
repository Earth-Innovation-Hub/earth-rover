import math
from types import SimpleNamespace

import numpy as np

from nav_safety import GroundEvidence, MeshBoundary, stop_fan
from rrt_star import Footprint, RRTStarCar, Terrain


def test_approaching_cliff_does_not_clear_evidence():
    raw = np.zeros((80, 80))
    raw[:, 36:] = np.nan
    cliff = GroundEvidence(4.5, 10., .75)
    cell = (32, 40)
    assert cliff.update(raw, (0, 0), .25, [(4.125, 8.125)])[cell]
    assert cliff.update(raw, (0, 0), .25, [(7.125, 8.125)])[cell]
    raw[cell] = .12
    assert not cliff.update(raw, (0, 0), .25, [(7.125, 8.125)])[cell]


def ring_scan(shape=(200, 200), res=.25, centre=(25., 25.), radii=(5.1, 6.3, 8.1, 11.4, 19.)):
    """What a 16-ring lidar 1 m up leaves of flat ground: thin circles, metres apart."""
    yy, xx = np.mgrid[0:shape[0], 0:shape[1]]
    r = np.hypot((xx + .5) * res - centre[0], (yy + .5) * res - centre[1])
    raw = np.full(shape, np.nan)
    for q in radii:
        raw[np.abs(r - q) < .2] = 0.
    return raw, r


def test_gaps_between_lidar_rings_on_flat_ground_are_not_dropoffs():
    raw, _ = ring_scan()
    assert not GroundEvidence(4.5, 10., .75).update(raw, (0, 0), .25, [(25., 25.)]).any()


def test_ground_ending_or_resuming_far_below_is_a_dropoff_and_a_shadow_is_not():
    raw, r = ring_scan()
    yy, xx = np.mgrid[0:200, 0:200]
    east = (xx + .5) * .25 - 25.
    north = (yy + .5) * .25 - 25.
    edge = raw.copy()
    edge[east > 7.] = np.nan                               # the world ends 7 m east
    void = GroundEvidence(4.5, 10., .75).update(edge, (0, 0), .25, [(25., 25.)])
    assert void[100, 138] and not void[100, 66]            # 9.6 m east; not 8.4 m west
    low = raw.copy()
    low[east > 7.] -= 8.                                   # or carries on 8 m lower
    assert GroundEvidence(4.5, 10., .75).update(low, (0, 0), .25, [(25., 25.)])[100, 138]
    wall = (np.abs(east - 6.) < .3) & (np.abs(north) < 3.)   # a wall 6 m east hides the ground behind it
    assert not GroundEvidence(4.5, 10., .75).update(edge, (0, 0), .25, [(25., 25.)], wall)[100, 138]


def test_void_is_hard_at_unsampled_pose_and_inside_escape_zone():
    void = np.zeros((80, 80), bool)
    void[40, 31] = True
    t = Terrain(np.zeros(void.shape), (0, 0), .25, [(1., 0.), (0., .4), (0., -.4)],
                (.4, .45), stride=2, void=void)
    poses = np.array([[x, 10.1, 0.] for x in [6.60, 6.85, 7.10]])
    assert t.evaluate(poses, escape_n=3, start=.5)[0].tolist() == [True, False, True]
    ok, _ = t.evaluate_edges(poses[None], np.array([3]), np.array([3]), start=.5)
    assert not ok[0]


def test_mesh_boundary_treats_off_raster_as_unsupported(tmp_path):
    p = tmp_path / 'terrain.npz'
    np.savez(p, clearance=np.array([[0, 2], [4, 6]], dtype=float), origin=[-2, 1], resolution=1.)
    b = MeshBoundary(p)
    np.testing.assert_array_equal(b.sample(np.array([-3., -1.5, -.5, .5]), np.full(4, 2.5)), [0, 4, 6, 0])


def test_braking_fan_contains_straight_and_both_steering_limits():
    p = stop_fan((0., 0., math.pi / 2), 2., 2.2)
    p = p.reshape(-1, 3)
    assert np.any(np.linalg.norm(p[:, :2] - [0., 2.], axis=1) < 1e-10)
    assert p[:, 0].max() > .5 and p[:, 0].min() < -.5


def test_stale_data_never_renews_a_driving_lease():
    from explorer import Explorer
    sent = []
    node = SimpleNamespace(
        state='driving', t0=0., grid=True, doc=True, pose=(0., 0.),
        clock=lambda: 1., check_hold=lambda: False, attitude_guard=lambda: False,
        refresh_map=lambda: None, motion_fault=lambda: 'stale elevation',
        stale_reason=None, pause_motion=sent.append, lease=lambda: sent.append('lease'),
        get_logger=lambda: SimpleNamespace(warning=lambda msg: None),
    )
    Explorer.tick(node)
    assert sent == ['stale elevation']


def test_supervised_waypoint_cannot_dispatch_while_hold_pending():
    from explorer import Explorer
    node = SimpleNamespace(holding=('test-1', 0., 'timeout'))
    assert Explorer.send(node, (1., 1.)) is False
    node.holding = None
    node.motion_fault = lambda: 'stale pose'
    assert Explorer.send(node, (1., 1.), repeat=True) is False


def test_map_age_allowed_on_a_checked_leg_but_not_to_send_one():
    import time
    from explorer import Explorer
    node = SimpleNamespace(t_pose=time.monotonic(), pose_stale_s=1.5, tilt_deg=lambda: 3., tipped_deg=45.,
                           map_stamp=100., t_map=time.monotonic(), sim_t=109., map_stale_s=6., map_leg_stale_s=30.,
                           state='idle', active_arc=None)
    assert Explorer.motion_fault(node) == 'integrated ground map stopped advancing'
    node.state, node.active_arc = 'driving', object()
    assert Explorer.motion_fault(node) is None
    node.sim_t = 131.
    assert Explorer.motion_fault(node) == 'integrated ground map stopped advancing'


def test_repeated_imu_stamps_do_not_keep_the_rover_enabled():
    from explorer import Explorer
    from sensor_msgs.msg import Imu
    msg = Imu()
    msg.header.stamp.sec = 1
    msg.linear_acceleration.z = 9.81
    node = SimpleNamespace(stamp=Explorer.stamp, imu_stamp=None, acc=[], imu_timeout=1.)
    Explorer.on_imu(node, msg)
    node.t_imu -= 2.
    for _ in range(25):
        Explorer.on_imu(node, msg)
    assert len(node.acc) == 1
    assert not Explorer.imu_fresh(node)
    msg.header.stamp.sec = 2
    msg.linear_acceleration.z = float('nan')
    Explorer.on_imu(node, msg)
    assert node.imu_stamp == 1.
    msg.linear_acceleration.z = 9.81
    for i in range(20):
        msg.header.stamp.nanosec = i * 4_000_000
        Explorer.on_imu(node, msg)
    assert Explorer.imu_fresh(node)


def test_dispatch_accepts_supported_stop_and_rejects_dropoff_in_braking_envelope():
    from explorer import Explorer
    shape = (100, 100)
    org = (-10., -10.)
    clearance = np.full(shape, 10.)
    footprint = Footprint(-.55, 1.63, 1.06, margin=.25)
    terrain = Terrain(np.zeros(shape), org, .25, [(1.3, 0.), (0., .47), (0., -.47)], (.48, .45))
    tree = RRTStarCar(clearance, org, .25, footprint, 2.6, terrain=terrain, max_nodes=1)
    node = SimpleNamespace(
        live_tree=tree, axle_pose=lambda: ((0., 0.), 0.), MIN_WP=5., step=8.,
        turn_r=2.6, escape_m=2., stop_distance=3., boundary=None, acc=[(0., 0., 9.81)], exit_unknown=.75,
    )
    node.stopping_clear = lambda pose, t: Explorer.stopping_clear(node, pose, t)
    node.current_margin = lambda t: Explorer.current_margin(node, t)
    dense = np.column_stack((np.linspace(0., 6., 25), np.zeros((25, 2))))
    assert Explorer.next_waypoint(node, dense) is not None
    terrain.void = np.zeros(shape, bool)
    terrain.void[:, 46] = True
    assert Explorer.next_waypoint(node, dense) is None
    assert node.waypoint_rejection == 'current braking corridor intersects a drop-off'
