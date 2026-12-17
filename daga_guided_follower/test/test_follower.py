#!/usr/bin/env python3
"""Unit tests (no ROS needed):  python3 -m unittest discover -s test -v   (from the package folder)"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))

from daga_guided_follower import geo                                   # noqa: E402
from daga_guided_follower.dwa import PathDWA, free_direction           # noqa: E402
from daga_guided_follower.follower_core import FollowerCore            # noqa: E402
from daga_guided_follower.pure_pursuit import PurePursuit              # noqa: E402
from daga_guided_follower.route import Route                           # noqa: E402
from daga_guided_follower.scan import scan_to_points                   # noqa: E402

L_SHAPE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]


class TestGeo(unittest.TestCase):
    def test_round_trip(self):
        lat0, lon0 = 23.876769444, 90.320416667
        e, n = geo.ll_to_enu(lat0, lon0, 23.877164695, 90.320622404)
        lat, lon = geo.enu_to_ll(lat0, lon0, e, n)
        self.assertAlmostEqual(lat, 23.877164695, places=8)
        self.assertAlmostEqual(lon, 90.320622404, places=8)
        self.assertTrue(40 < math.hypot(e, n) < 50)

    def tearDown(self):
        geo.set_model('ardupilot')

    def test_default_model_is_the_pixhawks(self):
        self.assertEqual(geo.MODEL, 'ardupilot')
        self.assertEqual(geo.AP_M_PER_DEG, 0.011131884502145034 * 1.0e7)     # ArduPilot LATLON_TO_M

    def test_ardupilot_numbers(self):
        """Location::get_distance_NE by hand, on the goal of the real MATLAB test 1 of 2026-12-16."""
        lat0, lon0 = 23.8767694, 90.3204166
        lat, lon = 23.877155077, 90.320631567
        k = 0.011131884502145034                    # m per 1e-7 deg
        north = (lat - lat0) * 1.0e7 * k
        east = (lon - lon0) * 1.0e7 * k * math.cos(math.radians(0.5 * (lat + lat0)))
        e, n = geo.ll_to_enu(lat0, lon0, lat, lon)
        self.assertAlmostEqual(n, north, places=6)
        self.assertAlmostEqual(e, east, places=6)
        self.assertAlmostEqual(n, 42.93, places=2)
        self.assertAlmostEqual(e, 21.88, places=2)
        la, lo = geo.enu_to_ll(lat0, lon0, e, n)    # Location::offset_latlng: exact inverse
        self.assertAlmostEqual(la, lat, places=11)
        self.assertAlmostEqual(lo, lon, places=11)

    def test_ardupilot_against_wgs84(self):
        """The finding of 2026-12-16: 0.51 % more metres north-south, 0.06 % fewer east-west at 23.88 N."""
        lat0, lon0 = 23.8767694, 90.3204166
        lat, lon = 23.877155077, 90.320631567
        ea, na = geo.ll_to_enu_ap(lat0, lon0, lat, lon)
        ew, nw = geo.ll_to_enu_wgs84(lat0, lon0, lat, lon)
        self.assertAlmostEqual(na / nw, 1.0051, places=4)
        self.assertAlmostEqual(ea / ew, 0.9994, places=4)
        self.assertAlmostEqual(math.hypot(ea - ew, na - nw), 0.217, places=2)

    def test_model_switch(self):
        lat0, lon0, lat, lon = 23.8767694, 90.3204166, 23.877155077, 90.320631567
        self.assertEqual(geo.set_model(' WGS84 '), 'wgs84')
        self.assertEqual(geo.ll_to_enu(lat0, lon0, lat, lon), geo.ll_to_enu_wgs84(lat0, lon0, lat, lon))
        e, n = geo.ll_to_enu(lat0, lon0, lat, lon)
        self.assertEqual(geo.enu_to_ll(lat0, lon0, e, n), geo.enu_to_ll_wgs84(lat0, lon0, e, n))
        self.assertAlmostEqual(geo.distance_m(lat0, lon0, lat, lon), math.hypot(e, n), places=9)
        self.assertEqual(geo.set_model('ardupilot'), 'ardupilot')
        self.assertEqual(geo.ll_to_enu(lat0, lon0, lat, lon), geo.ll_to_enu_ap(lat0, lon0, lat, lon))
        with self.assertRaises(ValueError):
            geo.set_model('astar')
        self.assertEqual(geo.MODEL, 'ardupilot')    # a wrong name changes nothing

    def test_paired_origin_is_exact(self):
        """origin_mode paired: origin = fix moved back by the local pose. The fix must then convert
        back to exactly that pose (ArduPilot's scale is taken at the middle latitude: symmetric)."""
        fix = (23.877155077, 90.320631567)
        for x, y in ((21.88, 42.93), (-300.0, 800.0), (0.0, 0.0), (55.5, -1200.0)):
            lat0, lon0 = geo.enu_to_ll(fix[0], fix[1], -x, -y)
            e, n = geo.ll_to_enu(lat0, lon0, fix[0], fix[1])
            self.assertAlmostEqual(e, x, places=6)
            self.assertAlmostEqual(n, y, places=6)

    def test_origin_ecef_and_degrees(self):
        self.assertEqual(geo.origin_from_geopoint(23.8, 90.3, 10.0), (23.8, 90.3))
        lat, lon = 23.876769444, 90.320416667
        a, e2 = geo.WGS84_A, geo.WGS84_E2
        la, lo = math.radians(lat), math.radians(lon)
        n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
        x, y, z = n * math.cos(la) * math.cos(lo), n * math.cos(la) * math.sin(lo), n * (1 - e2) * math.sin(la)
        la2, lo2 = geo.origin_from_geopoint(x, y, z)
        self.assertLess(geo.distance_m(lat, lon, la2, lo2), 0.01)

    def test_yaw(self):
        q = (0.0, 0.0, math.sin(0.4), math.cos(0.4))
        self.assertAlmostEqual(geo.yaw_from_quaternion(*q), 0.8, places=9)


class TestRoute(unittest.TestCase):
    def setUp(self):
        self.r = Route(L_SHAPE, 0.1, 1.0)

    def test_dense_and_waypoints(self):
        self.assertAlmostEqual(self.r.length, 20.0)
        self.assertEqual(len(self.r.s), 201)
        np.testing.assert_allclose(self.r.wp_s, [0.0, 10.0, 20.0])
        self.assertLess(np.max(np.diff(self.r.s)), 0.1001)

    def test_duplicates_merged(self):
        r = Route([(0, 0), (0, 0), (5, 0), (5, 0.001), (5, 5)])
        self.assertEqual(len(r.vertices), 3)
        np.testing.assert_allclose(r.wp_s, [0, 0, 5, 5, 10], atol=1e-6)

    def test_curvature_corner(self):
        self.assertAlmostEqual(self.r.curvature_at(10.0), (math.pi / 2) / 1.0, places=6)
        self.assertAlmostEqual(self.r.curvature_at(3.0), 0.0)
        self.assertAlmostEqual(Route([(0, 0), (10, 0), (10, -10)]).curvature_at(10.0), -math.pi / 2)

    def test_projection_signed_cte_and_forward_window(self):
        s, d, cte, _ = self.r.project(4.0, 0.5)
        self.assertAlmostEqual(s, 4.0, places=6)
        self.assertAlmostEqual(cte, 0.5, places=6)          # left of the path is +
        s, d, cte, _ = self.r.project(10.5, 6.0, s_hint=15.0)
        self.assertAlmostEqual(s, 16.0, places=6)
        self.assertAlmostEqual(cte, -0.5, places=6)
        # a forward window never jumps back to the first leg
        s, _, _, _ = self.r.project(9.0, 1.0, s_hint=12.0, back=0.5, fwd=3.0)
        self.assertGreater(s, 11.0)

    def test_point_at(self):
        self.assertEqual(self.r.point_at(15.0), (10.0, 5.0))
        self.assertEqual(self.r.point_at(99.0), (10.0, 10.0))


class TestPurePursuit(unittest.TestCase):
    def test_turn_sign_and_speed(self):
        r = Route([(0, 0), (20, 0)])
        pp = PurePursuit({})
        res = pp.compute(r, 2.0, -0.5, 2.0, -0.5, 0.0, 0.5)     # rover right of the path
        self.assertGreater(res.w, 0.0)                         # turn left, back to the path
        self.assertFalse(res.rotating)
        self.assertLessEqual(res.v, 0.5)

    def test_rotate_in_place_when_reversed(self):
        r = Route([(0, 0), (20, 0)])
        res = PurePursuit({}).compute(r, 0.0, 0.0, 0.0, 0.0, math.pi, 0.0)
        self.assertTrue(res.rotating)
        self.assertEqual(res.v, 0.0)

    def test_slows_before_goal(self):
        r = Route([(0, 0), (20, 0)])
        far = PurePursuit({}).compute(r, 5.0, 0.0, 5.0, 0.0, 0.0, 0.5)
        near = PurePursuit({}).compute(r, 19.7, 0.0, 19.7, 0.0, 0.0, 0.5)
        self.assertAlmostEqual(far.v, 0.5)
        self.assertLess(near.v, 0.4)


class TestDWA(unittest.TestCase):
    def test_free_space_is_pure_pursuit(self):
        d = PathDWA({})
        res = d.plan(0.5, 0.0, np.zeros((0, 2)), (1.3, 0.1), [(x, 0.0) for x in np.arange(0, 3, 0.2)],
                     (0.47, 0.05), {'ref': 3.0, 'path': 1.0})
        self.assertTrue(res.passthrough)
        self.assertAlmostEqual(res.v, 0.47)
        self.assertAlmostEqual(res.w, 0.05)

    def test_obstacle_ahead_not_admissible(self):
        d = PathDWA({})
        box = [(1.0, y) for y in np.arange(-0.3, 0.31, 0.05)]
        res = d.plan(0.5, 0.0, box, (2.0, 0.0), [(x, 0.0) for x in np.arange(0, 3, 0.2)],
                     (0.5, 0.0), {'ref': 3.0, 'path': 1.0, 'clear': 0.5})
        self.assertFalse(res.passthrough)
        self.assertGreaterEqual(res.clearance, 0.43)

    def test_gap_side_commitment(self):
        wall = [(1.5, y) for y in np.arange(-0.5, 0.51, 0.05)]
        a_right, _ = free_direction(wall, (3.0, 0.0), 0.5, 3.0, side=-1)
        a_left, _ = free_direction(wall, (3.0, 0.0), 0.5, 3.0, side=1)
        self.assertLess(a_right, 0.0)
        self.assertGreater(a_left, 0.0)


class TestScan(unittest.TestCase):
    def test_points_and_filtering(self):
        r = [1.0, float('inf'), 0.1, 2.0, float('nan'), 30.0]
        P = scan_to_points(r, -0.1, 0.04, 0.2, 25.0, use_max=4.0, laser_x=0.1, voxel=0.0)
        self.assertEqual(len(P), 2)
        self.assertAlmostEqual(P[0, 0], 0.1 + math.cos(-0.1))
        P2 = scan_to_points([1.0], math.pi / 2, 0.0, 0.2, 25.0, upside_down=True, laser_x=0.0, voxel=0.0)
        self.assertAlmostEqual(P2[0, 1], -1.0)


class TestCore(unittest.TestCase):
    def drive(self, core, route, t_end, pose_fn=None, scan=None, engaged=True):
        x, y, yaw = route[0][0], route[0][1], math.atan2(route[1][1] - route[0][1], route[1][0] - route[0][0])
        t, out = 0.0, None
        log = []
        while t < t_end:
            pose = (x, y, yaw) if pose_fn is None else pose_fn(t, x, y, yaw)
            out = core.step(t, pose, 0.05 if pose else None, np.zeros((0, 2)) if scan is None else scan,
                            0.05, engaged, None)
            log += out.events
            for _ in range(5):              # 50 Hz ideal unicycle
                x += out.v * 0.02 * math.cos(yaw)
                y += out.v * 0.02 * math.sin(yaw)
                yaw = geo.wrap(yaw + out.w * 0.02)
            t += 0.1
            if core.state in ('DONE', 'REROUTE_WAIT'):
                break
        return out, log, (x, y, yaw), t

    def test_reaches_goal_and_holds(self):
        core = FollowerCore()
        core.load_route(L_SHAPE, 'initial', 1, 0.0, pose=(0.0, 0.0, 0.0))
        out, log, (x, y, _), t = self.drive(core, L_SHAPE, 120.0)
        self.assertEqual(core.result, 'GOAL_REACHED')
        self.assertTrue(out.hold)
        self.assertLess(math.hypot(x - 10, y - 10), 0.5)
        self.assertTrue(any('WP_REACHED 2/3' in e for e in log))

    def test_not_engaged_sends_zero(self):
        core = FollowerCore()
        core.load_route(L_SHAPE, 'initial', 1, 0.0, pose=(0.0, 0.0, 0.0))
        out = core.step(0.0, (0.0, 0.0, 0.0), 0.05, np.zeros((0, 2)), 0.05, False)
        self.assertEqual((out.v, out.w), (0.0, 0.0))

    def test_stale_pose_stops(self):
        core = FollowerCore()
        core.load_route(L_SHAPE, 'initial', 1, 0.0, pose=(0.0, 0.0, 0.0))
        core.step(0.0, (0.0, 0.0, 0.0), 0.05, np.zeros((0, 2)), 0.05, True)
        out = core.step(0.1, (0.0, 0.0, 0.0), 0.9, np.zeros((0, 2)), 0.05, True)
        self.assertEqual((out.v, out.w), (0.0, 0.0))
        self.assertTrue(any('STOP stale pose' in e for e in out.events))

    def test_wall_gives_reroute_request_with_blocker(self):
        wall_x = 4.0
        core = FollowerCore({'no_progress_timeout_s': 6.0, 'reroute_cooldown_s': 0.0})
        route = [(0.0, 0.0), (10.0, 0.0)]
        core.load_route(route, 'initial', 1, 0.0, pose=(0.0, 0.0, 0.0))
        state = {'rr': None}

        def scan_world(x, y, yaw):
            pts = [(wall_x, yy) for yy in np.arange(-15, 15.01, 0.05)]
            c, s = math.cos(yaw), math.sin(yaw)
            P = np.array([(c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)) for px, py in pts])
            return P[np.hypot(P[:, 0], P[:, 1]) < 4.0]

        x, y, yaw, t = 0.0, 0.0, 0.0, 0.0
        while t < 60.0:
            out = core.step(t, (x, y, yaw), 0.05, scan_world(x, y, yaw), 0.05, True)
            if out.reroute:
                state['rr'] = out.reroute
                break
            for _ in range(5):
                x += out.v * 0.02 * math.cos(yaw)
                y += out.v * 0.02 * math.sin(yaw)
                yaw = geo.wrap(yaw + out.w * 0.02)
            t += 0.1
        self.assertIsNotNone(state['rr'])
        self.assertIsNotNone(state['rr']['blocker'])
        self.assertEqual(core.state, 'REROUTE_WAIT')
        self.assertLess(x, wall_x - 0.4)            # never touched the wall
        # the new route is accepted and the rover drives again
        core.load_route([(x, y), (x, y + 5.0), (10.0, 5.0)], 'reroute', 1, t, pose=(x, y, yaw))
        self.assertEqual(core.state, 'TRACK')
        self.assertEqual(core.n_reroutes, 1)


if __name__ == '__main__':
    unittest.main()
