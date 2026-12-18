#!/usr/bin/env python3
"""Unit tests of daga_jackal (move_base + DWA on a Jackal, DAGA = only global planner). No ROS
needed for most of them: the rules are plain Python (nav_supervisor, collision, costgrid,
base_gate); the rest reads the package's own config, launch and model files.

    python3 test/test_nav.py
"""
import glob
import math
import os
import re
import sys
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, os.path.join(PKG, 'src'))

from daga_jackal.base_gate import EnableGate, limit_command, map_to_odom  # noqa: E402
from daga_jackal.collision import (APPROACH, ESCAPE, FREE, IDLE, SLOW, STALE, STOP,  # noqa: E402
                                   JACKAL_FRONT_M, JACKAL_HALF_WIDTH_M, JACKAL_REAR_M,
                                   CollisionMonitor, polygon_distance, jackal_footprint, as_ccw)
from daga_jackal.costgrid import INSCRIBED, LETHAL, CostGrid, grid_from_points, inflate  # noqa: E402
from daga_jackal.nav_supervisor import DONE, DRIVE, REROUTE_WAIT, NavSupervisorCore  # noqa: E402
from daga_jackal.stream_rate import EXTRA1, POSITION, StreamRateKeeper  # noqa: E402
from daga_jackal import tf_lite  # noqa: E402

JACKAL = jackal_footprint()      # the Jackal's body (config/nav/footprint.yaml)


def read(path):
    with open(path) as f:
        return f.read()
STRAIGHT = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
DT = 0.1


R_ROBOT = 0.55          # robot_radius of the costmap


def wall_points(x, y0=-4.0, y1=4.0, step=0.05):
    """A wall across the route at x (from y0 to y1)."""
    return np.array([(x, y) for y in np.arange(y0, y1 + 1e-9, step)])


def costmap(points, cx, cy):
    """Local costmap as move_base publishes it: lethal cells + inscribed band + inflation."""
    return inflate(grid_from_points(points, cx, cy), R_ROBOT, 1.0)


def box_points(cx, cy, size=0.6, step=0.05):
    """Points on the outline of a size x size box (what a LiDAR / costmap would see)."""
    h = size / 2.0
    t = np.arange(-h, h + 1e-9, step)
    P = [(cx + a, cy - h) for a in t] + [(cx + a, cy + h) for a in t] + \
        [(cx - h, cy + a) for a in t] + [(cx + h, cy + a) for a in t]
    return np.array(P)


class Sim(object):
    """Drives the supervisor core at 10 Hz with a scripted rover / move_base."""

    def __init__(self, params=None, route=STRAIGHT, pose=(0.0, 0.0, 0.0)):
        self.core = NavSupervisorCore(params)
        self.t = 0.0
        self.pose = list(pose)
        self.core.load_route(route, 'initial', 1, self.t, tuple(self.pose))
        self.events = []
        self.requests = []

    def run(self, seconds, v=0.0, mb='ACTIVE', grid_pts=None, engaged=True, pose_age=0.05, until=None):
        out = None
        for _ in range(int(round(seconds / DT))):
            self.t += DT
            self.pose[0] += v * DT
            grid = None
            if grid_pts is not None:
                grid = costmap(grid_pts, self.pose[0], self.pose[1])
            out = self.core.step(self.t, tuple(self.pose), pose_age, engaged, grid, 0.1, mb, (v, 0.0, 0.05))
            self.events += out.events
            if out.reroute:
                self.requests.append((self.t, out.reroute))
            if until and until(out):
                break
        return out

    def follow(self, pts, v=0.5, grid_pts=None, mb='ACTIVE', until=None):
        """Move the rover along a polyline (what DWA would do) and step the supervisor."""
        out = None
        for q in pts:
            while True:
                dx, dy = q[0] - self.pose[0], q[1] - self.pose[1]
                d = math.hypot(dx, dy)
                if d < 1e-6:
                    break
                k = min(1.0, v * DT / d)
                self.pose[0] += k * dx
                self.pose[1] += k * dy
                self.t += DT
                grid = None if grid_pts is None else costmap(grid_pts, self.pose[0], self.pose[1])
                out = self.core.step(self.t, tuple(self.pose), 0.05, True, grid, 0.1, mb, (v, 0.0, 0.05))
                self.events += out.events
                if out.reroute:
                    self.requests.append((self.t, out.reroute))
                if until and until(out):
                    return out
        return out


class TestSupervisorGoal(unittest.TestCase):
    def test_drives_and_reaches_goal(self):
        s = Sim()
        out = s.run(1.0, v=0.5)
        self.assertTrue(out.drive and out.want_goal)
        out = s.run(60.0, v=0.5, until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'GOAL_REACHED')
        self.assertTrue(out.hold)
        self.assertFalse(out.drive)
        self.assertEqual(s.requests, [])
        self.assertTrue(any(e.startswith('WP_REACHED 2/3') for e in s.events))

    def test_move_base_succeeded_far_from_goal_is_not_reached(self):
        s = Sim()
        out = s.run(0.5, v=0.0, mb='SUCCEEDED')
        self.assertNotEqual(s.core.state, DONE)
        self.assertTrue(any('MOVE_BASE_SUCCEEDED' in e for e in s.events))
        self.assertTrue(out.want_goal)


class TestSupervisorReroute(unittest.TestCase):
    def test_blocked_and_stopped_requests_one_reroute_with_blocker(self):
        s = Sim()
        s.run(2.0, v=0.5)                                  # cooldown after the route: 10 s
        s.run(9.0, v=0.0, mb='ACTIVE')                     # stop, no obstacle -> no request
        self.assertEqual(s.requests, [])
        wall = wall_points(s.pose[0] + 2.0)                # nothing free behind it: DWA cannot pass
        # no target behind the wall for 2 s, DWA gives zero command for 3 s -> request after ~3 s
        out = s.run(10.0, v=0.0, mb='ACTIVE', grid_pts=wall, until=lambda o: o.reroute)
        self.assertIsNotNone(out.reroute)
        self.assertTrue(out.reroute['reason'].startswith('route_blocked'))
        bx, by = out.reroute['blocker']
        self.assertAlmostEqual(bx, s.pose[0] + 2.0, delta=0.1)          # the wall, where the route meets it
        self.assertLess(abs(by), 0.25)
        self.assertEqual(s.core.state, REROUTE_WAIT)
        self.assertFalse(out.drive)
        self.assertTrue(any(e.startswith('ROUTE_BLOCKED') for e in s.events))
        # one request in flight: nothing more while waiting
        s.run(30.0, v=0.0, mb='NONE', grid_pts=wall)
        self.assertEqual(len(s.requests), 1)

    def test_box_on_the_route_and_rover_standing_still_asks_daga_with_the_box(self):
        """DWA gets a target behind a box it can go round. If the rover nevertheless stands
        still in front of it for 3 s, DAGA is asked and gets the box, which is ON the route."""
        s = Sim()
        s.run(2.0, v=0.5)
        s.run(9.0, v=0.0, mb='ACTIVE')
        box = box_points(s.pose[0] + 2.0, 0.0)
        out = s.run(10.0, v=0.0, mb='ACTIVE', grid_pts=box, until=lambda o: o.reroute)
        self.assertTrue(out.reroute['reason'].startswith('route_blocked'))
        bx, by = out.reroute['blocker']
        self.assertAlmostEqual(bx, s.pose[0] + 2.0 - 0.3, delta=0.1)   # the near face of the box
        self.assertLess(abs(by), 0.35)

    def test_points_beside_an_obstacle_on_the_route_are_not_moved(self):
        s = Sim()
        s.run(0.1, v=0.0, grid_pts=box_points(1.6, 0.0))
        xy = s.core.plan_slice()
        self.assertEqual(s.core.n_shifted, 0)                          # DAGA's line is DWA's reference
        self.assertTrue((np.abs(xy[:-1, 1]) < 1e-9).all())

    def test_no_request_while_dwa_still_moves(self):
        s = Sim(params=dict(no_progress_timeout_s=1000.0))
        s.run(11.0, v=0.05)
        box = box_points(s.pose[0] + 2.5, 0.0)
        s.run(6.0, v=0.05, mb='ACTIVE', grid_pts=box)      # creeping past: command not zero
        self.assertEqual(s.requests, [])

    def test_abort_plus_blocked_requests(self):
        s = Sim()
        s.run(11.0, v=0.4)
        box = wall_points(s.pose[0] + 1.5)
        s.run(0.1, v=0.0, mb='ABORTED', grid_pts=box)
        out = s.run(3.0, v=0.0, mb='NONE', grid_pts=box, until=lambda o: o.reroute)
        self.assertIsNotNone(out.reroute)
        self.assertIn('move_base_aborted', out.reroute['reason'])

    def test_cooldown_after_new_route(self):
        s = Sim()
        box = wall_points(2.0)
        s.run(9.5, v=0.0, mb='ACTIVE', grid_pts=box)       # blocked + stopped, but < 10 s since route
        self.assertEqual(s.requests, [])
        s.run(1.0, v=0.0, mb='ACTIVE', grid_pts=box)
        self.assertEqual(len(s.requests), 1)

    def test_no_progress_rule(self):
        s = Sim()
        out = s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
        self.assertIsNotNone(out.reroute)
        self.assertTrue(out.reroute['reason'].startswith('no_progress'))
        self.assertIsNone(out.reroute['blocker'])          # no costmap -> 5-value request

    def test_timeout_without_answer_fails_and_holds(self):
        s = Sim(params=dict(reroute_timeout_s=5.0))
        s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
        out = s.run(6.0, v=0.0, mb='NONE', until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'FAILED')
        self.assertTrue(out.hold)

    def test_new_route_resets_and_counts(self):
        s = Sim()
        s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
        self.assertEqual(s.core.n_reroutes, 1)
        s.core.load_route([(0.0, 0.0), (0.0, 5.0), (10.0, 5.0)], 'reroute', 1, s.t, tuple(s.pose))
        self.assertEqual(s.core.state, DRIVE)
        self.assertEqual(s.core.n_reroutes, 1)             # kept for the mission
        out = s.run(1.0, v=0.0)
        self.assertTrue(out.drive)

    def test_max_reroutes_cap(self):
        s = Sim(params=dict(max_reroutes=1))
        s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
        s.core.load_route(STRAIGHT, 'reroute', 1, s.t, tuple(s.pose))
        out = s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'FAILED')
        self.assertIn('max_reroutes', s.core.result_info['reason'])
        self.assertTrue(out.hold)
        self.assertEqual(len(s.requests), 1)

    def test_stuck_guard_ends_reroutes_from_the_same_spot(self):
        s = Sim()
        for _ in range(3):                                 # 3 requests from the same place are allowed
            out = s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
            self.assertIsNotNone(out.reroute)
            s.core.load_route(STRAIGHT, 'reroute', 1, s.t, tuple(s.pose))
        out = s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'FAILED')          # the 4th one ends the mission instead
        self.assertIn('stuck_after_3_reroutes', s.core.result_info['reason'])
        self.assertTrue(out.hold)
        self.assertEqual(len(s.requests), 3)

    def test_stuck_guard_starts_again_once_the_rover_has_moved(self):
        s = Sim()
        for _ in range(5):
            out = s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
            self.assertIsNotNone(out.reroute)
            s.core.load_route(STRAIGHT, 'reroute', 1, s.t, tuple(s.pose))
            s.run(2.0, v=0.4)                              # 0.8 m further on: not the same spot
        self.assertEqual(len(s.requests), 5)
        self.assertNotEqual(s.core.state, DONE)

    def test_obstacle_beside_the_route_is_not_reported_to_daga(self):
        s = Sim()
        box = box_points(2.0, 1.5)                         # 1.2 m beside the route: not on it
        out = s.run(14.0, v=0.0, mb='ACTIVE', grid_pts=box, until=lambda o: o.reroute)
        self.assertIsNotNone(out.reroute)
        self.assertTrue(out.reroute['reason'].startswith('no_progress'))
        self.assertIsNone(out.reroute['blocker'])          # 5-value request: DAGA uses its static map

    def test_matlab_failed_ends_wait(self):
        s = Sim()
        s.run(14.0, v=0.0, mb='ACTIVE', until=lambda o: o.reroute)
        s.core.reroute_failed('matlab_failed_1')
        self.assertEqual(s.core.result, 'FAILED')


class TestSupervisorSafety(unittest.TestCase):
    def test_stale_pose_stops(self):
        s = Sim()
        out = s.run(0.5, v=0.0, pose_age=2.0)
        self.assertFalse(out.drive)
        self.assertFalse(out.want_goal)
        self.assertTrue(any(e.startswith('STOP stale pose') for e in s.events))
        out = s.run(0.2, v=0.0)
        self.assertTrue(out.drive)
        self.assertTrue(any(e.startswith('RESUME') for e in s.events))

    def test_not_engaged_holds_no_goal_and_freezes_timers(self):
        s = Sim()
        out = s.run(30.0, v=0.0, engaged=False)
        self.assertFalse(out.drive or out.want_goal)
        self.assertEqual(s.requests, [])                  # no-progress timer frozen
        out = s.run(1.0, v=0.0)
        self.assertTrue(out.drive)
        self.assertEqual(s.requests, [])



class TestDwaTarget(unittest.TestCase):
    """Version 0.3.0: which part of the DAGA route DWA gets (selection of a point, no planning)."""

    def target(self, s, pts):
        s.run(0.1, v=0.0, grid_pts=pts)
        return s.core.tgt

    def test_free_route_gives_the_point_3_m_ahead(self):
        s = Sim()
        tg = self.target(s, np.zeros((0, 2)))
        self.assertEqual(tg['kind'], 'ROUTE')
        xy = s.core.plan_slice()
        self.assertAlmostEqual(xy[-1][0], 3.0, delta=0.11)
        self.assertAlmostEqual(xy[-1][1], 0.0, places=6)
        self.assertGreaterEqual(len(xy), 2)

    def test_without_a_costmap_dwa_still_gets_the_route(self):
        s = Sim()
        s.run(0.1, v=0.0)
        self.assertEqual(s.core.tgt['kind'], 'BLIND')
        self.assertAlmostEqual(s.core.plan_slice()[-1][0], 3.0, delta=0.11)

    def test_route_half_a_metre_beside_a_wall_gets_a_free_cell_as_last_point(self):
        """The case of 2026-12-15: DAGA routes run 0.5 m beside walls, inside the 0.55 m
        keep-out band, and DWA then refused every trajectory."""
        s = Sim()
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 14.0, 0.05)])
        tg = self.target(s, wall)
        self.assertEqual(tg['kind'], 'SNAP')
        g = costmap(wall, 0.0, 0.0)
        xy = s.core.plan_slice()
        self.assertGreaterEqual(int(g.cost_at([(3.0, 0.0)])[0]), INSCRIBED)       # the route point itself
        self.assertLess(int(g.cost_at([xy[-1]])[0]), INSCRIBED)                   # DWA can stand on the last point
        self.assertLess(math.hypot(xy[-1][0] - 3.0, xy[-1][1]), 0.3)              # and it is right beside the route
        self.assertLess(xy[-1][1], 0.0)                                           # on the side away from the wall
        # every point of the handed part is now a cell DWA can stand on, at most 0.3 m from DAGA's line
        self.assertTrue((g.cost_at(xy) < INSCRIBED).all())
        self.assertTrue((np.abs(xy[:, 1]) < 0.3).all())
        self.assertGreater(s.core.n_shifted, 20)
        # the DAGA route itself is unchanged
        self.assertTrue((s.core.route.xy[:, 1] == 0.0).all())

    def test_free_route_points_are_not_moved(self):
        s = Sim()
        self.target(s, box_points(1.5, 2.0))                                      # 1.7 m beside the route
        xy = s.core.plan_slice()
        self.assertEqual(s.core.n_shifted, 0)
        self.assertTrue((xy[:, 1] == 0.0).all())

    def test_obstacle_on_the_route_puts_the_target_behind_it(self):
        s = Sim(params=dict(target_snap_m=0.2))
        tg = self.target(s, box_points(2.5, 0.0))
        self.assertEqual(tg['kind'], 'SKIP')
        xy = s.core.plan_slice()
        self.assertGreater(xy[-1][0], 2.5 + 0.3 + R_ROBOT)                        # behind the box and its band
        self.assertAlmostEqual(xy[-1][1], 0.0, delta=0.2)                         # and on (beside) the DAGA route
        self.assertTrue(any(e.startswith('OBSTACLE_ON_ROUTE') for e in s.events))

    def test_no_way_past_gives_the_route_only_up_to_the_obstacle(self):
        s = Sim()
        tg = self.target(s, wall_points(2.0))
        self.assertEqual(tg['kind'], 'PARTIAL')
        xy = s.core.plan_slice()
        self.assertLess(xy[-1][0], 2.0 - R_ROBOT)
        self.assertGreater(xy[-1][0], 0.5)

    def test_rover_waits_at_the_end_of_a_partial_plan_and_drives_on_when_it_is_free(self):
        s = Sim()
        wall = wall_points(2.0)
        s.run(1.0, v=0.0, grid_pts=wall)
        out = s.run(0.5, v=0.0, mb='SUCCEEDED', grid_pts=wall)     # DWA reached the end of its part
        self.assertFalse(out.drive or out.want_goal)
        self.assertNotEqual(s.core.state, DONE)
        self.assertFalse(any('MOVE_BASE_SUCCEEDED' in e for e in s.events))
        out = s.run(1.0, v=0.0, mb='NONE', grid_pts=np.zeros((0, 2)))   # the obstacle is gone
        self.assertTrue(out.drive and out.want_goal)
        self.assertEqual(s.requests, [])

    def test_waiting_rover_asks_daga_after_the_cooldown(self):
        s = Sim()
        wall = wall_points(2.0)
        s.run(1.0, v=0.0, grid_pts=wall)
        s.run(0.2, v=0.0, mb='SUCCEEDED', grid_pts=wall)
        out = s.run(12.0, v=0.0, mb='NONE', grid_pts=wall, until=lambda o: o.reroute)
        self.assertIsNotNone(out.reroute)
        self.assertTrue(out.reroute['reason'].startswith('route_blocked'))
        self.assertAlmostEqual(out.reroute['blocker'][0], 2.0, delta=0.1)
        self.assertGreaterEqual(s.t, 10.0)                                        # not inside the cooldown

    def test_wall_beside_the_route_is_never_the_blocker(self):
        s = Sim(params=dict(escape_enabled=False))
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 14.0, 0.05)])
        out = s.run(14.0, v=0.0, mb='ACTIVE', grid_pts=wall, until=lambda o: o.reroute)
        self.assertTrue(out.reroute['reason'].startswith('no_progress'))
        self.assertIsNone(out.reroute['blocker'])                                 # 5 values: DAGA knows its walls


class TestKeepoutEscape(unittest.TestCase):
    def test_rover_inside_a_keepout_band_asks_for_the_smaller_costmap_radius(self):
        s = Sim()
        s.run(11.0, v=0.4)
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 14.0, 0.05)])     # rover 0.5 m beside it
        s.run(1.0, v=0.0, grid_pts=wall)
        self.assertFalse(s.core.escape)
        s.run(1.0, v=0.0, grid_pts=wall)
        self.assertTrue(s.core.escape)
        self.assertTrue(any(e.startswith('KEEPOUT_ESCAPE on') for e in s.events))
        s.run(7.0, v=0.0, grid_pts=wall)                                     # no reroute while DWA drives out
        self.assertEqual(s.requests, [])
        self.assertTrue(s.core.escape)
        s.run(2.0, v=0.0, grid_pts=wall)                                     # time limit of 8 s
        self.assertFalse(s.core.escape)
        self.assertTrue(any(e.startswith('KEEPOUT_ESCAPE off') for e in s.events))

    def test_moving_rover_or_free_cell_does_not_escape(self):
        s = Sim()
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 30.0, 0.05)])
        s.run(5.0, v=0.3, grid_pts=wall)                                     # in the band but moving
        self.assertFalse(s.core.escape)
        s2 = Sim()
        s2.run(5.0, v=0.0, grid_pts=np.array([(x, 0.8) for x in np.arange(-4.0, 14.0, 0.05)]))
        self.assertFalse(s2.core.escape)                                     # standing, but outside the band


class TestObstaclePassWeights(unittest.TestCase):
    """Obstacle ON the route: the core asks for DWA's "go round" weights, and gives them back
    pass_off_s after the route is clear. A wall the route runs beside does not switch them."""

    def test_box_on_the_route_switches_and_a_clear_route_switches_back(self):
        s = Sim()
        s.run(2.0, v=0.4)
        self.assertFalse(s.core.pass_mode)
        box = box_points(s.pose[0] + 2.0, 0.0)
        far = np.array([(100.0, 100.0)])                    # a costmap with nothing near the route
        s.run(1.0, v=0.2, grid_pts=box)
        self.assertTrue(s.core.pass_mode)
        self.assertTrue(s.core.status()['pass_mode'])
        s.run(1.5, v=0.2, grid_pts=far)                     # box gone: kept for pass_off_s (2 s)
        self.assertTrue(s.core.pass_mode)
        s.run(1.0, v=0.2, grid_pts=far)
        self.assertFalse(s.core.pass_mode)
        self.assertEqual(s.requests, [])

    def test_wall_beside_the_route_keeps_the_normal_weights(self):
        s = Sim()
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 30.0, 0.05)])
        s.run(6.0, v=0.4, grid_pts=wall)
        self.assertFalse(s.core.pass_mode)

    def test_switch_can_be_turned_off(self):
        s = Sim(params=dict(pass_enabled=False))
        s.run(2.0, v=0.4)
        s.run(1.0, v=0.2, grid_pts=box_points(s.pose[0] + 2.0, 0.0))
        self.assertFalse(s.core.pass_mode)


class TestWaypointSkip(unittest.TestCase):
    ROUTE = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]

    def test_obstacle_on_a_waypoint_is_skipped_and_the_rover_goes_on(self):
        s = Sim(route=self.ROUTE)
        box = box_points(5.0, 0.0)
        s.follow([(3.0, 0.0), (4.0, -1.0), (6.0, -1.0), (7.0, 0.0), (10.0, 0.0)], grid_pts=box,
                 until=lambda o: s.core.state == DONE)
        self.assertTrue(any(e.startswith('WP_SKIPPED 2/3') for e in s.events), s.events)
        self.assertFalse(any(e.startswith('WP_REACHED 2/3') for e in s.events))
        self.assertEqual(s.core.result, 'GOAL_REACHED')
        self.assertEqual(s.core.result_info.get('skipped_wp'), '2')
        self.assertEqual(s.requests, [])

    def test_waypoint_beside_a_wall_is_reached_not_skipped(self):
        s = Sim(route=self.ROUTE)
        wall = np.array([(x, 0.5) for x in np.arange(-4.0, 14.0, 0.05)])
        s.follow([(1.0, -0.15), (9.0, -0.15), (10.0, 0.0)], grid_pts=wall, until=lambda o: s.core.state == DONE)
        self.assertTrue(any(e.startswith('WP_REACHED 2/3') for e in s.events), s.events)
        self.assertFalse(any(e.startswith('WP_SKIPPED') for e in s.events))
        self.assertEqual(s.core.result, 'GOAL_REACHED')


class TestBlockedGoal(unittest.TestCase):
    def test_obstacle_on_the_goal_stops_beside_it_and_completes_the_mission(self):
        s = Sim(route=[(0.0, 0.0), (6.0, 0.0)])
        box = box_points(6.0, 0.0, size=0.8)
        out = s.run(20.0, v=0.5, mb='ACTIVE', grid_pts=box, until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'GOAL_REACHED')
        self.assertEqual(s.core.result_info['by'], 'beside_blocked_goal')
        self.assertTrue(out.hold)
        self.assertEqual(s.requests, [])
        self.assertTrue(any(e.startswith('GOAL_COVERED') for e in s.events))
        gap = 6.0 - 0.4 - s.pose[0]                        # rover centre to the face of the box
        self.assertGreater(gap, R_ROBOT - 0.05)            # outside the keep-out band
        self.assertLess(gap, R_ROBOT + 0.35)               # and right beside it (was 1.8 m before)

    def test_goal_half_a_metre_beside_a_wall_is_reached(self):
        """22:49 mission of 2026-12-15: the goal cell touched a wall, DWA never got a trajectory."""
        s = Sim(route=[(0.0, 0.0), (6.0, 0.0)])
        wall = wall_points(6.5)
        s.run(20.0, v=0.5, mb='ACTIVE', grid_pts=wall, until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'GOAL_REACHED')
        self.assertLess(6.0 - s.pose[0], 0.4)
        self.assertEqual(s.requests, [])

    def test_place_beside_the_goal_is_on_the_rover_side_not_behind_the_obstacle(self):
        """The LiDAR sees only the near face of the box: behind it the costmap is 'free'."""
        s = Sim(route=[(0.0, 0.0), (3.0, 0.0)])
        face = np.array([(2.7, y) for y in np.arange(-0.3, 0.3001, 0.05)])
        s.run(0.2, v=0.0, grid_pts=face)
        self.assertEqual(s.core.tgt['kind'], 'GOAL_BESIDE')
        self.assertLess(s.core.tgt['xy'][0], 2.7 - R_ROBOT)

    def test_no_place_beside_the_goal_ends_as_goal_blocked_without_reroute(self):
        s = Sim(route=[(0.0, 0.0), (2.5, 0.0)], params=dict(goal_snap_m=0.3))
        box = box_points(2.5, 0.0, size=1.6)
        out = s.run(17.0, v=0.0, mb='ACTIVE', grid_pts=box, until=lambda o: s.core.state == DONE)
        self.assertEqual(s.core.result, 'GOAL_BLOCKED')
        self.assertTrue(out.hold)
        self.assertEqual(s.requests, [])


class TestCollisionMonitor(unittest.TestCase):
    def setUp(self):
        self.m = CollisionMonitor(JACKAL)

    def cluster(self, x, y, n=5, spread=0.02):
        return np.array([(x, y + spread * (i - n // 2)) for i in range(n)])

    def test_free_passes_command_unchanged(self):
        v, w, st, _ = self.m.filter(0.5, 0.2, self.cluster(3.5, 0.0), 0.05)
        self.assertEqual((v, w, st), (0.5, 0.2, FREE))

    def test_idle(self):
        self.assertEqual(self.m.filter(0.0, 0.0, self.cluster(1.0, 0.0), 0.05)[2], IDLE)

    def test_stale_scan_stops(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, self.cluster(3.0, 0.0), 1.0)
        self.assertEqual((v, w, st), (0.0, 0.0, STALE))
        self.assertEqual(self.m.filter(0.5, 0.0, None, None)[2], STALE)

    def test_slow_zone_beside_the_body(self):
        # 0.2 m beside the left side, driving straight: inside 1 ft -> half speed, not a stop
        v, w, st, info = self.m.filter(0.4, 0.0, self.cluster(0.0, JACKAL_HALF_WIDTH_M + 0.2), 0.05)
        self.assertEqual(st, SLOW)
        self.assertAlmostEqual(v, 0.2)
        self.assertAlmostEqual(info['d'], 0.2, places=2)

    def test_approach_scales_v_and_w_by_the_same_ratio(self):
        v, w, st, info = self.m.filter(0.5, 0.2, self.cluster(JACKAL_FRONT_M + 0.6, 0.0), 0.05)
        self.assertIn(st, (APPROACH, STOP))
        if st == APPROACH:
            self.assertAlmostEqual(w / v, 0.2 / 0.5, places=9)   # never steers
            self.assertLess(v, 0.5)

    def test_stop_when_contact_is_next(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, self.cluster(JACKAL_FRONT_M + 0.08, 0.0), 0.05)
        self.assertEqual((v, w, st), (0.0, 0.0, STOP))

    def test_escape_allowed_when_moving_away(self):
        # point 0.05 m behind the rear: driving forward increases the distance
        v, w, st, _ = self.m.filter(0.4, 0.0, self.cluster(-JACKAL_REAR_M - 0.05, 0.0), 0.05)
        self.assertEqual(st, ESCAPE)
        self.assertAlmostEqual(v, 0.2)

    def test_single_stray_return_is_ignored(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, np.array([[JACKAL_FRONT_M + 0.05, 0.0]]), 0.05)
        self.assertEqual(st, FREE)

    def test_points_inside_the_body_are_ignored(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, self.cluster(0.0, 0.0), 0.05)
        self.assertEqual(st, FREE)

    def test_polygon_distance(self):
        P = as_ccw(JACKAL)
        hl, hw = JACKAL_FRONT_M, JACKAL_HALF_WIDTH_M
        d = polygon_distance([[hl + 1.0, 0.0], [0.0, 0.0], [hl + 0.3, hw + 0.4]], P)
        self.assertAlmostEqual(d[0], 1.0, places=6)
        self.assertEqual(d[1], 0.0)
        self.assertAlmostEqual(d[2], 0.5, places=6)


class TestCostGrid(unittest.TestCase):
    def test_reachable_is_dwa_s_own_rule(self):
        g = costmap(wall_points(1.0), 0.0, 0.0)
        m, ok = g.reachable(0.0, 0.0)
        self.assertTrue(ok)
        self.assertTrue(g.mask_at(m, [(0.3, 0.0)])[0])
        self.assertFalse(g.mask_at(m, [(0.6, 0.0)])[0])      # keep-out band of the wall
        self.assertFalse(g.mask_at(m, [(2.5, 0.0)])[0])      # behind the wall: not connected
        q = g.nearest_true(m, 0.9, 0.0, 0.6)
        self.assertLess(q[0], 1.0 - R_ROBOT)
        self.assertIsNone(g.nearest_true(m, 2.5, 0.0, 0.3))
        m2, ok2 = g.reachable(0.7, 0.0)                      # start inside the band
        self.assertFalse(ok2)
        m3, ok3 = g.reachable(0.5, 0.0, start_radius=0.2)
        self.assertTrue(ok3 and m3.any())

    def test_lookup_and_lethal_points(self):
        g = grid_from_points([(1.0, 0.0)], 0.0, 0.0, size=4.0, res=0.05)
        self.assertEqual(g.cost_at([(1.0, 0.0), (0.0, 0.0), (9.0, 9.0)]).tolist(), [LETHAL, 0, -2])
        L = g.lethal_points()
        self.assertEqual(len(L), 1)
        self.assertAlmostEqual(L[0, 0], 1.025, places=6)
        self.assertEqual(len(g.lethal_points(0.0, 0.0, 0.5)), 0)

    def test_from_occupancy_layout(self):
        # row-major, origin bottom-left, like nav_msgs/OccupancyGrid
        data = [0, 0, 0, 0, 0, 100]
        g = CostGrid(data, 3, 2, 1.0, -1.0, -1.0)
        self.assertEqual(g.cost_at([(1.5, 0.5)]).tolist(), [100])
        self.assertTrue(g.contains(1.9, 0.9))
        self.assertFalse(g.contains(2.0, 0.0))


class TestConfigRules(unittest.TestCase):
    """Guard for the PhD rule: DAGA is the only global planner, DWA the only local planner."""

    @classmethod
    def setUpClass(cls):
        cls.cfg = {}
        for f in glob.glob(os.path.join(PKG, 'config', 'nav', '*.yaml')):
            cls.cfg[os.path.basename(f)] = yaml.safe_load(read(f))

    def test_only_daga_and_dwa(self):
        mb = self.cfg['move_base.yaml']
        self.assertEqual(mb['base_global_planner'], 'daga_jackal/DagaPathPlanner')
        self.assertEqual(mb['base_local_planner'], 'dwa_local_planner/DWAPlannerROS')
        # > 0 only makes move_base fetch the newest part of the DAGA route from the plugin, which
        # plans nothing (test_plugin_does_not_plan)
        self.assertGreater(mb['planner_frequency'], 0.0)
        self.assertLessEqual(mb['planner_frequency'], 5.0)
        self.assertFalse(mb['clearing_rotation_allowed'])
        types = [b['type'] for b in mb['recovery_behaviors']]
        self.assertEqual(types, ['clear_costmap_recovery/ClearCostmapRecovery'])
        text = ' '.join(read(f) for f in glob.glob(os.path.join(PKG, 'config', 'nav', '*.yaml')))
        text += ' '.join(read(f) for f in glob.glob(os.path.join(PKG, 'launch', '*nav*.launch')))
        text += ' '.join(read(f) for f in glob.glob(os.path.join(PKG, 'launch', 'include', '*.launch')))
        for forbidden in ('navfn', 'global_planner/GlobalPlanner', 'carrot_planner', 'teb_local_planner',
                          'RotateRecovery', 'move_slow_and_clear', 'base_local_planner/TrajectoryPlannerROS'):
            self.assertNotIn(forbidden, text)

    def test_footprint_is_the_jackal_body(self):
        """The Jackal's published outer size, 0.508 x 0.430 m, about base_link in its middle."""
        fp = np.array(self.cfg['footprint.yaml']['footprint'])
        self.assertAlmostEqual(fp[:, 0].max(), 0.254, places=6)
        self.assertAlmostEqual(fp[:, 0].min(), -0.254, places=6)
        self.assertAlmostEqual(fp[:, 1].max(), 0.215, places=6)
        self.assertAlmostEqual(fp[:, 1].min(), -0.215, places=6)
        # the default of the collision monitor (no ~footprint) is the same rectangle
        self.assertTrue(np.allclose(as_ccw(fp), as_ccw(jackal_footprint())))
        self.assertEqual((JACKAL_FRONT_M, JACKAL_REAR_M, JACKAL_HALF_WIDTH_M), (0.254, 0.254, 0.215))
        mon = read(os.path.join(PKG, 'scripts', 'collision_monitor.py'))
        self.assertIn("g('~footprint', None) or jackal_footprint()", mon)
        # the simulated Jackal is not larger than that rectangle (wheels, chassis, fenders)
        simple = read(os.path.join(PKG, 'urdf', 'jackal_simple.urdf.xacro'))
        for name, value in (('dj_wheelbase', 0.262), ('dj_track', 0.37559), ('dj_wheel_radius', 0.098),
                            ('dj_wheel_width', 0.040), ('dj_chassis_length', 0.420), ('dj_chassis_width', 0.310)):
            self.assertIn('name="%s" value="%s"' % (name, ('%.5f' % value).rstrip('0')), simple.replace('0.040', '0.04').replace('0.420', '0.42').replace('0.310', '0.31'))
        self.assertLessEqual(0.262 / 2 + 0.098, 0.254)             # wheels inside the length
        self.assertLessEqual(0.37559 / 2 + 0.040 / 2, 0.215)       # and inside the width

    def test_costmap_circle_covers_the_body_and_the_monitor_stop_margin(self):
        """DWA plans with a circle (a circle can always turn on the spot). It must be at least the
        body's corner circle + the collision monitor's stop margin, or DWA could turn a corner into
        the monitor's stop zone and jam (seen in the headless run of 2026-12-15)."""
        fp = self.cfg['costmap_footprint.yaml']
        self.assertNotIn('footprint', fp)
        corner = float(np.hypot(*np.array(self.cfg['footprint.yaml']['footprint']).T).max())
        self.assertAlmostEqual(corner, 0.333, places=3)
        self.assertGreaterEqual(fp['robot_radius'], corner + self.cfg['collision_monitor.yaml']['stop_margin_m'])
        self.assertNotIn('footprint_padding', self.cfg['footprint.yaml'])     # body only: used by the monitor
        stack = read(os.path.join(PKG, 'launch', 'include', 'jackal_nav_stack.launch'))
        self.assertEqual(stack.count('costmap_footprint.yaml'), 2)            # local + global costmap
        self.assertEqual(len(re.findall(r'/footprint\.yaml', stack)), 1)      # collision monitor

    def test_one_foot_clearance(self):
        fp = self.cfg['costmap_footprint.yaml']
        body = np.array(self.cfg['footprint.yaml']['footprint'])
        half_width = float(np.abs(body[:, 1]).max())
        side = fp['robot_radius'] + fp['footprint_padding'] - half_width     # DWA limit beside the wheels
        self.assertGreater(side, 0.30)       # 0.335 m: the Jackal's body inside the Pixhawk rover's circle
        self.assertLess(side, 0.36)
        # the circle is the one of the Pixhawk rover, on purpose (costmap_footprint.yaml)
        self.assertEqual(fp['robot_radius'], 0.55)
        # the soft 1 ft rule is the collision monitor's: half speed inside body + 1 ft. With the
        # Jackal's narrower body DWA's own limit beside the wheels is already beyond that foot,
        # so beside a wall the monitor does not slow a robot that DWA keeps on its line.
        slow = self.cfg['collision_monitor.yaml']['slow_margin_m']
        self.assertAlmostEqual(slow, 0.305)
        self.assertGreaterEqual(side, slow)
        # escaping from a keep-out band: the smaller circle still holds the whole body
        self.assertGreaterEqual(self.cfg['jackal_nav.yaml']['escape_radius_m'], float(np.hypot(*body.T).max()))
        infl = self.cfg['costmap_common.yaml']['inflation_layer']
        self.assertGreater(infl['inflation_radius'], fp['robot_radius'] + 0.3)

    def test_obstacles_are_marked_only_well_inside_the_local_costmap(self):
        """If the costmap marks obstacles up to its edge, the point where the route leaves the window
        can lie inside an obstacle and DWA gives up metres too early (seen 2026-12-15)."""
        scan = self.cfg['costmap_common.yaml']['obstacle_layer']['scan']
        half = self.cfg['local_costmap.yaml']['local_costmap']['width'] / 2.0
        self.assertLessEqual(scan['obstacle_range'], half - 1.0)
        self.assertGreater(scan['raytrace_range'], scan['obstacle_range'])
        self.assertLessEqual(self.cfg['jackal_nav.yaml']['block_lookahead_m'], scan['obstacle_range'])
        g = self.cfg['jackal_nav.yaml']
        self.assertLessEqual(g['target_lookahead_m'], scan['obstacle_range'])
        self.assertLess(g['target_reach_m'], half - 0.3)     # the DWA target is always inside the costmap

    def test_dwa_keeps_the_whole_daga_route(self):
        dwa = self.cfg['dwa_local_planner.yaml']['DWAPlannerROS']
        self.assertFalse(dwa['prune_plan'])                # pruning dropped the route 1 m off it
        self.assertGreaterEqual(dwa['min_vel_trans'], 0.1)  # 0.05: crept 15 s beside a box in Gazebo
        self.assertLess(dwa['min_vel_trans'], dwa['max_vel_x'] / 2.0)
        # free route: path weight on top (the rover stays on the DAGA line) ...
        self.assertGreaterEqual(dwa['path_distance_bias'], dwa['goal_distance_bias'])
        # ... obstacle on the route: goal weight on top (DWA goes round it), set by the supervisor
        nav = self.cfg['jackal_nav.yaml']
        self.assertTrue(nav['pass_enabled'])
        self.assertGreater(nav['pass_goal_bias'], nav['pass_path_bias'])
        self.assertGreater(nav['pass_off_s'], 0.5)

    def test_latlon_model_is_the_pixhawks(self):
        from daga_jackal import geo
        nav = self.cfg['jackal_nav.yaml']
        self.assertEqual(nav['latlon_model'], 'ardupilot')
        self.assertIn(nav['latlon_model'], geo.MODELS)
        sup = read(os.path.join(PKG, 'scripts', 'jackal_nav_supervisor.py'))
        self.assertIn("geo.set_model(g('~latlon_model', 'ardupilot'))", sup)
        fcu = read(os.path.join(PKG, 'scripts', 'sim_fake_jackal.py'))   # a fake Pixhawk is ArduPilot
        self.assertEqual(fcu.count('geo.enu_to_ll_ap('), 2)
        self.assertNotIn('geo.enu_to_ll(', fcu)

    def test_dwa_never_reverses(self):
        dwa = self.cfg['dwa_local_planner.yaml']['DWAPlannerROS']
        self.assertEqual(dwa['min_vel_x'], 0.0)
        self.assertEqual(dwa['max_vel_y'], 0.0)

    def test_supervisor_reroute_rules(self):
        g = self.cfg['jackal_nav.yaml']
        self.assertEqual(g['block_persist_s'], 2.0)
        self.assertEqual(g['reroute_cooldown_s'], 10.0)
        self.assertEqual(g['obstacle_center_offset_m'], 1.0)
        self.assertEqual(g['max_reroutes_without_progress'], 3)
        self.assertGreaterEqual(g['block_half_width_m'], self.cfg['costmap_footprint.yaml']['robot_radius'])
        self.assertNotIn('front_sector_deg', g)            # blocker = only an obstacle ON the route

    def test_plugin_does_not_plan(self):
        src = read(os.path.join(PKG, 'src', 'daga_path_planner.cpp'))
        code = re.sub(r'//[^\n]*', '', src)
        for word in ('getCost', 'getCostmap', 'astar', 'dijkstra', 'navfn', 'potential'):
            self.assertNotIn(word.lower(), code.lower())


class TestSimWalls(unittest.TestCase):
    """The walls of the headless test world stand where the Gazebo worlds of this package have
    them, and that is where the Pixhawk places the lat/lon DAGA has for their cells."""

    def setUp(self):
        from daga_jackal import geo, simworld
        self.geo = geo
        self.world = simworld.World()
        if not simworld.add_daga_map(self.world, 1):
            self.skipTest('daga_jackal is not in this workspace')
        from daga_jackal import daga_geo
        if getattr(daga_geo, 'SIM_LATLON_MODEL', 'wgs84') != 'ardupilot':
            self.skipTest('this daga_jackal places its walls in WGS-84 metres')
        self.g = daga_geo
        self.cfg = daga_geo.map_config(1)
        self.cal = daga_geo.compute_calibration(self.cfg)

    def pixhawk_metres(self, row, col):
        """grid -> lat/lon as DAGA gives it -> metres as the Pixhawk (ArduPilot) gives them."""
        ref = self.cfg['refGps']
        e, n = self.g.grid_to_enu(float(row), float(col), self.cfg, self.cal)
        lat, lon = self.g.local_enu_to_wgs84(ref[0], ref[1], e, n)
        return self.geo.ll_to_enu_ap(ref[0], ref[1], lat, lon)

    def test_every_wall_cell_at_dagas_latlon(self):
        G = self.g.load_binary_map(self.cfg)
        cells = [(r + 1, c + 1) for r in range(len(G)) for c in range(len(G[r])) if G[r][c]]
        self.assertEqual(len(cells), len(self.world.boxes))
        worst = 0.0
        for (r, c), box in zip(cells, self.world.boxes):
            x, y = self.pixhawk_metres(r, c)
            worst = max(worst, math.hypot(x - box[0], y - box[1]))
        self.assertLess(worst, 1e-3)

    def test_daga_route_touches_the_wall_corners_and_does_not_cut_them(self):
        # DAGA legs pass through the corner point shared by four cells, past a single wall
        # cell (on the map of 2026-12-10 e.g. (24,28) -> (23,29) past wall cell (23,28)). With
        # the walls in WGS-84 metres such a point lay 0.07 m inside the wall as the Pixhawk
        # places the route. The corners are taken from the map file itself, so that an edited
        # map (the user's new map 1 of 2026-12-16) is checked as it is.
        G = self.g.load_binary_map(self.cfg)
        n = len(G)
        corners = [(r, c) for r in range(1, n) for c in range(1, n)
                   if G[r - 1][c - 1] + G[r - 1][c] + G[r][c - 1] + G[r][c] == 1]
        self.assertGreater(len(corners), 5)
        for r, c in corners:                                     # 1-based: point (r + .5, c + .5)
            d = self.world.min_center_distance(*self.pixhawk_metres(r + 0.5, c + 0.5))
            self.assertLess(abs(d), 0.01, 'corner point (%.1f, %.1f): %.3f m' % (r + 0.5, c + 0.5, d))
            wall = [(rr, cc) for rr in (r, r + 1) for cc in (c, c + 1) if G[rr - 1][cc - 1]][0]
            for row, col in ((wall[0], 2 * c + 1 - wall[1]), (2 * r + 1 - wall[0], wall[1])):
                d = self.world.min_center_distance(*self.pixhawk_metres(row, col))   # the free cells of that leg
                self.assertAlmostEqual(d, 0.50, delta=0.01)

    def test_one_cell_is_not_square_in_pixhawk_metres(self):
        hx, hy = self.world.boxes[0][2], self.world.boxes[0][3]
        scale = self.cfg['rho'] * self.cal['scaleFactor']
        self.assertAlmostEqual(2 * hx / scale, 1.0051, delta=0.0003)   # along rows (north-south)
        self.assertAlmostEqual(2 * hy / scale, 0.9994, delta=0.0003)   # along columns (east-west)


class TestEnableGate(unittest.TestCase):
    """The operator's enable: the Jackal's replacement for "armed + GUIDED"."""

    def test_latch_is_off_until_asked_and_ends_with_the_mission(self):
        g = EnableGate('latch')
        self.assertEqual(g.state(0.0), (False, 'not enabled'))
        self.assertEqual(g.set(True, 'service'), (True, 'enabled'))
        self.assertTrue(g.state(1.0)[0])
        g.mission_status('WAITING_ROUTE')
        g.mission_status('EN_ROUTE wp=1/4')
        self.assertTrue(g.state(2.0)[0])
        g.mission_status('GOAL_REACHED mission_id=7 dist=0.2')
        self.assertFalse(g.state(3.0)[0])                      # the next route does not start by itself
        self.assertTrue(any('mission ended' in e for e in g.events))
        g.set(True)
        g.mission_status('GOAL_REACHED mission_id=7 dist=0.2')   # the same latched text again: no second drop
        self.assertTrue(g.state(4.0)[0])

    def test_first_status_seen_does_not_drop_the_enable(self):
        g = EnableGate('latch')
        g.set(True)
        g.mission_status('GOAL_REACHED mission_id=3')           # an old latched message at start-up
        self.assertTrue(g.state(0.0)[0])

    def test_joystick_buttons_in_latch_mode(self):
        g = EnableGate('latch', joy_enable_button=9, joy_stop_button=1)
        b = [0] * 12
        g.joy(b, 0.0)
        self.assertFalse(g.state(0.0)[0])
        b[9] = 1
        g.joy(b, 0.1)
        self.assertTrue(g.state(0.1)[0])
        b[9] = 0
        g.joy(b, 0.2)
        self.assertTrue(g.state(5.0)[0])                        # latched: stays on, the joystick may go silent
        b[1] = 1
        g.joy(b, 5.1)
        self.assertFalse(g.state(5.1)[0])
        b[9] = 1                                                # stop wins while both are pressed
        g.joy(b, 5.2)
        self.assertFalse(g.state(5.2)[0])

    def test_hold_mode_is_a_dead_man(self):
        with self.assertRaises(ValueError):
            EnableGate('hold')                                   # needs a button
        g = EnableGate('hold', joy_enable_button=4, joy_timeout_s=0.5)
        self.assertEqual(g.set(True)[0], False)                  # not by service
        b = [0] * 8
        b[4] = 1
        g.joy(b, 10.0)
        self.assertTrue(g.state(10.2)[0])
        self.assertEqual(g.state(10.6), (False, 'joystick not heard'))    # pad out of range / flat
        g.joy(b, 11.0)
        self.assertTrue(g.state(11.0)[0])
        b[4] = 0
        g.joy(b, 11.1)
        self.assertEqual(g.state(11.1), (False, 'enable button not held'))
        g.mission_status('EN_ROUTE')
        g.mission_status('GOAL_REACHED')                         # nothing to drop in hold mode

    def test_operator_driving_by_hand_closes_the_gate(self):
        g = EnableGate('latch', teleop_pause_s=1.0)
        g.set(True)
        g.teleop(20.0)
        self.assertEqual(g.state(20.5), (False, 'operator drives by hand'))
        self.assertEqual(g.state(22.0), (False, 'not enabled'))  # and the latch is gone: enable again
        a = EnableGate('auto', teleop_pause_s=1.0)               # simulation: pauses, then goes on
        a.teleop(20.0)
        self.assertFalse(a.state(20.5)[0])
        self.assertTrue(a.state(21.5)[0])

    def test_estop_closes_the_gate_and_drops_the_latch(self):
        g = EnableGate('latch')
        g.set(True)
        g.set_estop(True)
        self.assertEqual(g.state(0.0), (False, 'e-stop'))
        self.assertEqual(g.set(True), (False, 'e-stop is active'))
        g.set_estop(False)
        self.assertEqual(g.state(1.0), (False, 'not enabled'))

    def test_unknown_mode_is_refused(self):
        with self.assertRaises(ValueError):
            EnableGate('always')

    def test_command_limits(self):
        ok = dict(drive=True, drive_recv=9.9, pose_recv=9.9, fcu_connected=True)
        self.assertEqual(limit_command(10.0, (0.4, 0.3), 9.9, **ok), (0.4, 0.3, ''))
        self.assertEqual(limit_command(10.0, (0.9, -2.0), 9.9, **ok)[:2], (0.5, -1.0))       # clamped
        self.assertEqual(limit_command(10.0, (-0.3, 0.0), 9.9, **ok)[:2], (0.0, 0.0))        # never reverse
        self.assertEqual(limit_command(10.0, (0.4, 0.0), 9.0, **ok)[2], 'no fresh command')
        self.assertEqual(limit_command(10.0, (float('nan'), 0.0), 9.9, **ok)[2], 'command not finite')
        self.assertEqual(limit_command(10.0, (0.4, 0.0), 9.9, True, 9.9, 9.0, True)[2], 'pose stale')
        self.assertEqual(limit_command(10.0, (0.4, 0.0), 9.9, False, 9.9, 9.9, True)[2],
                         'supervisor does not allow driving')
        self.assertEqual(limit_command(10.0, (0.4, 0.0), 9.9, True, 9.0, 9.9, True)[2],
                         'supervisor does not allow driving')                             # supervisor silent
        self.assertEqual(limit_command(10.0, (0.4, 0.0), 9.9, True, 9.9, 9.9, False)[2],
                         'Pixhawk (position) not connected')
        for v, w, why in (limit_command(10.0, (0.4, 0.3), 9.0, **ok), limit_command(10.0, None, None, **ok)):
            self.assertEqual((v, w), (0.0, 0.0))

    def test_map_to_odom_puts_the_robot_at_the_pixhawk_pose(self):
        """tf_mode map_to_odom: map -> odom, composed with the Jackal's odom -> base_link, must give
        the Pixhawk pose again."""
        for mb, ob in (((12.0, -3.0, 1.2), (4.0, 2.0, -0.4)), ((0.0, 0.0, 3.1), (-7.5, 1.0, -3.0)),
                       ((5.0, 5.0, 0.0), (5.0, 5.0, 0.0))):
            x, y, th = map_to_odom(mb, ob)
            c, s_ = math.cos(th), math.sin(th)
            bx, by = x + c * ob[0] - s_ * ob[1], y + s_ * ob[0] + c * ob[1]
            self.assertAlmostEqual(bx, mb[0], places=9)
            self.assertAlmostEqual(by, mb[1], places=9)
            self.assertAlmostEqual(math.sin(th + ob[2] - mb[2]), 0.0, places=9)
            self.assertAlmostEqual(math.cos(th + ob[2] - mb[2]), 1.0, places=9)


class TestJackalWiring(unittest.TestCase):
    """What makes this package a Jackal stack and nothing else: the Pixhawk only reports the
    position, the Jackal's own base is driven through /cmd_vel, and no file of another package
    is used."""

    def test_nothing_commands_the_pixhawk(self):
        for f in glob.glob(os.path.join(PKG, 'scripts', '*.py')):
            code = read(f)
            for word in ('setpoint_raw', 'setpoint_velocity', '/mavros/cmd/arming', '/mavros/set_mode',
                         'CommandBool', 'SetMode', 'rc/override', 'mission/push'):
                self.assertNotIn(word, code, '%s in %s' % (word, os.path.basename(f)))

    def test_simulated_pixhawk_has_no_motor_output(self):
        params = dict(l.split()[:2] for l in read(os.path.join(PKG, 'config', 'sim', 'jackal_sitl.params'))
                      .splitlines() if l.strip() and not l.startswith('#'))
        self.assertEqual((params['SERVO1_FUNCTION'], params['SERVO3_FUNCTION']), ('0', '0'))
        for name in ('OA_TYPE', 'AVOID_ENABLE', 'FENCE_ENABLE'):
            self.assertEqual(params[name], '0')
        model = read(os.path.join(PKG, 'urdf', 'jackal_daga.urdf.xacro'))
        code = re.sub(r'<!--.*?-->', '', model, flags=re.S)
        self.assertIn('libArduPilotPlugin.so', code)
        self.assertNotIn('<control', code)                       # the plugin reports, it moves nothing
        self.assertIn('<imuName>daga_imu_sensor</imuName>', code)
        self.assertIn('<sensor name="daga_imu_sensor" type="imu">', code)
        self.assertIn('jackal_sitl.params', read(os.path.join(PKG, 'scripts', 'sim_start_sitl.sh')))

    def test_simulated_base_is_driven_like_the_real_one(self):
        ctl = yaml.safe_load(read(os.path.join(PKG, 'config', 'sim', 'control.yaml')))
        c = ctl['jackal_velocity_controller']
        self.assertEqual(c['type'], 'diff_drive_controller/DiffDriveController')
        self.assertEqual(c['left_wheel'], ['front_left_wheel', 'rear_left_wheel'])
        self.assertEqual(c['right_wheel'], ['front_right_wheel', 'rear_right_wheel'])
        self.assertFalse(c['enable_odom_tf'])                    # the position is the Pixhawk's
        simple = read(os.path.join(PKG, 'urdf', 'jackal_simple.urdf.xacro'))
        for wheel in c['left_wheel'] + c['right_wheel']:
            self.assertIn('prefix="%s"' % wheel.replace('_wheel', ''), simple)
        self.assertIn('hardware_interface/VelocityJointInterface', simple)
        mux = yaml.safe_load(read(os.path.join(PKG, 'config', 'sim', 'twist_mux.yaml')))
        prio = dict((t['topic'], t['priority']) for t in mux['topics'])
        self.assertEqual(prio['cmd_vel'], min(prio.values()))    # the navigation has the LOWEST priority
        bridge = yaml.safe_load(read(os.path.join(PKG, 'config', 'nav', 'base_bridge.yaml')))
        self.assertEqual(bridge['cmd_out'], '/cmd_vel')
        self.assertEqual(sorted(bridge['teleop_topics']),
                         sorted('/' + t for t in prio if t != 'cmd_vel'))
        self.assertEqual(bridge['estop_topic'], '/' + mux['locks'][0]['topic'])

    def test_enable_defaults(self):
        bridge = yaml.safe_load(read(os.path.join(PKG, 'config', 'nav', 'base_bridge.yaml')))
        self.assertEqual(bridge['enable_mode'], 'latch')
        self.assertNotIn('allow_auto_enable', bridge)
        node = read(os.path.join(PKG, 'scripts', 'jackal_base_bridge.py'))
        self.assertIn("g('~allow_auto_enable', False)", node)
        real = read(os.path.join(PKG, 'launch', 'jackal_nav.launch'))
        self.assertNotIn('allow_auto_enable', real)              # a real robot cannot be put on "auto"
        self.assertIn('<arg name="enable_mode" default="latch"/>', real)
        for f in ('jackal_nav_sim.launch', 'jackal_nav_fake.launch'):
            self.assertIn('<arg name="allow_auto_enable" value="true"/>', read(os.path.join(PKG, 'launch', f)))
        nav = self.nav = yaml.safe_load(read(os.path.join(PKG, 'config', 'nav', 'jackal_nav.yaml')))
        self.assertEqual(nav['enable_topic'], '/jackal_base_bridge/enabled')
        for other in ('/guided_nav', '/mavros_bridge'):          # never together with the Pixhawk-rover stack
            self.assertIn(other, nav['conflicting_nodes'])
        sup = read(os.path.join(PKG, 'scripts', 'jackal_nav_supervisor.py'))
        self.assertNotIn('.armed', sup)
        self.assertNotIn("'GUIDED'", sup)

    def test_every_launched_script_exists_and_can_be_started(self):
        """roslaunch starts a script of the source folder only if it is executable."""
        seen = set()
        for f in glob.glob(os.path.join(PKG, 'launch', '*.launch')) + glob.glob(os.path.join(PKG, 'launch', 'include', '*.launch')):
            text = read(f)
            seen.update(re.findall(r'pkg="daga_jackal"\s+type="([^"]+)"', text))
            seen.update(re.findall(r'find daga_jackal\)/scripts/([A-Za-z0-9_.]+)', text))
        self.assertIn('jackal_base_bridge.py', seen)
        self.assertIn('jackal_urdf.py', seen)
        for name in sorted(seen):
            path = os.path.join(PKG, 'scripts', name)
            self.assertTrue(os.path.isfile(path), name + ' is missing')
            self.assertTrue(os.access(path, os.X_OK), name + ' is not executable')
        cmake = read(os.path.join(PKG, 'CMakeLists.txt'))
        for name in sorted(seen):
            self.assertIn('scripts/' + name, cmake)
        # a shell script listed as a Python program gets a Python relay in devel that cannot run
        py_block = cmake[cmake.index('catkin_install_python('):]
        py_block = py_block[:py_block.index(')')]
        self.assertNotIn('.sh', py_block)
        self.assertIn('install(PROGRAMS scripts/sim_start_sitl.sh', cmake)

    def test_package_uses_no_file_of_the_other_packages(self):
        """Independent: nothing is found in, imported from or launched out of daga_guided_follower,
        daga_simulation or the old Jackal packages."""
        files = []
        for pat in ('launch/*.launch', 'launch/include/*.launch', 'scripts/*', 'src/daga_jackal/*.py',
                    'config/nav/*.yaml', 'config/sim/*', 'urdf/*', 'CMakeLists.txt', 'package.xml'):
            files += [f for f in glob.glob(os.path.join(PKG, pat)) if os.path.isfile(f)]
        self.assertGreater(len(files), 40)
        for f in files:
            text = read(f)
            for other in ('find daga_guided_follower', 'find daga_simulation', 'pkg="daga_guided_follower"',
                          'pkg="daga_simulation"', 'find jackal_gazebo', 'find jackal_control',
                          'find jackal_gps_nav', 'find clssb02_jackal', 'kiti_description'):
                self.assertFalse(other in text, '%s in %s' % (other, os.path.basename(f)))
            self.assertIsNone(re.search(r'^\s*(import|from)\s+(daga_guided_follower|daga_simulation)\b', text, re.M),
                              'import of another package in %s' % os.path.basename(f))
        deps = re.findall(r'<(?:build_depend|exec_depend|depend)>([^<]+)<', read(os.path.join(PKG, 'package.xml')))
        for other in ('daga_guided_follower', 'daga_simulation', 'jackal_gazebo', 'jackal_control', 'jackal_gps_nav'):
            self.assertNotIn(other, deps)
        # the only use of Clearpath's model is optional (model:=stock / auto), inside the xacro
        users = [os.path.basename(f) for f in files if 'find jackal_description' in read(f)]
        self.assertEqual(users, ['jackal_daga.urdf.xacro'])


class TestRealRobotLaunch(unittest.TestCase):
    """jackal_nav.launch (the real Jackal): only listeners and the rate node besides the stack,
    live map, mission record, Pixhawk data rate."""

    def setUp(self):
        import xml.etree.ElementTree as ET
        self.root = ET.parse(os.path.join(PKG, 'launch', 'jackal_nav.launch')).getroot()
        self.args = dict((a.get('name'), a.get('default')) for a in self.root.findall('arg'))
        self.nodes = dict((n.get('name'), n) for n in self.root.findall('node'))

    def test_lidar_mount_is_the_same_assumption_as_in_the_simulation(self):
        import xml.etree.ElementTree as ET
        sim = ET.parse(os.path.join(PKG, 'launch', 'jackal_nav_sim.launch')).getroot()
        sim_args = dict((a.get('name'), a.get('default')) for a in sim.findall('arg'))
        model = read(os.path.join(PKG, 'urdf', 'jackal_daga.urdf.xacro'))
        for name in ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw'):
            self.assertEqual(float(self.args[name]), float(sim_args[name]))
            m = re.search(r'<xacro:arg name="%s" default="([-0-9.]+)"/>' % name, model)
            self.assertEqual(float(self.args[name]), float(m.group(1)))

    def test_only_listeners_and_the_rate_node_were_added(self):
        self.assertEqual(set(self.nodes), {'pixhawk_stream_rate', 'live_map', 'mission_recorder', 'jackal_nav_bag'})
        text = read(os.path.join(PKG, 'launch', 'jackal_nav.launch'))
        for sim_only in ('type="sim_', 'mock_matlab', 'gazebo_ros', 'jackal_urdf.py', 'robot_description'):
            self.assertNotIn(sim_only, text)
        self.assertEqual(self.args['tf_mode'], 'map_to_odom')    # the Jackal's own software stays as it is
        stack = read(os.path.join(PKG, 'launch', 'include', 'jackal_nav_stack.launch'))
        self.assertIn('unless="$(eval tf_mode == \'map_to_odom\')"', stack)      # no fixed map -> odom then
        self.assertEqual(stack.count('if="$(eval tf_mode == \'map_to_odom\')"'), 2)   # costmap + DWA frame

    def test_map_and_recorder_get_the_supervisors_topics(self):
        for name in ('live_map', 'mission_recorder'):
            maps = dict((r.get('from'), r.get('to')) for r in self.nodes[name].findall('remap'))
            self.assertEqual(maps['/jackal_sim/goal_status'], '/jackal_nav/goal_status')
        self.assertEqual(maps['/jackal_sim/events'], '/jackal_nav/events')
        self.assertIn('real_robot', self.args['missions_dir'])

    def test_slow_stream_is_asked_for_and_a_fast_one_left_alone(self):
        k = StreamRateKeeper(10.0)
        self.assertEqual(k.update(False, {POSITION: 0.0, EXTRA1: 0.0})[0], [])          # no Pixhawk yet
        self.assertEqual(k.update(True, {POSITION: 1.0, EXTRA1: 1.0})[0], [POSITION, EXTRA1])
        self.assertEqual(k.update(True, {POSITION: 9.8, EXTRA1: 4.0})[0], [EXTRA1])
        ask, text, warn = k.update(True, {POSITION: 9.8, EXTRA1: 25.0})                 # 25 Hz is not lowered
        self.assertEqual((ask, warn), ([], False))
        self.assertIn('OK', text)
        self.assertEqual(k.update(True, {POSITION: 10.0, EXTRA1: 10.0}), ([], '', False))   # said once

    def test_slow_link_gives_up_asking_and_warns_once(self):
        k = StreamRateKeeper(10.0, max_tries=3)
        low = {POSITION: 2.0, EXTRA1: 10.0}
        self.assertEqual([k.update(True, low)[0] for _ in range(3)], [[POSITION]] * 3)
        ask, text, warn = k.update(True, low)
        self.assertEqual((ask, warn), ([], True))
        self.assertIn('STILL too slow', text)
        self.assertEqual(k.update(True, low)[:2], ([], ''))
        k.update(False, low)                                                            # link lost: start again
        self.assertEqual(k.update(True, low)[0], [POSITION])


def tf7(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    """(tx, ty, tz, qx, qy, qz, qw) from a position and roll / pitch / yaw (the ROS fixed-axis order)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return (x, y, z, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def same_tf(a, b, tol=1e-9):
    """Two transforms equal (a quaternion and its negative are the same rotation)."""
    if max(abs(a[i] - b[i]) for i in range(3)) > tol:
        return False
    return min(max(abs(a[i] - b[i]) for i in range(3, 7)), max(abs(a[i] + b[i]) for i in range(3, 7))) <= tol


class TestTfLite(unittest.TestCase):
    """tf_lite.py: this package's own small TF (send one transform, read the latest one). It is
    what lets the same Python 3 nodes run on Noetic and on Melodic (no tf2_ros / tf2_py)."""

    def tree(self):
        t = tf_lite.TransformTree()
        t.set('map', 'odom', tf7(3.0, -2.0, 0.0, yaw=0.7), stamp=10.0)
        t.set('odom', 'base_link', tf7(1.5, 0.4, 0.0, yaw=-0.3), stamp=9.5)
        t.set('base_link', 'laser', tf7(0.12, 0.0, 0.23), static=True)
        t.set('base_link', 'imu_link', tf7(-0.1, 0.05, 0.1, roll=0.02, pitch=-0.03, yaw=1.2), static=True)
        return t

    def test_compose_and_inverse(self):
        a, b = tf7(1.0, 2.0, 0.5, 0.1, -0.2, 0.9), tf7(-0.4, 0.3, 0.2, -0.3, 0.25, -2.0)
        self.assertTrue(same_tf(tf_lite.compose(a, tf_lite.inverse(a)), tf_lite.IDENTITY))
        self.assertTrue(same_tf(tf_lite.compose(tf_lite.inverse(a), a), tf_lite.IDENTITY))
        ab = tf_lite.compose(a, b)
        self.assertTrue(same_tf(tf_lite.compose(tf_lite.inverse(a), ab), b))
        self.assertTrue(same_tf(tf_lite.inverse(ab), tf_lite.compose(tf_lite.inverse(b), tf_lite.inverse(a))))
        # a quarter turn to the left takes x to y; then the offset is added
        q = tf_lite.compose(tf7(1.0, 0.0, 0.0, yaw=math.pi / 2), tf7(2.0, 0.0, 0.0))
        self.assertTrue(same_tf(q, tf7(1.0, 2.0, 0.0, yaw=math.pi / 2)))
        self.assertAlmostEqual(tf_lite.yaw_of_quat(tf7(yaw=-2.5)[3:]), -2.5, places=12)

    def test_lookup_direct_chained_reversed_and_between_branches(self):
        t = self.tree()
        f = t.lookup('base_link', 'laser')                       # what the collision monitor asks for
        self.assertEqual((f.target, f.source), ('base_link', 'laser'))
        self.assertTrue(same_tf(f.translation + f.rotation, tf7(0.12, 0.0, 0.23)))
        self.assertIsNone(f.stamp)                               # a static mount has no age
        mb = t.lookup('map', 'base_link')
        want = tf_lite.compose(tf7(3.0, -2.0, 0.0, yaw=0.7), tf7(1.5, 0.4, 0.0, yaw=-0.3))
        self.assertTrue(same_tf(mb.translation + mb.rotation, want))
        self.assertAlmostEqual(mb.yaw, 0.4, places=12)
        self.assertEqual(mb.stamp, 9.5)                          # the older of the two moving links
        back = t.lookup('base_link', 'map')
        self.assertTrue(same_tf(back.translation + back.rotation, tf_lite.inverse(want)))
        side = t.lookup('laser', 'imu_link')                     # two children of base_link
        want_side = tf_lite.compose(tf_lite.inverse(tf7(0.12, 0.0, 0.23)),
                                    tf7(-0.1, 0.05, 0.1, roll=0.02, pitch=-0.03, yaw=1.2))
        self.assertTrue(same_tf(side.translation + side.rotation, want_side))
        same = t.lookup('laser', 'laser')
        self.assertTrue(same_tf(same.translation + same.rotation, tf_lite.IDENTITY))

    def test_point_is_mapped_the_way_the_collision_monitor_uses_it(self):
        """B = L . R^T + t with R, t from lookup(base_link, laser frame)."""
        t = tf_lite.TransformTree()
        mount = tf7(0.179, 0.01, 0.246, roll=math.pi, yaw=0.3)   # a LiDAR mounted upside down and turned
        t.set('base_link', 'laser', mount, static=True)
        f = t.lookup('base_link', 'laser')
        R, off = np.array(f.matrix()), np.array(f.translation)
        L = np.array([[1.0, 0.0, 0.0], [0.5, -2.0, 0.0], [-3.0, 0.25, 0.0]])
        B = L.dot(R.T) + off
        for i in range(len(L)):
            want = tf_lite.compose(mount, (L[i, 0], L[i, 1], L[i, 2], 0.0, 0.0, 0.0, 1.0))[:3]
            self.assertTrue(np.allclose(B[i], want, atol=1e-12))
        self.assertTrue(np.allclose(R.dot(R.T), np.eye(3), atol=1e-12))
        self.assertAlmostEqual(B[0][2], 0.246, places=12)        # a point on the scan plane stays at mount height

    def test_unknown_and_unconnected_frames_are_errors_not_guesses(self):
        t = self.tree()
        with self.assertRaises(tf_lite.TransformError):
            t.lookup('base_link', 'velodyne')
        with self.assertRaises(tf_lite.TransformError):
            tf_lite.TransformTree().lookup('odom', 'base_link')   # nothing received yet
        t.set('world2', 'thing', tf7(1.0), static=True)          # a second, separate tree
        with self.assertRaises(tf_lite.TransformError) as ctx:
            t.lookup('map', 'thing')
        self.assertIn('not connected', str(ctx.exception))

    def test_bad_transforms_are_refused_like_tf2_does(self):
        t = tf_lite.TransformTree()
        self.assertFalse(t.set('a', 'b', (0, 0, 0, 0, 0, 0, 0)))                  # all-zero quaternion
        self.assertFalse(t.set('a', 'b', (float('nan'), 0, 0, 0, 0, 0, 1)))
        self.assertFalse(t.set('a', 'b', (0, 0, 0, 0, 0, 0.5, 0.5)))              # not unit length
        self.assertFalse(t.set('a', 'a', tf7(1.0)))                               # a frame is not its own parent
        self.assertFalse(t.set('', 'b', tf7(1.0)))
        self.assertEqual((t.rejected, t.frames()), (5, []))
        self.assertTrue(t.set('a', 'b', (1, 0, 0, 0, 0, 0.001, 1.0)))             # within tf2's tolerance: normalised
        q = t.lookup('a', 'b').rotation
        self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=12)

    def test_newest_wins_slashes_do_not_matter_and_a_loop_does_not_hang(self):
        t = tf_lite.TransformTree()
        t.set('/odom', '/base_link', tf7(1.0), stamp=1.0)
        t.set('odom', 'base_link', tf7(2.0), stamp=2.0)
        self.assertEqual(t.lookup('odom', '/base_link').translation[0], 2.0)
        self.assertEqual(t.frames(), ['base_link', 'odom'])
        t.set('base_link', 'odom', tf7(5.0), stamp=3.0)           # nonsense from a wrong publisher: a loop
        try:
            t.lookup('odom', 'base_link')
        except tf_lite.TransformError:
            pass                                                  # either answer is fine, hanging is not

    def test_map_to_odom_closes_the_chain_on_the_pixhawk_pose(self):
        """The real Jackal: its own EKF gives odom -> base_link (drifting), the bridge adds
        map -> odom, and map -> base_link through TF must be the Pixhawk pose."""
        t = tf_lite.TransformTree()
        rs = np.random.RandomState(7)
        for _ in range(200):
            odom = (float(rs.uniform(-30, 30)), float(rs.uniform(-30, 30)), float(rs.uniform(-math.pi, math.pi)))
            pix = (float(rs.uniform(-80, 80)), float(rs.uniform(-80, 80)), float(rs.uniform(-math.pi, math.pi)))
            t.set('odom', 'base_link', tf7(odom[0], odom[1], 0.0, yaw=odom[2]), stamp=1.0)
            ob = t.lookup('odom', 'base_link')                    # as in jackal_base_bridge.pose_cb
            x, y, yaw = map_to_odom(pix, (ob.translation[0], ob.translation[1], ob.yaw))
            t.set('map', 'odom', tf7(x, y, 0.0, yaw=yaw), stamp=1.0)
            mb = t.lookup('map', 'base_link')
            self.assertAlmostEqual(mb.translation[0], pix[0], places=9)
            self.assertAlmostEqual(mb.translation[1], pix[1], places=9)
            self.assertAlmostEqual(math.sin(mb.yaw - pix[2]), 0.0, places=9)
            self.assertAlmostEqual(math.cos(mb.yaw - pix[2]), 1.0, places=9)

    def test_same_answers_as_tf2_on_random_trees(self):
        """Where the real tf2 can be imported (ROS Noetic), every lookup must agree with it.
        All moving links carry one stamp: tf2 answers "latest" at the newest time COMMON to the
        chain, tf_lite with the newest of each link; with one stamp the two are the same question.
        (The nodes only ever ask for one moving link, or for a static mount.)"""
        try:
            import rospy
            import tf2_py
            from geometry_msgs.msg import TransformStamped
        except Exception as e:                                    # Python 3 on Melodic: no tf2_py, by design
            self.skipTest('tf2 is not importable here: %r' % e)
        rs = np.random.RandomState(11)
        compared = 0
        for _trial in range(20):
            core, mine = tf2_py.BufferCore(rospy.Duration(60.0)), tf_lite.TransformTree()
            frames = ['f0']
            for i in range(1, 9):
                parent, child = frames[int(rs.randint(len(frames)))], 'f%d' % i
                v = tf7(*[float(c) for c in rs.uniform(-3, 3, 3)] + [float(c) for c in rs.uniform(-math.pi, math.pi, 3)])
                m = TransformStamped()
                m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, rospy.Time(100)
                (m.transform.translation.x, m.transform.translation.y, m.transform.translation.z,
                 m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w) = v
                static = bool(rs.randint(2))
                (core.set_transform_static if static else core.set_transform)(m, 'test')
                self.assertTrue(mine.set(parent, child, v, stamp=100.0, static=static))
                frames.append(child)
            for a in frames:
                for b in frames:
                    ref = core.lookup_transform_core(a, b, rospy.Time(0)).transform
                    got = mine.lookup(a, b)
                    self.assertTrue(same_tf(got.translation + got.rotation,
                                            (ref.translation.x, ref.translation.y, ref.translation.z, ref.rotation.x,
                                             ref.rotation.y, ref.rotation.z, ref.rotation.w), tol=1e-9), (a, b))
                    compared += 1
        self.assertEqual(compared, 20 * 81)

    def test_reader_takes_real_tf_messages(self):
        try:
            import genpy
            from geometry_msgs.msg import TransformStamped
            from tf2_msgs.msg import TFMessage
        except Exception as e:
            self.skipTest('ROS messages are not importable here: %r' % e)

        def msg(parent, child, v, sec):
            m = TransformStamped()
            m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, genpy.Time.from_sec(sec)
            (m.transform.translation.x, m.transform.translation.y, m.transform.translation.z,
             m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w) = v
            return m

        rd = tf_lite.TransformReader(subscribe=False)             # no ROS connection: fed by hand
        with self.assertRaises(tf_lite.TransformError):
            rd.lookup('base_link', 'laser')                       # timeout 0: answers at once
        rd.feed(TFMessage([msg('base_link', '/laser', tf7(0.12, 0.0, 0.23), 0.0)]), static=True)
        rd.feed(TFMessage([msg('odom', 'base_link', tf7(1.0, 2.0, 0.0, yaw=0.5), 50.25),
                           msg('base_link', 'front_left_wheel_link', tf7(0.13, 0.19, 0.03, pitch=1.0), 50.25)]))
        self.assertEqual(rd.received, 3)
        f = rd.lookup('odom', 'laser', timeout=0.2)
        self.assertTrue(same_tf(f.translation + f.rotation,
                                tf_lite.compose(tf7(1.0, 2.0, 0.0, yaw=0.5), tf7(0.12, 0.0, 0.23))))
        self.assertEqual(f.stamp, 50.25)


class TestBothRosReleases(unittest.TestCase):
    """The package has to run on ROS Noetic (Ubuntu 20.04, Python 3.8) AND on ROS Melodic (Ubuntu
    18.04: ROS itself Python 2.7, these nodes Python 3.6). Rules that keep it that way."""

    PY = sorted(glob.glob(os.path.join(PKG, 'scripts', '*.py')) + glob.glob(os.path.join(PKG, 'src', 'daga_jackal', '*.py')) +
                glob.glob(os.path.join(PKG, 'test', '*.py')) + [os.path.join(PKG, 'setup.py')])
    NODES = sorted(glob.glob(os.path.join(PKG, 'scripts', '*.py')) + glob.glob(os.path.join(PKG, 'src', 'daga_jackal', '*.py')))

    @staticmethod
    def dotted(node):
        import ast
        parts = []
        while isinstance(node, ast.Attribute):
            parts.append(node.attr)
            node = node.value
        if isinstance(node, ast.Name):
            parts.append(node.id)
            return '.'.join(reversed(parts))
        return None

    def test_every_file_is_python_3_6_syntax(self):
        import ast
        if sys.version_info < (3, 8):
            self.skipTest('this interpreter is the old one itself: importing the files is the check')
        self.assertGreater(len(self.PY), 25)
        for f in self.PY:
            ast.parse(read(f), f, feature_version=(3, 6))        # SyntaxError = newer syntax crept in

    def test_no_python_module_that_melodic_builds_for_python_2_only(self):
        import ast
        # compiled against Python 2 only on Melodic (tf2_py, PyKDL, cv_bridge) or importing one of those;
        # rosbag is plain Python but wants extra Python 3 modules there (Cryptodome, gnupg)
        compiled_for_py2_on_melodic = {'tf', 'tf2_ros', 'tf2_py', 'tf_conversions', 'tf2_geometry_msgs', 'tf2_kdl',
                                       'cv_bridge', 'PyKDL', 'rosbag'}
        for f in self.NODES:
            for node in ast.walk(ast.parse(read(f), f)):
                mods = []
                if isinstance(node, ast.Import):
                    mods = [a.name for a in node.names]
                elif isinstance(node, ast.ImportFrom) and node.module:
                    mods = [node.module]
                for m in mods:
                    self.assertNotIn(m.split('.')[0], compiled_for_py2_on_melodic, '%s imports %s' % (os.path.basename(f), m))

    def test_nothing_newer_than_python_3_6_from_the_standard_library(self):
        import ast
        newer_names = {      # name -> the Python that first had it
            'http.server.ThreadingHTTPServer': '3.7', 'time.time_ns': '3.7', 'time.monotonic_ns': '3.7',
            'time.perf_counter_ns': '3.7', 'datetime.fromisoformat': '3.7', 'datetime.datetime.fromisoformat': '3.7',
            'asyncio.run': '3.7', 'contextlib.nullcontext': '3.7', 'queue.SimpleQueue': '3.7',
            'math.dist': '3.8', 'math.prod': '3.8', 'math.isqrt': '3.8', 'math.comb': '3.8', 'math.perm': '3.8',
            'shlex.join': '3.8', 'functools.cached_property': '3.8', 'statistics.fmean': '3.8',
            'statistics.quantiles': '3.8', 'math.lcm': '3.9', 'math.nextafter': '3.9'}
        newer_modules = {'dataclasses': '3.7', 'contextvars': '3.7', 'importlib.resources': '3.7', 'zoneinfo': '3.9',
                         'graphlib': '3.9', 'tomllib': '3.11'}
        newer_keywords = {'capture_output': '3.7', 'text': '3.7', 'dirs_exist_ok': '3.8', 'missing_ok': '3.8',
                          'strict': '3.10'}
        newer_methods = {'removeprefix': '3.9', 'removesuffix': '3.9', 'isascii': '3.7', 'bit_count': '3.10'}
        for f in self.PY:
            name = os.path.basename(f)
            for node in ast.walk(ast.parse(read(f), f)):
                if isinstance(node, ast.Attribute):
                    self.assertNotIn(self.dotted(node), newer_names, name)
                    self.assertNotIn(node.attr, newer_methods, name)
                elif isinstance(node, ast.Import):
                    for a in node.names:
                        self.assertNotIn(a.name, newer_modules, name)
                elif isinstance(node, ast.ImportFrom) and node.module:
                    self.assertNotIn(node.module, newer_modules, name)
                    for a in node.names:
                        self.assertNotIn('%s.%s' % (node.module, a.name), newer_names, name)
                        self.assertNotIn('%s.%s' % (node.module, a.name), newer_modules, name)
                elif isinstance(node, ast.Call):
                    for kw in node.keywords:
                        self.assertNotIn(kw.arg, newer_keywords, '%s line %d' % (name, node.lineno))
                    if self.dotted(node.func) == 'math.hypot':      # more than two numbers needs Python 3.8
                        starred = any(isinstance(a, ast.Starred) for a in node.args)
                        self.assertTrue(starred or len(node.args) == 2, '%s line %d' % (name, node.lineno))
                    if isinstance(node.func, ast.Name):
                        self.assertNotEqual(node.func.id, 'breakpoint', name)

    def test_numpy_calls_exist_in_the_numpy_of_ubuntu_18_04(self):
        """Ubuntu 18.04 has numpy 1.13. Every numpy name the nodes use is on this list (checked by
        hand against numpy 1.13); a new name has to be checked before it is added here."""
        import ast
        in_numpy_1_13 = {
            'abs', 'all', 'allclose', 'any', 'arange', 'arctan2', 'argmax', 'argmin', 'array', 'asarray', 'clip',
            'concatenate', 'cos', 'cumsum', 'diff', 'exp', 'floor', 'frombuffer', 'full', 'hypot', 'inf', 'int16',
            'int32', 'int8', 'isfinite', 'ix_', 'max', 'maximum', 'mgrid', 'min', 'minimum', 'nan', 'nonzero',
            'partition', 'pi', 'random.RandomState', 'roll', 'round', 'searchsorted', 'sin', 'sqrt', 'stack', 'sum',
            'uint8', 'vstack', 'where', 'zeros', 'ones', 'empty', 'linspace', 'sign', 'ceil', 'isnan', 'argsort',
            'deg2rad', 'rad2deg', 'degrees', 'radians', 'float64', 'float32', 'bool_', 'ndarray', 'eye', 'dot'}
        newer_keywords = {'initial': '1.15', 'where': '1.17', 'prepend': '1.16', 'append': '1.16'}
        used = set()
        for f in self.NODES:
            for node in ast.walk(ast.parse(read(f), f)):
                if isinstance(node, ast.Attribute):
                    d = self.dotted(node)
                    if d and d.startswith('np.'):
                        used.add(d[3:])
                if isinstance(node, ast.Call):
                    d = self.dotted(node.func)
                    if d and d.startswith('np.'):
                        for kw in node.keywords:
                            self.assertNotIn(kw.arg, newer_keywords, '%s %s line %d' % (os.path.basename(f), d, node.lineno))
        used = set(u for u in used if not any(o.startswith(u + '.') for o in used))    # np.random.RandomState, not np.random
        self.assertGreater(len(used), 30)
        self.assertEqual(sorted(used - in_numpy_1_13), [])

    def test_nodes_start_with_python3_and_live_map_has_its_own_server_class(self):
        for f in glob.glob(os.path.join(PKG, 'scripts', '*.py')):
            self.assertEqual(read(f).split('\n')[0], '#!/usr/bin/env python3', os.path.basename(f))
            self.assertTrue(os.access(f, os.X_OK), os.path.basename(f))
        live = read(os.path.join(PKG, 'scripts', 'live_map.py'))
        self.assertIn('class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):', live)
        for node in ('jackal_base_bridge.py', 'collision_monitor.py'):
            text = read(os.path.join(PKG, 'scripts', node))
            self.assertIn('from daga_jackal import tf_lite', text)
            self.assertIn('tf_lite.TransformReader()', text)

    def test_package_xml_asks_for_the_right_python_packages_on_each_release(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(os.path.join(PKG, 'package.xml')).getroot()
        self.assertEqual(root.get('format'), '3')                # conditions need format 3 (Melodic's catkin reads it)

        def deps(ros_python_version):
            out = set()
            for d in root.findall('exec_depend'):
                cond = d.get('condition')
                if cond:
                    m = re.match(r'^\$ROS_PYTHON_VERSION == ([23])$', cond)
                    self.assertTrue(m, cond)
                    if m.group(1) != ros_python_version:
                        continue
                out.add(d.text)
            return out
        noetic, melodic = deps('3'), deps('2')
        self.assertIn('python3-rospkg', noetic)
        # on Melodic the plain python3-rospkg conflicts with python-rospkg: apt would remove ROS itself
        self.assertNotIn('python3-rospkg', melodic)
        for need in ('python3-rospkg-modules', 'python3-catkin-pkg-modules', 'python3-netifaces', 'python3-numpy', 'python3-yaml'):
            self.assertIn(need, melodic)
        self.assertEqual(noetic - melodic, {'python3-rospkg'})
        for both in ('tf2_msgs', 'tf2_ros', 'move_base', 'dwa_local_planner', 'mavros', 'actionlib', 'dynamic_reconfigure'):
            self.assertIn(both, noetic & melodic)

    def test_melodic_test_image_installs_exactly_the_readme_list(self):
        """test/melodic/Dockerfile is the stand-in for the Jackal's computer: it must install what
        README section 5.1 tells the user to install, no more and no less."""
        pat = re.compile(r'\b(?:python3|ros-melodic)-[a-z0-9-]+')
        docker = read(os.path.join(PKG, 'test', 'melodic', 'Dockerfile'))
        readme = read(os.path.join(PKG, 'README.md'))
        in_image = set(pat.findall(docker[docker.index('exactly the apt list'):]))
        block = readme[readme.index('sudo apt install python3-rospkg-modules'):]
        told = set(pat.findall(block[:block.index('```')]))
        self.assertEqual(in_image, told)
        self.assertGreaterEqual(len(told), 14)
        self.assertNotIn('python3-rospkg', told)             # the plain one would remove ROS Melodic
        self.assertNotIn('python3-catkin-pkg', told)
        xml = read(os.path.join(PKG, 'package.xml'))
        for dep in told:
            if dep.startswith('python3-'):
                self.assertIn('>%s</exec_depend>' % dep, xml)
        self.assertTrue(os.access(os.path.join(PKG, 'test', 'melodic', 'test_in_container.sh'), os.X_OK))

    def test_cpp_and_launch_files_use_nothing_newer_than_melodic_has(self):
        cmake = read(os.path.join(PKG, 'CMakeLists.txt'))
        self.assertIn('-std=c++14', cmake)                       # Melodic's compiler (GCC 7) and its ROS headers
        self.assertNotIn('c++17', cmake)
        self.assertIn('cmake_minimum_required(VERSION 3.0.2)', cmake)
        for f in glob.glob(os.path.join(PKG, 'launch', '*.launch')) + glob.glob(os.path.join(PKG, 'launch', 'include', '*.launch')):
            text = read(f)
            self.assertNotIn('$(dirname)', text, os.path.basename(f))        # read differently by the two roslaunch versions
        cpp = read(os.path.join(PKG, 'src', 'daga_path_planner.cpp')) + read(os.path.join(PKG, 'include', 'daga_jackal', 'daga_path_planner.h'))
        for newer in ('std::optional', 'std::string_view', 'std::filesystem', 'std::variant', 'if constexpr', '[[nodiscard]]'):
            self.assertNotIn(newer, cpp)


if __name__ == '__main__':
    unittest.main()
