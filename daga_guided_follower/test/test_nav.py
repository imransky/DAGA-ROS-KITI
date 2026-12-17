#!/usr/bin/env python3
"""Unit tests for Option A (move_base + DWA, DAGA = only global planner). No ROS needed:
    python3 -m unittest discover -s test -v        (from the package folder)

Covers the parts that are NOT move_base / DWA themselves:
  * nav_supervisor.py  (rules: goal, reroute triggers, cooldown, one request in flight, cap, stale)
  * collision.py       (safety filter: only slows down / stops, never steers)
  * costgrid.py        (read-only costmap view)
  * config/nav/*.yaml  (guard: no planner other than DAGA + DWA, body = 28 x 20 in, costmap circle,
                        and the settings the headless simulation of 2026-12-15 showed are needed)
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

from daga_guided_follower.collision import (APPROACH, ESCAPE, FREE, IDLE, SLOW, STALE, STOP,  # noqa: E402
                                            KITI_FRONT_M, KITI_HALF_WIDTH_M, KITI_REAR_M,
                                            CollisionMonitor, polygon_distance, kiti_footprint, as_ccw)
from daga_guided_follower.costgrid import INSCRIBED, LETHAL, CostGrid, grid_from_points, inflate  # noqa: E402
from daga_guided_follower.nav_supervisor import DONE, DRIVE, REROUTE_WAIT, NavSupervisorCore  # noqa: E402
from daga_guided_follower.stream_rate import EXTRA1, POSITION, StreamRateKeeper  # noqa: E402

KITI = kiti_footprint()          # the body as built (config/nav/footprint.yaml, v0.3.4)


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
        self.m = CollisionMonitor(KITI)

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
        v, w, st, info = self.m.filter(0.4, 0.0, self.cluster(0.0, KITI_HALF_WIDTH_M + 0.2), 0.05)
        self.assertEqual(st, SLOW)
        self.assertAlmostEqual(v, 0.2)
        self.assertAlmostEqual(info['d'], 0.2, places=2)

    def test_approach_scales_v_and_w_by_the_same_ratio(self):
        v, w, st, info = self.m.filter(0.5, 0.2, self.cluster(KITI_FRONT_M + 0.6, 0.0), 0.05)
        self.assertIn(st, (APPROACH, STOP))
        if st == APPROACH:
            self.assertAlmostEqual(w / v, 0.2 / 0.5, places=9)   # never steers
            self.assertLess(v, 0.5)

    def test_stop_when_contact_is_next(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, self.cluster(KITI_FRONT_M + 0.08, 0.0), 0.05)
        self.assertEqual((v, w, st), (0.0, 0.0, STOP))

    def test_escape_allowed_when_moving_away(self):
        # point 0.05 m behind the rear: driving forward increases the distance
        v, w, st, _ = self.m.filter(0.4, 0.0, self.cluster(-KITI_REAR_M - 0.05, 0.0), 0.05)
        self.assertEqual(st, ESCAPE)
        self.assertAlmostEqual(v, 0.2)

    def test_single_stray_return_is_ignored(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, np.array([[KITI_FRONT_M + 0.05, 0.0]]), 0.05)
        self.assertEqual(st, FREE)

    def test_points_inside_the_body_are_ignored(self):
        v, w, st, _ = self.m.filter(0.5, 0.0, self.cluster(0.0, 0.0), 0.05)
        self.assertEqual(st, FREE)

    def test_polygon_distance(self):
        P = as_ccw(KITI)
        hl, hw = KITI_FRONT_M, KITI_HALF_WIDTH_M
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
        self.assertEqual(mb['base_global_planner'], 'daga_guided_follower/DagaPathPlanner')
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

    def test_footprint_is_kiti_as_built(self):
        """v0.3.4: the body rectangle comes from the STL parts the robot is printed from (bumper to
        bumper, over the wheels), measured from the middle axle. It was 28 x 20 in until v0.3.3."""
        fp = np.array(self.cfg['footprint.yaml']['footprint'])
        self.assertAlmostEqual(fp[:, 0].max(), 0.326, places=6)
        self.assertAlmostEqual(fp[:, 0].min(), -0.314, places=6)
        self.assertAlmostEqual(fp[:, 1].max(), 0.279, places=6)
        self.assertAlmostEqual(fp[:, 1].min(), -0.279, places=6)
        # the default of the collision monitor (no ~footprint) is the same rectangle
        self.assertTrue(np.allclose(as_ccw(fp), as_ccw(kiti_footprint())))
        self.assertEqual((KITI_FRONT_M, KITI_REAR_M, KITI_HALF_WIDTH_M), (0.326, 0.314, 0.279))
        mon = read(os.path.join(PKG, 'scripts', 'collision_monitor.py'))
        self.assertIn("g('~footprint', None) or kiti_footprint()", mon)

    def test_costmap_circle_covers_the_body_and_the_monitor_stop_margin(self):
        """DWA plans with a circle (a circle can always turn on the spot). It must be at least the
        body's corner circle + the collision monitor's stop margin, or DWA could turn a corner into
        the monitor's stop zone and jam (seen in the headless run of 2026-12-15)."""
        fp = self.cfg['costmap_footprint.yaml']
        self.assertNotIn('footprint', fp)
        corner = float(np.hypot(*np.array(self.cfg['footprint.yaml']['footprint']).T).max())
        self.assertAlmostEqual(corner, 0.429, places=3)
        self.assertGreaterEqual(fp['robot_radius'], corner + self.cfg['collision_monitor.yaml']['stop_margin_m'])
        self.assertNotIn('footprint_padding', self.cfg['footprint.yaml'])     # body only: used by the monitor
        stack = read(os.path.join(PKG, 'launch', 'include', 'guided_nav_stack.launch'))
        self.assertEqual(stack.count('costmap_footprint.yaml'), 2)            # local + global costmap
        self.assertEqual(len(re.findall(r'/footprint\.yaml', stack)), 1)      # collision monitor

    def test_one_foot_clearance(self):
        fp = self.cfg['costmap_footprint.yaml']
        body = np.array(self.cfg['footprint.yaml']['footprint'])
        half_width = float(np.abs(body[:, 1]).max())
        side = fp['robot_radius'] + fp['footprint_padding'] - half_width     # DWA limit beside the wheels
        self.assertGreater(side, 0.25)       # 0.27 m with the body as built (0.30 m with the 20 in width)
        self.assertLess(side, 0.36)
        # the soft 1 ft rule itself is the collision monitor's: half speed inside body + 1 ft,
        # and that zone reaches at least as far as the circle DWA drives with
        slow = self.cfg['collision_monitor.yaml']['slow_margin_m']
        self.assertAlmostEqual(slow, 0.305)
        self.assertGreaterEqual(half_width + slow, fp['robot_radius'])
        # escaping from a keep-out band: the smaller circle still holds the whole body
        self.assertGreaterEqual(self.cfg['guided_nav.yaml']['escape_radius_m'], float(np.hypot(*body.T).max()))
        infl = self.cfg['costmap_common.yaml']['inflation_layer']
        self.assertGreater(infl['inflation_radius'], fp['robot_radius'] + 0.3)

    def test_obstacles_are_marked_only_well_inside_the_local_costmap(self):
        """If the costmap marks obstacles up to its edge, the point where the route leaves the window
        can lie inside an obstacle and DWA gives up metres too early (seen 2026-12-15)."""
        scan = self.cfg['costmap_common.yaml']['obstacle_layer']['scan']
        half = self.cfg['local_costmap.yaml']['local_costmap']['width'] / 2.0
        self.assertLessEqual(scan['obstacle_range'], half - 1.0)
        self.assertGreater(scan['raytrace_range'], scan['obstacle_range'])
        self.assertLessEqual(self.cfg['guided_nav.yaml']['block_lookahead_m'], scan['obstacle_range'])
        g = self.cfg['guided_nav.yaml']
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
        nav = self.cfg['guided_nav.yaml']
        self.assertTrue(nav['pass_enabled'])
        self.assertGreater(nav['pass_goal_bias'], nav['pass_path_bias'])
        self.assertGreater(nav['pass_off_s'], 0.5)

    def test_latlon_model_is_the_pixhawks(self):
        from daga_guided_follower import geo
        nav = self.cfg['guided_nav.yaml']
        self.assertEqual(nav['latlon_model'], 'ardupilot')
        self.assertIn(nav['latlon_model'], geo.MODELS)
        sup = read(os.path.join(PKG, 'scripts', 'guided_nav_supervisor.py'))
        self.assertIn("geo.set_model(g('~latlon_model', 'ardupilot'))", sup)
        fcu = read(os.path.join(PKG, 'scripts', 'sim_fake_fcu.py'))      # a fake Pixhawk is ArduPilot
        self.assertEqual(fcu.count('geo.enu_to_ll_ap('), 2)
        self.assertNotIn('geo.enu_to_ll(', fcu)

    def test_dwa_never_reverses(self):
        dwa = self.cfg['dwa_local_planner.yaml']['DWAPlannerROS']
        self.assertEqual(dwa['min_vel_x'], 0.0)
        self.assertEqual(dwa['max_vel_y'], 0.0)

    def test_supervisor_reroute_rules(self):
        g = self.cfg['guided_nav.yaml']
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
    """v0.3.2: the walls of the headless test world stand where the Gazebo world of daga_simulation
    has them, and that is where the Pixhawk places the lat/lon DAGA has for their cells."""

    def setUp(self):
        from daga_guided_follower import geo, simworld
        self.geo = geo
        self.world = simworld.World()
        if not simworld.add_daga_map(self.world, 1):
            self.skipTest('daga_simulation is not in this workspace')
        from daga_simulation import daga_geo
        if getattr(daga_geo, 'SIM_LATLON_MODEL', 'wgs84') != 'ardupilot':
            self.skipTest('this daga_simulation places its walls in WGS-84 metres')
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


class TestRealRobotLaunch(unittest.TestCase):
    """guided_nav.launch (the real KITI), 2026-12-17: LiDAR where the 3D model has it, live map,
    mission record, Pixhawk data rate."""

    def setUp(self):
        import xml.etree.ElementTree as ET
        self.root = ET.parse(os.path.join(PKG, 'launch', 'guided_nav.launch')).getroot()
        self.args = dict((a.get('name'), a.get('default')) for a in self.root.findall('arg'))
        self.nodes = dict((n.get('name'), n) for n in self.root.findall('node'))

    def test_lidar_is_where_the_simulated_kiti_has_it(self):
        sim = read(os.path.join(PKG, 'launch', 'guided_nav_sim.launch'))
        for name in ('lidar_x', 'lidar_z'):
            m = re.search(r'name="%s" default="\$\(eval ([0-9.]+) if rover_model' % name, sim)
            self.assertEqual(float(self.args[name]), float(m.group(1)))

    def test_only_listeners_and_the_rate_node_were_added(self):
        self.assertEqual(set(self.nodes), {'pixhawk_stream_rate', 'live_map', 'mission_recorder', 'guided_nav_bag'})
        text = read(os.path.join(PKG, 'launch', 'guided_nav.launch'))
        for sim_only in ('type="sim_', 'mock_matlab', 'gazebo_ros'):
            self.assertNotIn(sim_only, text)

    def test_map_and_recorder_get_the_supervisors_topics(self):
        for name in ('live_map', 'mission_recorder'):
            maps = dict((r.get('from'), r.get('to')) for r in self.nodes[name].findall('remap'))
            self.assertEqual(maps['/daga_sim/goal_status'], '/guided_nav/goal_status')
        self.assertEqual(maps['/daga_sim/events'], '/guided_nav/events')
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


if __name__ == '__main__':
    unittest.main()
