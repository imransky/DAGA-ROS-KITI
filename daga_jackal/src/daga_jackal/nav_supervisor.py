"""nav_supervisor.py - rules of the DAGA + DWA navigation supervisor (no ROS).

There is NO planning here. DAGA (MATLAB) makes every route and every reroute; DWA
(move_base's dwa_local_planner) is the only local planner. This module only decides,
from fixed rules and timers:
  * where the rover is on the DAGA route (waypoint progress, goal reached),
  * which part of the DAGA route DWA gets as its plan (the DWA target, see below),
  * whether move_base should hold a goal (want_goal) and whether the bridge may drive,
  * when a DAGA reroute must be requested, and which costmap cell is the blocker,
  * obstacle on a waypoint -> WP_SKIPPED, obstacle on the goal -> stop beside it,
    stale pose -> stop.

DWA target (selection of a point, no path is built; version 0.3.0)
  dwa_local_planner rejects EVERY trajectory when the last point of its plan inside the
  local costmap lies in the keep-out band of an obstacle (inscribed / lethal cells) or is
  not connected to the rover through free cells. A DAGA route that runs 0.5 m beside a
  wall, a box on a waypoint or a goal beside a wall did exactly that (2026-12-15: "DWA
  planner failed to produce path", then a DAGA reroute). So DWA no longer gets the whole
  route; every target_period_s it gets the route from the rover up to a target:
    ROUTE        the route point target_lookahead_m ahead, if DWA can stand there and reach it
    SNAP         that point is in a keep-out band: the closest reachable free cell within
                 target_snap_m is added as the last point (the route itself is unchanged)
    SKIP         deeper than that (an obstacle sits on the route / on a waypoint): the first
                 reachable route point BEHIND the obstacle, so DWA goes round it by itself
    PARTIAL      no free way past it (yet): the farthest reachable route point before it;
                 if the rover has to stop there, rule R1 asks DAGA
    GOAL         the end of the route
    GOAL_BESIDE  an obstacle (or its keep-out band) covers the goal: the closest reachable
                 free cell beside the goal, on the rover's side; the mission ends there as
                 GOAL_REACHED by=beside_blocked_goal
  "can stand" and "can reach" are read from move_base's own local costmap with the same
  rule DWA uses (costgrid.reachable). The path between the rover and the target is found
  by DWA alone.

  Route points in a keep-out band. DWA scores a trajectory by its distance to the plan. Where
  the DAGA route itself runs inside a keep-out band (0.5 m beside a wall, or diagonally past
  a wall corner, which it touches), the plan cannot be reached and DWA prefers to stand still
  and turn on the spot (replay of test 2 of 2026-12-15). So each point of the handed part
  whose costmap cost is above plan_max_cost (in a keep-out band or within about 0.1 m of
  one) is moved, on its own, to the closest reachable cell with at most that cost, within
  target_snap_m. The margin matters: a rover that follows the very edge of a band slips
  into it with the first tracking error, and inside a band DWA has no trajectory at all.
  Points in free space stay exactly where DAGA put them. Where an obstacle sits ON the
  route (LiDAR-marked cells within blocker_core_m on BOTH sides of the route line, or a
  point would have to move more than plan_shift_max_m), nothing is moved within
  plan_shift_guard_m of it: going round an obstacle is DWA's work, and DWA does it best
  with DAGA's straight line as its reference (headless run of 2026-12-16: with the points
  pushed to both ends of a box, DWA only turned on the spot in front of it). This is a
  point-by-point shift out of the obstacle distance, not a search for a path; the DAGA
  route, its waypoints and all records stay as DAGA sent them.

Inputs every cycle:
  pose (x, y, yaw) local ENU of the Pixhawk EKF, pose_age
  engaged     operator enable on AND Pixhawk (position) connected AND no conflicting controller
  grid        CostGrid of move_base's local costmap (or None), grid_age
  mb          move_base goal: NONE | PENDING | ACTIVE | SUCCEEDED | ABORTED | PREEMPTED | REJECTED | LOST
  cmd         (v, w, age) of the last command that left the collision monitor, or None
Output: Out(drive, want_goal, hold, reroute, events)

DAGA reroute rules (the rover is stopped first; one request at a time):
  R1 route blocked: the DWA target is PARTIAL (no free way past an obstacle in the costmap),
     or lethal costmap cells lie ON the route (within blocker_core_m, up to block_lookahead_m
     ahead), for block_persist_s, AND (move_base aborted OR the rover has stood still for
     stopped_s). A wall that the route only runs beside does not count.
  R2 no progress: less than progress_m along the route in no_progress_timeout_s
  R3 move_base aborted max_aborts times without progress
  R4 off the route by more than max_cte_m
  never within reroute_cooldown_s of a new route; FAILED after reroute_timeout_s without
  an answer; max_reroutes > 0 caps the number per mission (0 = no cap);
  max_reroutes_without_progress requests in a row from the same spot -> FAILED (stuck).
"""
import math
from collections import namedtuple

import numpy as np

from .costgrid import INSCRIBED
from .route import Route

Out = namedtuple('Out', 'drive want_goal hold reroute events')

IDLE, DRIVE, REROUTE_WAIT, DONE = 'IDLE', 'DRIVE', 'REROUTE_WAIT', 'DONE'

DEFAULTS = dict(
    rate=10.0,
    # route
    densify_step_m=0.10, curv_window_m=1.0, plan_back_m=0.3,
    search_back_m=0.5, search_fwd_m=3.0,
    # waypoints / goal
    wp_reached_m=0.5, goal_tolerance_m=0.35, goal_pass_tolerance_m=0.8,
    # safety
    pose_timeout_s=0.5, costmap_timeout_s=1.5,
    # R1: route blocked in the costmap
    block_half_width_m=0.55, block_lookahead_m=3.0, block_skip_m=0.3, block_min_cells=2,
    block_persist_s=2.0, stop_v=0.02, stop_w=0.05, stopped_s=3.0,
    # R2 / R3 / R4
    progress_m=0.3, no_progress_timeout_s=12.0, max_aborts=3, max_cte_m=4.0,
    # reroute bookkeeping
    reroute_cooldown_s=10.0, reroute_timeout_s=90.0, max_reroutes=0,
    max_reroutes_without_progress=3, stuck_move_m=0.5,
    blocker_corridor_m=0.6,
    blocker_core_m=0.35, blocker_ahead_m=2.5,
    # DWA target (selection only, see the module text)
    target_lookahead_m=3.0, target_reach_m=3.6, target_skip_ahead_m=2.5, target_snap_m=0.6,
    target_min_ahead_m=0.2, target_period_s=0.4, target_start_radius_m=0.2, plan_max_cost=64,
    shift_plan_points=True, plan_shift_max_m=0.7, plan_shift_guard_m=0.8, plan_side_m=0.1,
    hold_max_cost=50, hold_resume_m=0.3,
    # obstacle on an intermediate waypoint: counted as skipped when the rover passes it farther away
    wp_skip_dist_m=0.75, wp_block_radius_m=0.35,
    # obstacle covering the goal: stop beside it
    goal_snap_m=2.0, goal_side_w=0.3, goal_keep_m=0.2, goal_beside_tolerance_m=0.2, goal_pocket_m2=3.0,
    goal_side_tol_m=0.1,
    # rover inside a keep-out band (DWA then has no trajectory at all): the costmap radius is
    # made smaller for a moment so that DWA itself drives out (done by the ROS node)
    escape_enabled=True, escape_after_s=1.5, escape_radius_m=0.45, escape_done_cost=50, escape_max_s=8.0,
    escape_pause_s=3.0,
    # obstacle ON the route: DWA gets its "go round" weights (goal above path) until the route is
    # clear again for pass_off_s (set on move_base by the ROS node, see config/nav/jackal_nav.yaml)
    pass_enabled=True, pass_path_bias=24.0, pass_goal_bias=32.0, pass_off_s=2.0,
)


class NavSupervisorCore(object):
    def __init__(self, params=None, log=None):
        self.p = dict(DEFAULTS)
        self.p.update(params or {})
        self.log = log or (lambda text: None)
        self.route = None
        self.route_kind = None
        self.route_id = None
        self.state = IDLE
        self.result = None
        self.result_info = {}
        self.n_reroutes = 0
        self.pending_hold = False
        self.engaged = False
        self.stale = False
        self.grid_stale = None
        self.t_last = None
        self.t_route = None
        self.last_blocker = None
        self.last_req_xy = None        # rover position at the previous reroute request
        self.req_same_spot = 0         # requests in a row from (almost) that position
        self.diag = {}
        self._reset_motion_state(None)

    # ------------------------------------------------------------------ helpers
    def _reset_motion_state(self, t):
        self.s = None
        self.reproject = False
        self.s_best = 0.0
        self.cte = 0.0
        self.next_wp = 1
        self.prog_ref = (t, 0.0)
        self.blocked_since = None
        self.block_logged = False
        self.stopped_since = None
        self.aborts = 0
        self.abort_pending = False
        self.goal_blocked = False      # an obstacle (or its keep-out band) covers the goal
        self.t_req = None
        self.tgt = None                # DWA target, see _select_target
        self.plan_xy = None            # plan for DWA built with that target
        self.n_shifted = 0
        self.t_tgt = None
        self.tgt_seq = 0
        self.beside = None             # place beside a covered goal
        self.hold_wait = False         # standing at the end of a PARTIAL plan
        self.hold_s = None
        self.kind_logged = None
        self._reach = None
        self.escape = False            # True: the ROS node must shrink the costmap radius
        self.pass_mode = False         # True: the ROS node must give DWA the "go round" weights
        self.t_pass_clear = None
        self.in_band_since = None
        self.t_escape = None
        self.t_escape_end = None
        self.n_escapes = 0
        self.wp_skipped = []

    def _event(self, events, text):
        events.append(text)
        self.log(text)

    # ------------------------------------------------------------------ route API
    def load_route(self, pts_xy, kind, route_id, t, pose=None):
        """New DAGA route (local ENU points). kind: 'initial' | 'reroute'. Returns the Route.
        A route with a single distinct point is extended from the rover position."""
        pts = [tuple(map(float, q)) for q in pts_xy]
        try:
            route = Route(pts, self.p['densify_step_m'], self.p['curv_window_m'])
        except ValueError:
            if pose is None:
                raise
            route = Route([(pose[0], pose[1])] + pts, self.p['densify_step_m'], self.p['curv_window_m'])
        self.route, self.route_kind, self.route_id = route, kind, route_id
        if kind == 'initial':
            self.n_reroutes = 0
            self.result, self.result_info = None, {}
            self.last_blocker = None
            self.last_req_xy = None
            self.req_same_spot = 0
        self.state = DRIVE
        self.pending_hold = False
        self.t_route = t
        self._reset_motion_state(t)
        if pose is not None:
            self.s, _, self.cte, _ = route.project(pose[0], pose[1])
            self.s_best = self.s
            self.prog_ref = (t, self.s)
            while self.next_wp < len(route.wp_s) - 1 and \
                    route.wp_s[self.next_wp] <= self.s + self.p['wp_reached_m']:
                self.next_wp += 1
        self.log('ROUTE %s id=%s loaded: %d waypoints, %.1f m, %d dense points' %
                 (kind, route_id, route.n_input, route.length, len(route.s)))
        return route

    def clear_route(self):
        """Forget the route (e.g. MATLAB reported ALREADY_AT_GOAL for a new mission)."""
        self.route = None
        self.state = IDLE

    def reroute_failed(self, reason):
        if self.state == REROUTE_WAIT:
            self._finish('FAILED', [], dict(reason=reason))

    def remaining_plan(self):
        """Dense DAGA route from just behind the rover to the goal: (xy (K,2), heading (K,))."""
        r = self.route
        s0 = max(0.0, (self.s or 0.0) - self.p['plan_back_m'])
        lo = int(np.searchsorted(r.s, s0, side='left'))
        lo = max(0, min(lo, len(r.s) - 2))
        return r.xy[lo:], r.heading[lo:]

    def plan_slice(self):
        """The plan DWA gets: the dense DAGA route from just behind the rover to the DWA
        target (+ the free cell beside it for SNAP / GOAL_BESIDE). (K,2), K >= 2."""
        if self.plan_xy is None:
            self.plan_xy = self._build_plan(self.tgt or self._select_target(None, 0.0, 0.0), None, None)
        return self.plan_xy

    def _build_plan(self, tg, grid, reach):
        r, p = self.route, self.p
        s0 = max(0.0, (self.s or 0.0) - p['plan_back_m'])
        lo = int(np.searchsorted(r.s, s0, side='left'))
        hi = max(1, min(int(tg['i']), len(r.s) - 1))
        lo = max(0, min(lo, hi - 1))
        xy = np.array(r.xy[lo:hi + 1], dtype=float)
        self.n_shifted = 0
        if grid is not None and reach is not None and p['shift_plan_points'] and reach.any():
            # every point in / right beside a keep-out band -> closest reachable cell with room
            # (each point on its own)
            roomy = reach & (grid.a <= p['plan_max_cost'])
            bad = np.nonzero(~grid.mask_at(roomy, xy))[0]
            if len(bad):
                new = {}
                deep = []
                L = grid.lethal_points()
                head = r.heading[lo:hi + 1]
                for k in bad:
                    on_route = False
                    if len(L):
                        dx, dy = L[:, 0] - xy[k, 0], L[:, 1] - xy[k, 1]
                        m = np.hypot(dx, dy) <= p['blocker_core_m']
                        if m.any():     # which side of DAGA's line are the marked cells on?
                            lat = -dx[m] * math.sin(head[k]) + dy[m] * math.cos(head[k])
                            on_route = lat.min() < -p['plan_side_m'] and lat.max() > p['plan_side_m']
                    q = None if on_route else (
                        grid.nearest_true(roomy, xy[k, 0], xy[k, 1], p['plan_shift_max_m']) or
                        grid.nearest_true(reach, xy[k, 0], xy[k, 1], p['plan_shift_max_m']))
                    if q is None:
                        deep.append(k)          # an obstacle sits on the route here
                    else:
                        new[k] = q
                guard = int(round(p['plan_shift_guard_m'] / max(1e-6, r.step)))
                for k, q in new.items():
                    if not any(abs(k - d) <= guard for d in deep):
                        xy[k] = q
                        self.n_shifted += 1
        if tg['xy'] is not None:
            xy = np.vstack((xy, np.asarray(tg['xy'], dtype=float).reshape(1, 2)))
        return xy

    def target_key(self):
        """Changes whenever plan_slice() would give another plan."""
        return self.tgt_seq

    def target_xy(self):
        """Last point of the plan DWA has (None before the first selection)."""
        if self.plan_xy is None:
            return None
        return float(self.plan_xy[-1, 0]), float(self.plan_xy[-1, 1])

    def _finish(self, result, events, info):
        self.state = DONE
        self.result = result
        self.result_info = info
        self.pending_hold = True
        self._event(events, '%s %s' % (result, ' '.join('%s=%s' % kv for kv in sorted(info.items()))))

    def _request_reroute(self, t, reason, grid, x, y, yaw, events):
        p = self.p
        if t - self.t_route < p['reroute_cooldown_s']:
            return None
        if p['max_reroutes'] and self.n_reroutes >= p['max_reroutes']:
            self._finish('FAILED', events, dict(reason='max_reroutes_%d' % p['max_reroutes']))
            return None
        # stuck guard: the rover did not get away from where it asked the last time(s)
        if self.last_req_xy is not None and \
                math.hypot(x - self.last_req_xy[0], y - self.last_req_xy[1]) < p['stuck_move_m']:
            self.req_same_spot += 1
        else:
            self.req_same_spot = 1
        self.last_req_xy = (x, y)
        if p['max_reroutes_without_progress'] and self.req_same_spot > p['max_reroutes_without_progress']:
            self._finish('FAILED', events, dict(reason='stuck_after_%d_reroutes_without_moving_%.1fm' % (
                p['max_reroutes_without_progress'], p['stuck_move_m'])))
            return None
        blocker = self.find_blocker(grid, x, y, yaw) if grid is not None else None
        same = ''
        if blocker is not None and self.last_blocker is not None:
            same = ', %.1f m from the previous blocker' % math.hypot(blocker[0] - self.last_blocker[0],
                                                                      blocker[1] - self.last_blocker[1])
        if blocker is not None:
            self.last_blocker = blocker
        self.n_reroutes += 1
        self.state = REROUTE_WAIT
        self.t_req = t
        self._event(events, 'REROUTE_NEEDED %s (s=%.1f/%.1f m, blocker=%s%s)' %
                    (reason, self.s or 0.0, self.route.length,
                     'none' if blocker is None else '%.2f,%.2f' % blocker, same))
        return dict(reason=reason, blocker=blocker)

    # ------------------------------------------------------------------ costmap checks (no planning)
    def _ahead(self, grid, x, y, half_width, s0=None, s1=None):
        """Lethal cells within half_width of the route between s0 and s1 (default s + skip
        and s + lookahead): (points (K,2), their arc length (K,), distance to the route (K,))."""
        p = self.p
        s = self.s or 0.0
        s0 = s + p['block_skip_m'] if s0 is None else s0
        s1 = s + p['block_lookahead_m'] if s1 is None else s1
        L = grid.lethal_points(x, y, max(0.0, s1 - s) + 1.5)
        if not len(L):
            return L, np.zeros(0), np.zeros(0)
        d, sp = self.route.distance_to_path(L, s0 - 0.5, s1 + 0.5)
        m = (d < half_width) & (sp >= s0) & (sp <= s1)
        return L[m], sp[m], d[m]

    def route_block(self, grid, x, y):
        """(blocked, arc length of the first blocking cell, number of blocking cells)."""
        L, sp, _ = self._ahead(grid, x, y, self.p['block_half_width_m'])
        if len(L) < self.p['block_min_cells']:
            return False, None, len(L)
        return True, float(sp.min()), len(L)

    def find_blocker(self, grid, x, y, yaw=None):
        """Obstacle for the DAGA request (world x, y), else None. Nothing is invented: an
        obstacle that is not on the route is never reported (the request then has 5 values).
          rover waiting before a blockage (PARTIAL target): lethal cells within
            blocker_corridor_m of the route in the blocker_ahead_m after the waiting point;
          otherwise: only lethal cells ON the route (within blocker_core_m), so that a wall
            the route merely runs beside is not reported to DAGA as a new obstacle.
        Of the cells closest to the route line, the one closest to the rover is taken."""
        p = self.p
        tg = self.tgt
        if tg is not None and tg['kind'] == 'PARTIAL':
            s0 = float(self.route.s[min(int(tg['i']), len(self.route.s) - 1)]) - 0.3
            L, _, d = self._ahead(grid, x, y, p['blocker_corridor_m'], s0, s0 + 0.3 + p['blocker_ahead_m'])
        else:
            L, _, d = self._ahead(grid, x, y, p['blocker_core_m'])
        if not len(L):
            return None
        m = d <= d.min() + 0.15
        L = L[m]
        i = int(np.argmin(np.hypot(L[:, 0] - x, L[:, 1] - y)))
        return float(L[i, 0]), float(L[i, 1])

    # ------------------------------------------------------------------ DWA target (selection, no planning)
    def _beside_goal(self, grid, reach, gx, gy, x, y):
        """Free cell DWA can reach that is closest to the covered goal (rover's side first).
        The previous choice is kept while it is still about as good (no jumping around)."""
        p = self.p
        # Only cells that are not farther from the rover than the goal itself: what lies behind
        # the obstacle was never seen by the LiDAR (the costmap shows it free), and "beside" a
        # covered goal must be a place the rover has looked at.
        iy, ix = np.mgrid[0:grid.h, 0:grid.w]
        near = np.hypot(grid.ox + (ix + 0.5) * grid.res - x, grid.oy + (iy + 0.5) * grid.res - y) <= \
            math.hypot(gx - x, gy - y) + p['goal_side_tol_m']
        cand = reach & near
        roomy = cand & (grid.a <= p['plan_max_cost'])
        q = grid.nearest_true(roomy, gx, gy, p['goal_snap_m'], prefer=(x, y), prefer_w=p['goal_side_w']) or \
            grid.nearest_true(cand, gx, gy, p['goal_snap_m'], prefer=(x, y), prefer_w=p['goal_side_w'])
        old = self.beside
        if q is not None and old is not None and bool(grid.mask_at(cand, [old])[0]) and \
                math.hypot(old[0] - gx, old[1] - gy) <= math.hypot(q[0] - gx, q[1] - gy) + p['goal_keep_m']:
            q = old
        self.beside = q
        return q

    def _obstacle_on(self, grid, wx, wy):
        """An obstacle sits ON this point (not: the point is merely 0.5 m beside a wall, as every
        DAGA waypoint next to a wall is): a lethal cell within wp_block_radius_m, or the point
        lies in a small free pocket closed in by obstacle cells."""
        if len(grid.lethal_points(wx, wy, self.p['wp_block_radius_m'])):
            return True
        return self._in_pocket(grid, wx, wy)

    def _goal_covered(self, grid, gx, gy):
        """DWA cannot stand on the goal: the goal cell is lethal / in a keep-out band (an obstacle
        on it, or a wall closer than robot_radius), or it lies in a small free pocket closed in by
        obstacle cells (a LiDAR marks only the faces of a large obstacle, its inside stays 'free')."""
        c = int(grid.cost_at([(gx, gy)])[0])
        if c >= INSCRIBED:
            return True
        return self._in_pocket(grid, gx, gy)

    def _in_pocket(self, grid, gx, gy):
        c = int(grid.cost_at([(gx, gy)])[0])
        if c < 0 or c >= INSCRIBED:
            return False
        pocket, ok = grid.reachable(gx, gy)
        if not ok:
            return False
        if pocket[0, :].any() or pocket[-1, :].any() or pocket[:, 0].any() or pocket[:, -1].any():
            return False
        return float(pocket.sum()) * grid.res * grid.res <= self.p['goal_pocket_m2']

    def _select_target(self, grid, x, y):
        """Which part of the DAGA route DWA gets now (see the module text).
        dict(kind, i = index of the last route point of the plan, xy = extra last point or
        None, final = the plan ends the mission, covered = an obstacle covers the goal)."""
        p, r = self.p, self.route
        s = self.s or 0.0
        S, XY = r.s, r.xy
        n = len(S)
        s_nom = s + p['target_lookahead_m']
        final = s_nom >= r.length - 1e-6
        i_nom = n - 1 if final else max(1, int(np.searchsorted(S, s_nom, side='right')) - 1)
        self._reach = None
        if grid is None:
            return dict(kind='BLIND', i=i_nom, xy=None, final=final, covered=False)
        reach, _ = grid.reachable(x, y, start_radius=p['target_start_radius_m'])
        self._reach = reach
        i_now = min(n - 1, int(np.searchsorted(S, s, side='left')))
        i_lo = min(i_nom, int(np.searchsorted(S, s + p['target_min_ahead_m'], side='left')))
        i_hi = i_nom if final else \
            min(n - 1, int(np.searchsorted(S, s_nom + p['target_skip_ahead_m'], side='right')) - 1)
        idx = np.arange(i_lo, max(i_hi, i_nom) + 1)
        P = XY[idx]
        ok = grid.mask_at(reach, P) & (np.hypot(P[:, 0] - x, P[:, 1] - y) <= p['target_reach_m'])
        k_nom = i_nom - i_lo
        if ok[k_nom]:
            return dict(kind='GOAL' if final else 'ROUTE', i=i_nom, xy=None, final=final, covered=False)
        covered = False
        if final:
            gx, gy = float(XY[-1, 0]), float(XY[-1, 1])
            covered = self._goal_covered(grid, gx, gy)
            if covered:
                q = self._beside_goal(grid, reach, gx, gy, x, y)
                if q is not None and math.hypot(q[0] - x, q[1] - y) <= p['target_reach_m'] + 0.2:
                    return dict(kind='GOAL_BESIDE', i=n - 1, xy=q, final=True, covered=True)
        else:
            roomy = reach & (grid.a <= p['plan_max_cost'])
            q = grid.nearest_true(roomy, float(XY[i_nom, 0]), float(XY[i_nom, 1]), p['target_snap_m']) or \
                grid.nearest_true(reach, float(XY[i_nom, 0]), float(XY[i_nom, 1]), p['target_snap_m'])
            if q is not None and math.hypot(q[0] - x, q[1] - y) <= p['target_reach_m'] + 0.2:
                return dict(kind='SNAP', i=i_nom, xy=q, final=False, covered=False)
            beyond = np.nonzero(ok[k_nom + 1:])[0]
            if len(beyond):
                return dict(kind='SKIP', i=int(idx[k_nom + 1 + beyond[0]]), xy=None, final=False, covered=False)
        before = np.nonzero(ok[:k_nom])[0]
        if len(before):
            c = grid.cost_at(P[before])
            comfy = before[c <= p['hold_max_cost']]
            k = int(comfy[-1]) if len(comfy) else int(before[-1])
            return dict(kind='PARTIAL', i=int(idx[k]), xy=None, final=False, covered=covered)
        return dict(kind='PARTIAL', i=max(1, i_now), xy=None, final=False, covered=covered)

    def _update_target(self, t, grid, x, y, ev):
        p = self.p
        if self.tgt is not None and self.t_tgt is not None and t - self.t_tgt < p['target_period_s'] and \
                (grid is not None) == (self.tgt['kind'] != 'BLIND'):
            return self.tgt
        tg = self._select_target(grid, x, y)
        self.t_tgt = t
        self.tgt = tg
        self.plan_xy = self._build_plan(tg, grid, self._reach)
        self._reach = None
        self.tgt_seq += 1
        self.goal_blocked = bool(tg['covered'])
        kind = tg['kind']
        r = self.route
        s_end = float(r.s[min(int(tg['i']), len(r.s) - 1)])
        if kind != self.kind_logged and kind in ('SKIP', 'GOAL_BESIDE'):
            if kind == 'SKIP':
                self._event(ev, 'OBSTACLE_ON_ROUTE: DWA target moved behind it (route point %.1f m ahead): '
                                'DWA goes round it, no reroute' % (s_end - (self.s or 0.0)))
            else:
                gx, gy = r.point_at(r.length)
                self._event(ev, 'GOAL_COVERED: the goal lies in an obstacle or closer than the keep-out distance to '
                                'one -> stop beside it, %.2f m from the goal (rover %.2f m from that place), then '
                                'GOAL_REACHED' %
                            (math.hypot(tg['xy'][0] - gx, tg['xy'][1] - gy),
                             math.hypot(tg['xy'][0] - x, tg['xy'][1] - y)))
        if kind in ('SKIP', 'GOAL_BESIDE', 'ROUTE', 'GOAL'):
            self.kind_logged = kind
        # standing at the end of a PARTIAL plan: drive on as soon as the target moves forward
        if self.hold_wait and (kind != 'PARTIAL' or s_end >= self.hold_s + p['hold_resume_m']):
            self.hold_wait = False
        return tg

    # ------------------------------------------------------------------ main step
    def step(self, t, pose, pose_age, engaged, grid, grid_age, mb='NONE', cmd=None):
        p = self.p
        ev = []
        hold = False
        if self.pending_hold:
            hold, self.pending_hold = True, False
        dt = 0.0 if self.t_last is None else max(0.0, t - self.t_last)
        self.t_last = t

        if self.route is None or self.state in (IDLE, DONE):
            self.engaged = engaged
            return Out(False, False, hold, None, ev)

        # ---- not engaged (operator enable off / other controller): no goal, frozen timers ----
        if not engaged:
            if self.engaged:
                self._event(ev, 'PAUSE (enable off, Pixhawk not connected or another controller is running)')
            self.engaged = False
            self._freeze(dt)
            return Out(False, False, hold, None, ev)
        if not self.engaged:
            self.engaged = True
            self._event(ev, 'ENGAGED state=%s' % self.state)
            self.reproject = True          # the rover may have been moved by hand meanwhile
            self.stopped_since = None
            self.aborts = 0
            self.abort_pending = False

        if self.state == REROUTE_WAIT:
            if t - self.t_req > p['reroute_timeout_s']:
                self._finish('FAILED', ev, dict(reason='reroute_timeout_%.0fs' % p['reroute_timeout_s']))
                hold, self.pending_hold = True, False
            return Out(False, False, hold, None, ev)

        # ---- stale pose -> stop ----
        if not (pose is not None and pose_age is not None and pose_age <= p['pose_timeout_s']):
            if not self.stale:
                self._event(ev, 'STOP stale pose (pose_age=%s)' % ('none' if pose_age is None else '%.2f' % pose_age))
            self.stale = True
            self._freeze(dt)
            return Out(False, False, hold, None, ev)
        if self.stale:
            self.stale = False
            self._event(ev, 'RESUME pose fresh again')
            self.prog_ref = (t, self.s_best)
            self.stopped_since = None

        x, y, yaw = pose
        route = self.route

        # ---- where am I on the DAGA route ----
        if self.s is None or self.reproject:
            s, dist, cte, _ = route.project(x, y)
            if self.reproject and self.s is not None and abs(s - self.s) > 0.5:
                self._event(ev, 'REPROJECT s %.1f -> %.1f m (rover moved while not engaged)' % (self.s, s))
            if self.reproject:
                self.s_best = s
                self.prog_ref = (t, s)
            self.reproject = False
        else:
            s, dist, cte, _ = route.project(x, y, self.s, p['search_back_m'], p['search_fwd_m'])
        self.s, self.cte = s, cte
        self.s_best = max(self.s_best, s)

        # ---- move_base's local costmap (looking only) ----
        grid_ok = grid is not None and grid_age is not None and grid_age <= p['costmap_timeout_s']
        if self.grid_stale is not (not grid_ok):
            if self.grid_stale is not None or not grid_ok:
                self._event(ev, 'COSTMAP %s' % ('fresh' if grid_ok else
                                                'not available: DWA target is not checked against obstacles'))
            self.grid_stale = not grid_ok

        # ---- waypoints: reached, or skipped because an obstacle sits on it ----
        nwp = len(route.wp_s)
        while self.next_wp < nwp - 1 and (s >= route.wp_s[self.next_wp] - p['wp_reached_m'] or
                                          math.hypot(*(route.wp_xy[self.next_wp] - (x, y))) <= p['wp_reached_m']):
            wx, wy = float(route.wp_xy[self.next_wp][0]), float(route.wp_xy[self.next_wp][1])
            d_wp = math.hypot(wx - x, wy - y)
            if grid_ok and d_wp > p['wp_skip_dist_m'] and self._obstacle_on(grid, wx, wy):
                self.wp_skipped.append(self.next_wp + 1)
                self._event(ev, 'WP_SKIPPED %d/%d (obstacle on the waypoint: DWA passed %.2f m beside it, '
                                's=%.1f m of %.1f m)' % (self.next_wp + 1, nwp, d_wp, s, route.length))
            else:
                self._event(ev, 'WP_REACHED %d/%d (s=%.1f m of %.1f m)' % (self.next_wp + 1, nwp, s, route.length))
            self.next_wp += 1

        # ---- DWA target: which part of the DAGA route DWA gets (selection only) ----
        tg = self._update_target(t, grid if grid_ok else None, x, y, ev)

        # ---- goal ----
        gx, gy = route.point_at(route.length)
        d_goal = math.hypot(gx - x, gy - y)
        reached = d_goal <= p['goal_tolerance_m'] or (s >= route.length - 0.05 and d_goal <= p['goal_pass_tolerance_m'])
        by = 'tolerance' if d_goal <= p['goal_tolerance_m'] else 'passed'
        d_beside = None
        if tg['kind'] == 'GOAL_BESIDE':
            d_beside = math.hypot(tg['xy'][0] - x, tg['xy'][1] - y)
            if not reached and (d_beside <= p['goal_beside_tolerance_m'] or
                                (mb == 'SUCCEEDED' and d_beside <= p['goal_pass_tolerance_m'])):
                reached, by = True, 'beside_blocked_goal'
        if not reached and mb == 'SUCCEEDED':
            if d_goal <= p['goal_pass_tolerance_m']:
                reached, by = True, 'move_base'
            elif tg['kind'] == 'PARTIAL':
                if not self.hold_wait:      # DWA is at the end of the part it could get: wait there
                    self.hold_wait = True
                    self.hold_s = float(route.s[min(int(tg['i']), len(route.s) - 1)])
            else:
                self._event(ev, 'MOVE_BASE_SUCCEEDED %.2f m from the goal: goal sent again' % d_goal)
        if reached:
            self.next_wp = nwp
            info = dict(dist='%.2fm' % d_goal, by=by)
            if self.wp_skipped:
                info['skipped_wp'] = '+'.join(str(k) for k in self.wp_skipped)
            self._finish('GOAL_REACHED', ev, info)
            return Out(False, False, True, None, ev)

        # ---- move_base / command state ----
        if mb == 'ABORTED':
            self.aborts += 1
            self.abort_pending = True
            self._event(ev, 'MOVE_BASE_ABORTED #%d (DWA found no valid trajectory)' % self.aborts)
        moving = cmd is not None and cmd[2] is not None and cmd[2] <= 0.5 and \
            (abs(cmd[0]) >= p['stop_v'] or abs(cmd[1]) >= p['stop_w'])
        if moving or not (mb == 'ACTIVE' or self.hold_wait):
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = t
        stopped_for = 0.0 if self.stopped_since is None else t - self.stopped_since
        if mb in ('NONE', 'PENDING'):      # move_base holds no goal yet: not the route's fault
            self.prog_ref = (self.prog_ref[0] + dt, self.prog_ref[1])

        # ---- route blocked = DWA cannot be given a target behind the obstacle, or an obstacle
        #      sits on the route line itself (a wall beside the route does not count) ----
        blocked = tg['kind'] == 'PARTIAL'
        if not blocked and grid_ok:
            blocked = len(self._ahead(grid, x, y, p['blocker_core_m'])[0]) >= p['block_min_cells']
        if blocked:
            if self.blocked_since is None:
                self.blocked_since = t
        elif self.blocked_since is not None:
            if self.block_logged:
                self._event(ev, 'ROUTE_CLEAR after %.1f s' % (t - self.blocked_since))
            self.blocked_since = None
            self.block_logged = False
            self.abort_pending = False
        blocked_for = 0.0 if self.blocked_since is None else t - self.blocked_since
        # DWA weights: with an obstacle on the route DWA must leave the DAGA line to get round it
        if p['pass_enabled']:
            if blocked:
                self.pass_mode = True
                self.t_pass_clear = None
            elif self.pass_mode:
                if self.t_pass_clear is None:
                    self.t_pass_clear = t
                if t - self.t_pass_clear >= p['pass_off_s']:
                    self.pass_mode = False
                    self.t_pass_clear = None
        else:
            self.pass_mode = False
        if blocked and not self.block_logged and (self.hold_wait or (blocked_for >= p['block_persist_s'] and
                                                                     stopped_for >= 1.0)):
            self.block_logged = True
            s_end = float(route.s[min(int(tg['i']), len(route.s) - 1)])
            if tg['kind'] == 'PARTIAL':
                self._event(ev, 'ROUTE_BLOCKED: no free way past the obstacle in the costmap; DWA can use the '
                                'route only up to %.1f m ahead (s=%.1f m)' % (max(0.0, s_end - s), s_end))
            else:
                self._event(ev, 'ROUTE_BLOCKED: an obstacle sits on the route and the rover does not get past it')

        # ---- rover inside a keep-out band: DWA has no trajectory there, nothing else would move it ----
        self._update_escape(t, grid if grid_ok else None, x, y, moving, ev)
        if self.escape:                    # give DWA the time to drive out before any watchdog acts
            self.prog_ref = (self.prog_ref[0] + dt, self.prog_ref[1])
            self.stopped_since = None
            stopped_for = 0.0

        # ---- progress ----
        if self.s_best - self.prog_ref[1] >= p['progress_m']:
            self.prog_ref = (t, self.s_best)
            self.aborts = 0
            self.abort_pending = False

        self.diag = dict(s=s, cte=cte, d_goal=d_goal, blocked=blocked, blocked_for=blocked_for,
                         stopped_for=stopped_for, goal_blocked=self.goal_blocked, aborts=self.aborts, mb=mb,
                         target=tg['kind'], waiting=self.hold_wait, shifted=self.n_shifted,
                         escape=self.escape, pass_mode=self.pass_mode)

        # ---- DAGA reroute rules ----
        reason = None
        if blocked and blocked_for >= p['block_persist_s'] and \
                (self.abort_pending or stopped_for >= p['stopped_s']):
            reason = 'route_blocked_%.1fs_%s' % (blocked_for, 'move_base_aborted' if self.abort_pending
                                                 else 'stopped_%.0fs' % stopped_for)
        elif t - self.prog_ref[0] >= p['no_progress_timeout_s']:
            reason = 'no_progress_%.1fm_in_%.0fs' % (p['progress_m'], p['no_progress_timeout_s'])
        elif self.aborts >= p['max_aborts']:
            reason = 'move_base_aborted_%d_times' % self.aborts
        elif dist > p['max_cte_m']:
            reason = 'off_path_%.1fm' % dist
        if self.escape:
            reason = None
        if reason and self.goal_blocked:
            # the goal itself is covered: a new DAGA route would end in the same obstacle
            if d_beside is not None and d_beside <= p['goal_pass_tolerance_m']:
                self.next_wp = nwp
                self._finish('GOAL_REACHED', ev, dict(dist='%.2fm' % d_goal, by='beside_blocked_goal'))
            else:
                self._finish('GOAL_BLOCKED', ev, dict(dist='%.2fm' % d_goal, why=reason))
            return Out(False, False, True, None, ev)
        if reason:
            rr = self._request_reroute(t, reason, grid if grid_ok else None, x, y, yaw, ev)
            if rr or self.state == DONE:
                return Out(False, False, self.state == DONE, rr, ev)
            # refused (cooldown): start the watchdogs again instead of asking every cycle
            self.prog_ref = (t, self.s_best)
            self.aborts = 0
        go = not self.hold_wait
        return Out(go, go, hold, None, ev)

    def _update_escape(self, t, grid, x, y, moving, ev):
        """Rover's own cell inside a keep-out band and the rover not moving: dwa_local_planner
        rejects every trajectory that starts there, for ever (a hidden wall corner came into
        view, a tracking error). The ROS node then makes the costmap's robot radius smaller
        (escape_radius_m, still the circle round the body) so that DWA ITSELF drives out, and
        sets it back when the rover's cell is free again. No motion is commanded from here."""
        p = self.p
        if not p['escape_enabled']:
            return
        c = None if grid is None else int(grid.cost_at([(x, y)])[0])
        if not self.escape:
            if c is not None and c >= INSCRIBED and not moving and \
                    (self.t_escape_end is None or t - self.t_escape_end >= p['escape_pause_s']):
                self.in_band_since = self.in_band_since or t
                if t - self.in_band_since >= p['escape_after_s']:
                    self.escape = True
                    self.t_escape = t
                    self.n_escapes += 1
                    self.in_band_since = None
                    self._event(ev, 'KEEPOUT_ESCAPE on: the rover stands inside the keep-out band of an obstacle, '
                                    'where DWA has no trajectory; costmap radius %.2f m until it is out '
                                    '(at most %.0f s)' % (p['escape_radius_m'], p['escape_max_s']))
            else:
                self.in_band_since = None
        elif (c is not None and 0 <= c <= p['escape_done_cost']) or t - self.t_escape > p['escape_max_s']:
            self.escape = False
            self.t_escape_end = t
            self._event(ev, 'KEEPOUT_ESCAPE off after %.1f s (%s): costmap radius back to normal' % (
                t - self.t_escape, 'rover is out' if c is not None and 0 <= c <= p['escape_done_cost']
                else 'time limit'))

    def _freeze(self, dt):
        """Shift the watchdog timers while the rover is not allowed to drive."""
        t0, s0 = self.prog_ref
        if t0 is not None:
            self.prog_ref = (t0 + dt, s0)
        if self.blocked_since is not None:
            self.blocked_since += dt
        if self.t_req is not None and self.state == REROUTE_WAIT:
            self.t_req += dt
        self.stopped_since = None

    # ------------------------------------------------------------------ status
    def status(self):
        r = self.route
        st = dict(state=self.state, result=self.result, engaged=self.engaged, stale=self.stale,
                  route_kind=self.route_kind, route_id=self.route_id, reroutes=self.n_reroutes)
        if r is not None:
            st.update(length=round(r.length, 2), s=round(self.s or 0.0, 2), cte=round(self.cte, 3),
                      wp_next=min(self.next_wp + 1, len(r.wp_s)), wp_total=len(r.wp_s))
        for k in ('d_goal', 'blocked', 'blocked_for', 'stopped_for', 'goal_blocked', 'aborts', 'mb', 'target',
                  'waiting', 'shifted', 'escape', 'pass_mode'):
            if k in self.diag:
                v = self.diag[k]
                st[k] = round(v, 3) if isinstance(v, float) and math.isfinite(v) else v
        return st
