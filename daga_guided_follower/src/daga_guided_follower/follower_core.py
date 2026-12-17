"""follower_core.py - the Jetson path follower (GUIDED), without ROS.

Inputs every cycle (the ROS node or the offline test supplies them):
  pose  (x, y, yaw)  local ENU of the Pixhawk EKF (MAVROS), already delay-compensated
  pose_age, scan_age  seconds since the data was produced / received
  scan points         LiDAR returns in the rover frame (x forward, y left), (M, 2)
  engaged             armed AND mode GUIDED AND no other controller running
Output: Command(v, w, hold, reroute, events)
  v, w     body speed (m/s) and yaw rate (rad/s, CCW +) for /mavros/setpoint_raw/local
  hold     True once when the node must switch the Pixhawk to HOLD (goal / failure)
  reroute  None, or dict(reason, blocker) when a DAGA reroute request must be sent
  events   list of text lines for the log / event topic

States
  IDLE           no route
  TRACK          pure pursuit reference shaped by the DWA (obstacles only change it near them)
  AVOID          the path ahead is blocked: DWA drives to a gap toward a point on the path
                 beyond the obstacle (rejoin point), then back to TRACK
  RECOVER        no admissible forward trajectory: back up straight if the rear is clear
  GOAL_BLOCKED_APPROACH  an obstacle covers the goal: approach slowly, stop, HOLD
  REROUTE_WAIT   stopped (v = 0, still GUIDED), waiting for the DAGA route
  DONE           GOAL_REACHED / GOAL_BLOCKED / FAILED; HOLD requested once
"""
import math
from collections import namedtuple

import numpy as np

from .dwa import PathDWA, free_direction
from .geo import wrap
from .pure_pursuit import PurePursuit
from .route import Route

Command = namedtuple('Command', 'v w hold reroute events')

IDLE, TRACK, AVOID, RECOVER = 'IDLE', 'TRACK', 'AVOID', 'RECOVER'
GOAL_BLOCKED_APPROACH, REROUTE_WAIT, DONE = 'GOAL_BLOCKED_APPROACH', 'REROUTE_WAIT', 'DONE'
DRIVING = (TRACK, AVOID, RECOVER, GOAL_BLOCKED_APPROACH)

DEFAULTS = dict(
    rate=10.0,
    # route
    densify_step_m=0.10, curv_window_m=1.0,
    # speeds (also used by pure pursuit and DWA)
    v_max=0.5, w_max=1.0, v_min=0.10,
    # pure pursuit (pure_pursuit.py)
    lookahead_base_m=0.8, lookahead_gain_s=1.0, lookahead_min_m=0.6, lookahead_max_m=2.0,
    a_lat_max=0.3, goal_decel=0.25, v_min_goal=0.08, cte_slow_gain=0.5,
    rotate_in_place_deg=60.0, rotate_gain=1.5, rotate_w_min=0.3,
    # DWA (dwa.py)
    acc_v=0.5, dec_v=1.0, acc_w=2.0, window_time_s=0.5, v_samples=7, w_samples=15,
    horizon_s=2.0, sim_dt=0.2, robot_radius_m=0.43, safety_margin_m=0.0, escape_floor_m=0.32,
    min_forward_v=0.08, clear_cap_m=1.5, path_norm_m=1.0, passthrough_clear_m=1.0,
    # waypoints / goal
    wp_reached_m=0.5, goal_tolerance_m=0.35, goal_pass_tolerance_m=0.8,
    # safety
    pose_timeout_s=0.5, scan_timeout_s=0.5,
    # path search window
    search_back_m=0.5, search_fwd_m=3.0,
    # obstacle on the path -> AVOID
    robot_half_width_m=0.30, corridor_margin_m=0.15, avoid_trigger_m=2.5, exit_clear_s=1.0,
    rejoin_after_m=1.2, gap_half_width_m=0.50, gap_lookahead_m=3.0, avoid_v_max=0.4,
    # recovery
    recover_after_s=1.0, recover_v=-0.15, recover_s=2.0, max_recoveries=2,
    rover_half_length_m=0.30, give_up_s=3.0,
    # reroute hook (DAGA)
    progress_m=0.3, no_progress_timeout_s=12.0, max_avoid_s=30.0, max_cte_m=4.0,
    reroute_cooldown_s=10.0, reroute_timeout_s=90.0, max_reroutes=0,
    blocker_corridor_m=0.6, blocker_lookahead_m=4.0, front_sector_deg=35.0, front_blocker_range_m=2.5,
    # obstacle covering the goal
    goal_block_radius_m=0.6, goal_block_min_points=3, goal_block_persist_s=0.5,
    goal_stop_clear_m=1.8, goal_approach_v=0.25, goal_approach_max_s=30.0,
    # DWA cost weights
    track_weights=dict(ref=3.0, path=1.0, heading=0.3, clear=0.5, speed=0.1, progress=0.0),
    avoid_weights=dict(ref=0.0, path=0.2, heading=1.0, clear=0.4, speed=0.3, progress=0.3),
)


def merged_params(params=None):
    p = dict(DEFAULTS)
    for k in ('track_weights', 'avoid_weights'):
        p[k] = dict(DEFAULTS[k])
    for k, v in (params or {}).items():
        if k in ('track_weights', 'avoid_weights') and isinstance(v, dict):
            p[k].update(v)
        else:
            p[k] = v
    return p


class FollowerCore(object):
    def __init__(self, params=None, log=None):
        self.p = merged_params(params)
        self.log = log or (lambda text: None)
        self.pp = PurePursuit(self.p)
        self.dwa = PathDWA(self.p)
        self.route = None
        self.route_kind = None
        self.route_id = None
        self.state = IDLE
        self.result = None
        self.result_info = {}
        self.n_reroutes = 0
        self.pending_hold = False
        self.v_cmd = self.w_cmd = 0.0
        self.engaged = False
        self.stale = False
        self.t_last = None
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
        self.t_avoid = None
        self.clear_since = None
        self.no_fwd_since = None
        self.recoveries = 0
        self.t_rec = None
        self.s_rejoin = None
        self.avoid_side = 0
        self.goal_block_since = None
        self.t_goal_approach = None
        self.t_req = None
        self.pp.reset()

    def _event(self, events, text):
        events.append(text)
        self.log(text)

    @staticmethod
    def _to_robot(x, y, yaw, P):
        P = np.asarray(P, dtype=float).reshape(-1, 2)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = P[:, 0] - x, P[:, 1] - y
        return np.stack((c * dx + s * dy, -s * dx + c * dy), axis=1)

    @staticmethod
    def _to_world(x, y, yaw, P):
        P = np.asarray(P, dtype=float).reshape(-1, 2)
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack((x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]), axis=1)

    def _rear_clear(self, P):
        p = self.p
        back = abs(p['recover_v']) * p['recover_s'] + 0.10
        if not len(P):
            return True
        m = (P[:, 0] < 0.0) & (P[:, 0] > -(p['rover_half_length_m'] + back)) & \
            (np.abs(P[:, 1]) < p['robot_half_width_m'] + 0.10)
        return not bool(m.any())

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
        self.state = TRACK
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
        self.v_cmd = self.w_cmd = 0.0

    def reroute_failed(self, reason):
        if self.state == REROUTE_WAIT:
            self._finish('FAILED', [], dict(reason=reason))

    def _finish(self, result, events, info):
        self.state = DONE
        self.result = result
        self.result_info = info
        self.pending_hold = True
        self.v_cmd = self.w_cmd = 0.0
        self._event(events, '%s %s' % (result, ' '.join('%s=%s' % kv for kv in sorted(info.items()))))

    def _request_reroute(self, t, reason, P, x, y, yaw, events):
        p = self.p
        if t - self.t_route < p['reroute_cooldown_s']:
            return None
        if p['max_reroutes'] and self.n_reroutes >= p['max_reroutes']:
            self._finish('FAILED', events, dict(reason='max_reroutes_%d' % p['max_reroutes']))
            return None
        blocker = self.find_blocker(P, x, y, yaw)
        self.n_reroutes += 1
        self.state = REROUTE_WAIT
        self.t_req = t
        self.v_cmd = self.w_cmd = 0.0
        self._event(events, 'REROUTE_NEEDED %s (s=%.1f/%.1f m, blocker=%s)' %
                    (reason, self.s or 0.0, self.route.length,
                     'none' if blocker is None else '%.2f,%.2f' % blocker))
        return dict(reason=reason, blocker=blocker)

    def find_blocker(self, P, x, y, yaw):
        """Obstacle for the DAGA request (rover frame): closest LiDAR return within
        blocker_corridor_m of the path ahead; else closest return in the front sector."""
        p = self.p
        if P is None or not len(P):
            return None
        W = self._to_world(x, y, yaw, P)
        s0 = self.s or 0.0
        d, sp = self.route.distance_to_path(W, s0 - 0.2, s0 + p['blocker_lookahead_m'])
        r = np.hypot(P[:, 0], P[:, 1])
        m = (d < p['blocker_corridor_m']) & (sp >= s0 - 0.2) & (r < p['blocker_lookahead_m'] + 1.0)
        if not m.any():
            ang = np.abs(np.arctan2(P[:, 1], P[:, 0]))
            m = (ang <= math.radians(p['front_sector_deg'])) & (r < p['front_blocker_range_m'])
        if not m.any():
            return None
        i = int(np.argmin(np.where(m, r, np.inf)))
        return float(P[i, 0]), float(P[i, 1])

    # ------------------------------------------------------------------ obstacle analysis
    def _path_block(self, P, x, y, yaw, s):
        """(blocked, s_block_max, n_blocking) for LiDAR points inside the corridor
        (+-robot_half_width + corridor_margin) along the path ahead (avoid_trigger_m)."""
        p = self.p
        if not len(P):
            return False, None, 0
        r = np.hypot(P[:, 0], P[:, 1])
        near = r < p['avoid_trigger_m'] + 0.5
        if not near.any():
            return False, None, 0
        Pn = P[near]
        W = self._to_world(x, y, yaw, Pn)
        d, sp = self.route.distance_to_path(W, s - 0.2, s + p['avoid_trigger_m'])
        hw = p['robot_half_width_m'] + p['corridor_margin_m']
        m = (d < hw) & (sp >= s - 0.2) & (sp <= s + p['avoid_trigger_m'])
        if not m.any():
            return False, None, 0
        return True, float(sp[m].max()), int(m.sum())

    def _goal_blocked(self, P, x, y, yaw, d_goal):
        p = self.p
        if not len(P) or d_goal <= p['wp_reached_m']:
            return False, float('inf')
        gx, gy = self.route.point_at(self.route.length)
        g = self._to_robot(x, y, yaw, [(gx, gy)])[0]
        dg = np.hypot(P[:, 0] - g[0], P[:, 1] - g[1])
        m = dg < p['goal_block_radius_m']
        if m.sum() < p['goal_block_min_points']:
            return False, float('inf')
        rng = float(np.hypot(P[m, 0], P[m, 1]).min())
        return rng < d_goal, rng           # the obstacle is in front of / on the goal

    # ------------------------------------------------------------------ main step
    def step(self, t, pose, pose_age, P, scan_age, engaged, v_meas=None):
        p = self.p
        ev = []
        hold = False
        if self.pending_hold:
            hold, self.pending_hold = True, False
        dt = 0.0 if self.t_last is None else max(0.0, t - self.t_last)
        self.t_last = t

        if self.route is None or self.state in (IDLE, DONE):
            self.v_cmd = self.w_cmd = 0.0
            self.engaged = engaged
            return Command(0.0, 0.0, hold, None, ev)

        # ---- not engaged (not armed / not GUIDED / other controller): freeze timers ----
        if not engaged:
            if self.engaged:
                self._event(ev, 'PAUSE (not armed+GUIDED or another controller is running)')
            self.engaged = False
            self._freeze(dt)
            self.v_cmd = self.w_cmd = 0.0
            return Command(0.0, 0.0, hold, None, ev)
        if not self.engaged:
            self.engaged = True
            self._event(ev, 'ENGAGED state=%s' % self.state)
            self.reproject = True          # the rover may have been moved by hand meanwhile
            self.no_fwd_since = None
            self.pp.reset()

        if self.state == REROUTE_WAIT:
            if t - self.t_req > p['reroute_timeout_s']:
                self._finish('FAILED', ev, dict(reason='reroute_timeout_%.0fs' % p['reroute_timeout_s']))
                hold, self.pending_hold = True, False
            self.v_cmd = self.w_cmd = 0.0
            return Command(0.0, 0.0, hold, None, ev)

        # ---- stale data -> stop ----
        pose_ok = pose is not None and pose_age is not None and pose_age <= p['pose_timeout_s']
        scan_ok = P is not None and scan_age is not None and scan_age <= p['scan_timeout_s']
        if not (pose_ok and scan_ok):
            if not self.stale:
                self._event(ev, 'STOP stale %s (pose_age=%s scan_age=%s)' % (
                    'pose' if not pose_ok else 'scan',
                    'none' if pose_age is None else '%.2f' % pose_age,
                    'none' if scan_age is None else '%.2f' % scan_age))
            self.stale = True
            self._freeze(dt)
            self.v_cmd = self.w_cmd = 0.0
            return Command(0.0, 0.0, hold, None, ev)
        if self.stale:
            self.stale = False
            self._event(ev, 'RESUME pose and scan fresh again')
            self.prog_ref = (t, self.s_best)

        x, y, yaw = pose
        P = np.asarray(P, dtype=float).reshape(-1, 2)
        route = self.route

        # ---- where am I on the path ----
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
        nwp = len(route.wp_s)
        while self.next_wp < nwp - 1 and (s >= route.wp_s[self.next_wp] - p['wp_reached_m'] or
                                          math.hypot(*(route.wp_xy[self.next_wp] - (x, y))) <= p['wp_reached_m']):
            self._event(ev, 'WP_REACHED %d/%d (s=%.1f m of %.1f m)' % (self.next_wp + 1, nwp, s, route.length))
            self.next_wp += 1

        # ---- goal ----
        gx, gy = route.point_at(route.length)
        d_goal = math.hypot(gx - x, gy - y)
        if d_goal <= p['goal_tolerance_m'] or (s >= route.length - 0.05 and d_goal <= p['goal_pass_tolerance_m']):
            if self.next_wp < nwp:
                self.next_wp = nwp
            self._finish('GOAL_REACHED', ev, dict(dist='%.2fm' % d_goal,
                                                  by='tolerance' if d_goal <= p['goal_tolerance_m'] else 'passed'))
            return Command(0.0, 0.0, True, None, ev)

        # ---- obstacle covering the goal ----
        gb, g_rng = self._goal_blocked(P, x, y, yaw, d_goal)
        if self.state != GOAL_BLOCKED_APPROACH:
            if gb:
                self.goal_block_since = self.goal_block_since or t
                if t - self.goal_block_since >= p['goal_block_persist_s']:
                    self.state = GOAL_BLOCKED_APPROACH
                    self.t_goal_approach = t
                    self._event(ev, 'GOAL_BLOCKED detected: obstacle %.2f m ahead, goal %.2f m -> approach, '
                                    'stop at %.1f m clearance, HOLD (no reroute)' % (g_rng, d_goal, p['goal_stop_clear_m']))
            else:
                self.goal_block_since = None
        if self.state == GOAL_BLOCKED_APPROACH:
            if g_rng <= p['goal_stop_clear_m'] or t - self.t_goal_approach > p['goal_approach_max_s']:
                self._finish('GOAL_BLOCKED', ev, dict(dist='%.2fm' % d_goal,
                                                      clearance='%.2fm' % min(g_rng, 99.0)))
                return Command(0.0, 0.0, True, None, ev)

        # ---- obstacle on the path ahead ----
        blocked, s_blk, n_blk = self._path_block(P, x, y, yaw, s)
        if self.state == TRACK and blocked:
            self.state = AVOID
            self.t_avoid = t
            self.clear_since = None
            self.recoveries = 0
            self.s_rejoin = None
            self.avoid_side = 0
            self._event(ev, 'AVOID_START obstacle on the path %.1f m ahead (%d points)' % (s_blk - s, n_blk))
        if self.state in (AVOID, RECOVER):
            if blocked:
                self.clear_since = None
                self.s_rejoin = max(self.s_rejoin or 0.0, min(route.length, s_blk + p['rejoin_after_m']))
            elif self.state == AVOID:
                self.clear_since = self.clear_since or t
                if t - self.clear_since >= p['exit_clear_s']:
                    self._event(ev, 'AVOID_END path clear (%.1f s, s=%.1f m)' % (t - self.t_avoid, s))
                    self.state = TRACK
                    self.pp.reset()
            if self.state in (AVOID, RECOVER) and t - self.t_avoid >= p['max_avoid_s']:
                rr = self._request_reroute(t, 'max_avoid_time_%.0fs' % p['max_avoid_s'], P, x, y, yaw, ev)
                if rr or self.state == DONE:
                    return Command(0.0, 0.0, self.state == DONE, rr, ev)

        # ---- progress watchdog / off path -> DAGA reroute ----
        if self.s_best - self.prog_ref[1] >= p['progress_m']:
            self.prog_ref = (t, self.s_best)
        elif t - self.prog_ref[0] >= p['no_progress_timeout_s']:
            rr = self._request_reroute(t, 'no_progress_%.1fm_in_%.0fs' % (p['progress_m'], p['no_progress_timeout_s']),
                                       P, x, y, yaw, ev)
            if rr or self.state == DONE:
                return Command(0.0, 0.0, self.state == DONE, rr, ev)
            self.prog_ref = (t, self.s_best)
        if dist > p['max_cte_m']:
            rr = self._request_reroute(t, 'off_path_%.1fm' % dist, P, x, y, yaw, ev)
            if rr or self.state == DONE:
                return Command(0.0, 0.0, self.state == DONE, rr, ev)

        # ---- recovery (back up) ----
        if self.state == RECOVER:
            if t - self.t_rec < p['recover_s'] and self._rear_clear(P):
                self.v_cmd, self.w_cmd = p['recover_v'], 0.0
                return Command(self.v_cmd, 0.0, hold, None, ev)
            self._event(ev, 'RECOVER_DONE backed up %.1f s' % (t - self.t_rec))
            self.state = AVOID
            self.no_fwd_since = None
            self.v_cmd = self.w_cmd = 0.0

        # ---- pure pursuit reference ----
        v_cap = None
        if self.state == AVOID:
            v_cap = p['avoid_v_max']
        elif self.state == GOAL_BLOCKED_APPROACH:
            v_cap = p['goal_approach_v']
        pp = self.pp.compute(route, s, cte, x, y, yaw, v_meas if v_meas is not None else self.v_cmd, v_cap)

        # ---- DWA ----
        if self.state == AVOID:
            s_rj = self.s_rejoin if self.s_rejoin is not None else min(route.length, s + p['avoid_trigger_m'])
            rj = self._to_robot(x, y, yaw, [route.point_at(s_rj)])[0]
            fd = free_direction(P, (rj[0], rj[1]), p['gap_half_width_m'], p['gap_lookahead_m'],
                                prefer=self.w_cmd, side=self.avoid_side)
            goal = fd[1] if fd else (rj[0], rj[1])
            if fd and not self.avoid_side:
                d_side = wrap(fd[0] - math.atan2(rj[1], rj[0]))
                if abs(d_side) > math.radians(2.5):       # commit to the side around the obstacle
                    self.avoid_side = 1 if d_side > 0 else -1
                    self._event(ev, 'AVOID_SIDE %s' % ('left' if d_side > 0 else 'right'))
            path_pts = self._to_robot(x, y, yaw, route.points_between(s, s_rj + 1.0)[::3])
            weights = p['avoid_weights']
        else:
            goal = pp.look_robot
            path_pts = self._to_robot(x, y, yaw, route.points_between(
                s - 0.2, s + pp.L + self.dwa.v_max * self.dwa.horizon)[::2])
            weights = p['track_weights']
        res = self.dwa.plan(self.v_cmd, self.w_cmd, P, goal, path_pts, (pp.v, pp.w), weights, v_cap,
                            allow_passthrough=self.state != AVOID)

        if res.forward_ok or (pp.rotating and self.state != AVOID):
            self.no_fwd_since = None
        else:
            self.no_fwd_since = self.no_fwd_since or t
            waited = t - self.no_fwd_since
            if waited >= p['recover_after_s'] and self.recoveries < p['max_recoveries'] and self._rear_clear(P):
                self.recoveries += 1
                if self.state == TRACK:
                    self.state = AVOID
                    self.t_avoid = t
                self.state = RECOVER
                self.t_rec = t
                self._event(ev, 'RECOVER #%d no admissible forward trajectory -> back up' % self.recoveries)
                self.v_cmd, self.w_cmd = p['recover_v'], 0.0
                return Command(self.v_cmd, 0.0, hold, None, ev)
            if waited >= p['give_up_s'] and (self.recoveries >= p['max_recoveries'] or not self._rear_clear(P)):
                rr = self._request_reroute(t, 'no_forward_trajectory_%.0fs' % p['give_up_s'], P, x, y, yaw, ev)
                if rr or self.state == DONE:
                    return Command(0.0, 0.0, self.state == DONE, rr, ev)

        v, w = (res.v, res.w) if res.ok else (0.0, 0.0)
        # output ramp (the DWA window spans window_time_s; the command changes by at most
        # acc_v / dec_v / acc_w per control period)
        cdt = 1.0 / p['rate']
        v = min(max(v, self.v_cmd - self.dwa.dec_v * cdt), self.v_cmd + self.dwa.acc_v * cdt)
        w = min(max(w, self.w_cmd - self.dwa.acc_w * cdt), self.w_cmd + self.dwa.acc_w * cdt)
        if not res.ok:
            v, w = 0.0, 0.0               # nothing admissible: stop now (no ramp)
        self.v_cmd, self.w_cmd = v, w
        self.diag = dict(s=s, cte=cte, d_goal=d_goal, L=pp.L, v_ref=pp.v, w_ref=pp.w, alpha=pp.alpha,
                         rotating=pp.rotating, clearance=res.clearance, ref_clearance=res.ref_clearance,
                         passthrough=res.passthrough, n_ok=res.n_ok, blocked=blocked,
                         look_xy=pp.look_xy)
        return Command(v, w, hold, None, ev)

    def _freeze(self, dt):
        """Shift the watchdog timers while the rover is not allowed to drive."""
        t0, s0 = self.prog_ref
        if t0 is not None:
            self.prog_ref = (t0 + dt, s0)
        if self.t_avoid is not None:
            self.t_avoid += dt
        if self.t_req is not None and self.state == REROUTE_WAIT:
            self.t_req += dt
        self.no_fwd_since = None

    # ------------------------------------------------------------------ status
    def status(self):
        r = self.route
        st = dict(state=self.state, result=self.result, engaged=self.engaged, stale=self.stale,
                  route_kind=self.route_kind, route_id=self.route_id, reroutes=self.n_reroutes,
                  v_cmd=round(self.v_cmd, 3), w_cmd=round(self.w_cmd, 3))
        if r is not None:
            st.update(length=round(r.length, 2), s=round(self.s or 0.0, 2), cte=round(self.cte, 3),
                      wp_next=min(self.next_wp + 1, len(r.wp_s)), wp_total=len(r.wp_s))
        for k in ('d_goal', 'v_ref', 'w_ref', 'clearance', 'ref_clearance', 'passthrough', 'blocked'):
            if k in self.diag:
                v = self.diag[k]
                st[k] = round(v, 3) if isinstance(v, float) and math.isfinite(v) else v
        return st
