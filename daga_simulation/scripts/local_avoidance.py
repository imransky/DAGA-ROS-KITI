#!/usr/bin/env python3
"""
local_avoidance.py - LOCAL obstacle avoidance under the DAGA global plan.

DAGA stays the only GLOBAL planner (the waypoint mission). This node is the
LOCAL layer that runs on the companion computer, the way BendyRuler/Dijkstra
would run inside ArduPilot, but under our control:

  AUTO  : ArduRover follows the DAGA mission. This node watches the RPLIDAR
          scan inside a corridor along the line to the current mission item.
  AVOID : something is in that corridor within ~avoid_trigger_m -> switch to
          GUIDED and drive around it with a local planner (method: dwa =
          gap selection for a sub-goal + Dynamic Window Approach),
          commanding body-frame speed + yaw rate through MAVROS
          (/mavros/setpoint_raw/local, MAV_FRAME_BODY_NED; ArduRover 4.4
          GUIDED "set_desired_turn_rate_and_speed").
  EXIT  : the corridor to the current mission item is clear again
          -> mission/set_current(item) + AUTO; the DAGA mission continues.
  RECOVER: no admissible forward trajectory for ~recover_after_s -> back up
          straight (~recover_v, max ~recover_s) if the LiDAR shows the space
          behind is free, then plan again (at most ~max_recoveries per episode).
  GIVE UP: (a) no admissible forward trajectory for ~give_up_s (after the
          recoveries are used up or the rear is blocked), or
          (b) less than ~progress_m of progress toward the mission item (and
          less than ~progress_m displacement) for ~no_progress_timeout_s, or
          (c) ~max_avoid_s in GUIDED in total.
          -> turn to face the target/obstacle (max ~face_s) so the obstacle is
          inside the front +-35 deg sector, then HOLD (speed 0). The UNCHANGED
          v2.2 stuck rule of daga_mission_manager.py (front_min < 1.5 m,
          speed < 0.05 m/s for 5 s) then sends the normal 8-value DAGA reroute
          request. The node stays disengaged until REROUTE_ACTIVE_ (new
          mission, the manager sets AUTO). If no request comes within
          ~hold_fallback_s (nothing in the front sector), it returns to AUTO.
          ~give_up_face_blocker (default true): the rover is turned to face the
          obstacle that BLOCKS THE PATH to the current mission item (closest LiDAR
          return in a +-~blocker_corridor_m strip along the straight line rover ->
          item, up to the item + 1 m), not simply the nearest return (often a wall).
          The stuck rule's obstacle position (rover + front_min along the bearing of
          the nearest front return) then is the blocker, so DAGA reroutes around the
          right thing. Too close to spin -> back up first (rear clear, max 5 s; rear
          blocked -> pull forward slowly instead if the strip ahead is clear);
          facing within ~face_tol_deg (max ~face_blocker_s); blocker farther than
          ~creep_until_m -> creep toward it (stop >= ~creep_min_clear_m, max
          ~creep_max_s). No blocker in the strip -> face the bearing to the item.
          Log: 'GIVEUP_FACE target=box at (lat,lon) dist=.. bearing=..'.

BLOCKED WAYPOINTS (~skip_blocked_waypoints, default false = old behaviour):
  A mission item whose position is covered by an obstacle can never be reached, so
  driving at it only ends in GIVE UP + a DAGA reroute. With skip_blocked_waypoints
  the node checks the CURRENT item while it is <= ~wp_block_check_range_m ahead: if
  >= ~wp_block_min_points LiDAR returns lie within ~wp_block_radius_m of the item for
  ~wp_block_persist_s, AND the LiDAR beam towards the item stops short of it (the
  obstacle really sits on / in front of the item, not just beside it), AND the item is
  >= ~wp_block_min_range_m ahead (closer than that the GPS/heading error is too large;
  the normal avoidance / give-up handles it), then
  - intermediate item: 'WP n BLOCKED -> SKIPPED': mission/set_current(n+1) (in AUTO
    the rover just goes on; in GUIDED the avoidance targets n+1 and returns AUTO with
    n+1). No stop, no reroute.
  - final item (the DAGA goal): 'GOAL_BLOCKED': GUIDED, approach slowly
    (~goal_approach_v) and stop when the nearest return in the front +-35 deg sector is
    <= ~goal_stop_clear_m, then HOLD. goal_monitor publishes GOAL_BLOCKED. No reroute:
    the stop distance (1.8 m) is outside the mission manager stuck rule (1.5 m).
  Anything else that blocks (walls, U-traps, ...) keeps the GIVE UP -> HOLD -> stuck
  rule -> DAGA reroute fallback.

The node yields immediately when someone else changes the mode (e.g. the
mission manager's HOLD before a reroute) and while a reroute is in progress
(/daga/reroute/jetson_status REROUTE_REQUEST_/REROUTE_RECEIVED_), and
re-arms after REROUTE_ACTIVE_ (new mission).

Inputs are the ones the real KITI has: /scan (RPLIDAR A3),
/mavros/global_position/global, /mavros/global_position/compass_hdg,
/mavros/state, /mavros/mission/waypoints. No Gazebo ground truth is used.
"""
import math
import time

import numpy as np
import rospy
from mavros_msgs.msg import PositionTarget, State, WaypointList
from mavros_msgs.srv import SetMode, WaypointSetCurrent
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64, String

R_EARTH = 6378137.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def free_direction(pts, goal, half_width, lookahead, prefer=0.0, step_deg=5.0, max_deg=180.0):
    """Gap selection: the heading (robot frame) closest to the goal bearing
    whose straight corridor of +-half_width is free for `lookahead` m.
    Returns (angle, subgoal_xy) or None. Breaks the head-on symmetry of DWA."""
    gx, gy = goal
    gb = math.atan2(gy, gx)
    L = min(lookahead, math.hypot(gx, gy))
    P = np.asarray(pts) if len(pts) else np.zeros((0, 2))
    cands = []
    for k in range(0, int(max_deg / step_deg) + 1):
        for sgn in ((1, -1) if k else (1,)):
            a = gb + sgn * math.radians(k * step_deg)
            if abs(wrap(a)) > math.radians(max_deg):
                continue
            ux, uy = math.cos(a), math.sin(a)
            if len(P):
                along = P[:, 0] * ux + P[:, 1] * uy
                lat = -P[:, 0] * uy + P[:, 1] * ux
                if np.any((along > 0) & (along < L) & (np.abs(lat) < half_width)):
                    continue
            cands.append((k * step_deg + (0.5 if sgn * prefer < 0 else 0.0), a))
        if cands:
            break
    if not cands:
        return None
    a = min(cands)[1]
    return a, (L * math.cos(a), L * math.sin(a))


class DWA(object):
    """Dynamic Window Approach for a differential-drive robot (robot frame:
    x forward, y left, yaw CCW)."""

    def __init__(self, p):
        self.p = p

    def plan(self, v0, w0, pts, goal):
        """Return ((v, w) or None, admissible_forward_exists)."""
        p = self.p
        dt = 1.0 / p['rate']
        vs = np.linspace(max(0.0, v0 - p['acc_v'] * dt), min(p['v_max'], v0 + p['acc_v'] * dt),
                         p['v_samples'])
        ws = np.linspace(max(-p['w_max'], w0 - p['acc_w'] * dt), min(p['w_max'], w0 + p['acc_w'] * dt),
                         p['w_samples'])
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]                 # (T,)
        steps = int(round(p['horizon'] / p['sim_dt']))
        t = np.arange(1, steps + 1) * p['sim_dt']                       # (S,)
        TH = W[:, None] * t[None, :]                                     # (T,S)
        # exact unicycle integration (arc), straight line when w ~ 0
        small = np.abs(W) < 1e-6
        Wsafe = np.where(small, 1.0, W)
        X = np.where(small[:, None], V[:, None] * t[None, :], (V / Wsafe)[:, None] * np.sin(TH))
        Y = np.where(small[:, None], 0.0, (V / Wsafe)[:, None] * (1 - np.cos(TH)))
        if len(pts):
            P = np.asarray(pts)                                          # (P,2)
            d = np.hypot(X[:, :, None] - P[None, None, :, 0], Y[:, :, None] - P[None, None, :, 1])
            clear = d.min(axis=(1, 2))                                   # (T,)
        else:
            clear = np.full(V.shape, np.inf)
        # ESCAPE: already closer than robot_radius (e.g. a box right beside the rover after
        # a recovery) -> nothing would ever be admissible and the rover gives up again and
        # again. Then allow trajectories that get no closer than now (floor escape_floor_m,
        # just outside the 0.30 m half width); they lead out of the tight spot.
        need = p['robot_radius']
        if len(pts):
            d0 = float(np.hypot(P[:, 0], P[:, 1]).min())
            if d0 < need:
                need = max(p.get('escape_floor', 0.32), d0 - 0.02)
        ok = clear >= need
        if not ok.any():
            return None, False
        forward_ok = bool((ok & (V >= p['min_forward_v'])).any())
        gx, gy = goal
        xe, ye, the = X[:, -1], Y[:, -1], TH[:, -1]
        head_err = np.abs((np.arctan2(gy - ye, gx - xe) - the + np.pi) % (2 * np.pi) - np.pi) / np.pi
        dist_after = np.hypot(gx - xe, gy - ye)
        cost = (p['w_heading'] * head_err
                + p['w_clear'] / np.clip(clear, 1e-3, p['clear_cap'])
                + p['w_speed'] * (p['v_max'] - V) / p['v_max']
                + p['w_progress'] * dist_after)
        cost = np.where(ok, cost, np.inf)
        i = int(np.argmin(cost))
        return (float(V[i]), float(W[i])), forward_ok


class LocalAvoidance(object):
    IDLE, AVOID, RECOVER, FACING, GAVE_UP = 'IDLE', 'AVOID', 'RECOVER', 'FACING', 'GAVE_UP'
    GOAL_STOP, GOAL_HELD = 'GOAL_STOP', 'GOAL_HELD'

    def __init__(self):
        rospy.init_node('local_avoidance')
        g = rospy.get_param
        self.method = g('~method', 'dwa')
        self.rate = float(g('~rate', 10.0))
        self.trigger = float(g('~avoid_trigger_m', 2.5))
        self.half_w = float(g('~robot_half_width_m', 0.30))
        self.margin = float(g('~corridor_margin_m', 0.15))
        self.laser_x = float(g('~laser_x_m', 0.10))
        self.exit_clear_s = float(g('~exit_clear_s', 1.0))
        self.give_up_s = float(g('~give_up_s', 3.0))
        self.wp_radius = float(g('~wp_radius_m', 0.5))
        self.scan_max = float(g('~scan_use_max_m', 3.0))
        self.gap_half = float(g('~gap_half_width_m', 0.50))
        self.gap_look = float(g('~gap_lookahead_m', 3.0))
        self.gap_max_deg = float(g('~gap_max_deg', 180.0))
        self.progress_m = float(g('~progress_m', 0.3))
        self.no_progress_s = float(g('~no_progress_timeout_s', 12.0))
        self.max_avoid_s = float(g('~max_avoid_s', 30.0))
        self.face_s = float(g('~face_s', 3.0))
        self.hold_fallback_s = float(g('~hold_fallback_s', 12.0))
        self.front_sector = math.radians(float(g('~front_sector_deg', 35.0)))
        self.obstacle_distance = float(g('~obstacle_distance', 1.5))
        self.recover_after_s = float(g('~recover_after_s', 1.0))
        self.recover_v = float(g('~recover_v', -0.15))
        self.recover_s = float(g('~recover_s', 2.0))
        self.max_recoveries = int(g('~max_recoveries', 2))
        self.rover_half_len = float(g('~rover_half_length_m', 0.30))
        # spin in place only if every return is farther than the footprint corner (0.41 m)
        self.face_min_clear = float(g('~face_min_clear_m', 0.42))
        self.face_blocker = bool(g('~give_up_face_blocker', True))
        self.blocker_hw = float(g('~blocker_corridor_m', 0.6))
        self.face_tol = math.radians(float(g('~face_tol_deg', 10.0)))
        self.face_blocker_s = float(g('~face_blocker_s', 8.0))
        self.creep_until = float(g('~creep_until_m', 1.4))
        self.creep_min_clear = float(g('~creep_min_clear_m', 0.5))
        self.creep_v = float(g('~creep_v', 0.12))
        self.creep_max_s = float(g('~creep_max_s', 10.0))
        # blocked waypoints
        self.skip_blocked = bool(g('~skip_blocked_waypoints', False))
        self.block_radius = float(g('~wp_block_radius_m', 0.6))
        self.block_persist = float(g('~wp_block_persist_s', 0.5))
        self.block_range = float(g('~wp_block_check_range_m', 5.0))
        self.block_min_pts = int(g('~wp_block_min_points', 3))
        self.block_min_range = float(g('~wp_block_min_range_m', 1.5))
        self.goal_stop_clear = float(g('~goal_stop_clear_m', 1.8))
        self.goal_approach_v = float(g('~goal_approach_v', 0.25))
        self.goal_max_s = float(g('~goal_approach_max_s', 30.0))
        p = dict(rate=self.rate,
                 v_max=float(g('~v_max', 0.5)), w_max=float(g('~w_max', 1.0)),
                 acc_v=float(g('~acc_v', 0.5)), acc_w=float(g('~acc_w', 2.0)),
                 v_samples=int(g('~v_samples', 6)), w_samples=int(g('~w_samples', 15)),
                 horizon=float(g('~horizon_s', 2.0)), sim_dt=float(g('~sim_dt', 0.2)),
                 robot_radius=float(g('~robot_radius_m', 0.43)),   # footprint corner 0.41 m
                 min_forward_v=float(g('~min_forward_v', 0.08)),
                 w_heading=float(g('~w_heading', 1.0)), w_clear=float(g('~w_clear', 0.3)),
                 w_speed=float(g('~w_speed', 0.3)), w_progress=float(g('~w_progress', 0.2)),
                 clear_cap=float(g('~clear_cap_m', 1.5)),
                 escape_floor=float(g('~escape_floor_m', 0.32)))
        if self.method != 'dwa':
            rospy.logwarn('local_avoidance: unknown method %s, using dwa', self.method)
        self.planner = DWA(p)

        self.state = None
        self.fix = None
        self.hdg = None
        self.scan = None
        self.wps = None
        self.reroute_busy = False
        self.mode_ours = False
        self.phase = self.IDLE
        self.target_seq = None
        self.suppressed_seq = None
        self.clear_since = None
        self.no_forward_since = None
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.wp_sig = None
        self.skipped = set()
        self.block_since = {}

        rospy.Subscriber('/mavros/state', State, self.state_cb)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self.fix_cb)
        rospy.Subscriber('/mavros/global_position/compass_hdg', Float64, self.hdg_cb)
        rospy.Subscriber('/mavros/mission/waypoints', WaypointList, self.wp_cb)
        rospy.Subscriber('/scan', LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber('/daga/reroute/jetson_status', String, self.jetson_cb)
        self.sp_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
        self.ev = rospy.Publisher('/daga_sim/events', String, queue_size=10)
        self.mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.cur_srv = rospy.ServiceProxy('/mavros/mission/set_current', WaypointSetCurrent)

    # ------------------------------------------------------------ callbacks
    def state_cb(self, m):
        prev = self.state.mode if self.state else None
        self.state = m
        if self.phase in (self.AVOID, self.RECOVER, self.FACING, self.GOAL_STOP) and \
                m.mode != 'GUIDED' and prev == 'GUIDED':
            self.abort('mode changed to %s by someone else' % m.mode)

    def fix_cb(self, m):
        self.fix = m

    def hdg_cb(self, m):
        self.hdg = math.radians(m.data)

    def wp_cb(self, m):
        self.wps = m
        sig = tuple((w.x_lat, w.y_long) for w in m.waypoints)
        if sig != self.wp_sig:                 # new mission: forget skipped / blocked items
            self.wp_sig = sig
            self.skipped = set()
            self.block_since = {}
            if self.phase in (self.GOAL_STOP, self.GOAL_HELD):
                self.phase = self.IDLE

    def scan_cb(self, m):
        self.scan = m

    def jetson_cb(self, m):
        s = m.data
        if s.startswith('REROUTE_REQUEST_') or s.startswith('REROUTE_RECEIVED_'):
            if not self.reroute_busy:
                self.reroute_busy = True
                if self.phase in (self.AVOID, self.RECOVER, self.FACING, self.GOAL_STOP):
                    self.abort('reroute in progress (%s)' % s)
        elif s.startswith('REROUTE_ACTIVE_') or s.startswith('FAILED_'):
            self.reroute_busy = False
            self.suppressed_seq = None
            self.phase = self.IDLE

    # ------------------------------------------------------------ helpers
    def event(self, text):
        rospy.logwarn('[local_avoidance] %s', text)
        self.ev.publish(String(data='AVOID ' + text))

    def scan_points(self):
        """Scan returns in the robot frame (x fwd, y left), within scan_max."""
        s = self.scan
        pts = []
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < s.range_min or r > min(s.range_max, self.scan_max):
                continue
            a = s.angle_min + i * s.angle_increment
            pts.append((self.laser_x + r * math.cos(a), r * math.sin(a)))
        return pts

    def target_robot_frame(self):
        """Current mission item (lat/lon) in the robot frame."""
        wl = self.wps.waypoints
        seq = self.wps.current_seq
        if seq < 0 or seq >= len(wl):
            return None
        t = wl[seq]
        lat0 = math.radians(self.fix.latitude)
        de = math.radians(t.y_long - self.fix.longitude) * R_EARTH * math.cos(lat0)
        dn = math.radians(t.x_lat - self.fix.latitude) * R_EARTH
        # compass heading: clockwise from North. Robot x = heading direction.
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        x = dn * c + de * s
        y = dn * s - de * c
        return seq, x, y

    def corridor_blocked(self, pts, gx, gy, lookahead):
        d = math.hypot(gx, gy)
        if d < 1e-3:
            return False
        ux, uy = gx / d, gy / d
        L = min(lookahead, d)
        hw = self.half_w + self.margin
        for (px, py) in pts:
            along = px * ux + py * uy
            lat = -px * uy + py * ux
            if 0.0 < along < L and abs(lat) < hw:
                return True
        return False

    def set_mode(self, mode):
        try:
            return self.mode_srv(base_mode=0, custom_mode=mode).mode_sent
        except rospy.ServiceException as e:
            rospy.logwarn('set_mode %s failed: %s', mode, e)
            return False

    def send(self, v, w):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_BODY_NED
        sp.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
                        PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                        PositionTarget.IGNORE_YAW)
        sp.velocity.x = v          # body forward (MAVROS: base_link FLU -> FRD)
        sp.yaw_rate = w            # CCW positive in ROS
        self.sp_pub.publish(sp)
        self.v_cmd, self.w_cmd = v, w

    def back_to_auto(self, seq):
        self.send(0.0, 0.0)
        try:
            self.cur_srv(wp_seq=seq)
        except rospy.ServiceException as e:
            rospy.logwarn('set_current failed: %s', e)
        self.mode_ours = False
        self.set_mode('AUTO')

    def en_now(self):
        lat0 = math.radians(self.fix.latitude)
        return (math.radians(self.fix.longitude) * R_EARTH * math.cos(lat0),
                math.radians(self.fix.latitude) * R_EARTH)

    def front_blocked(self):
        """Same test as the mission manager: a return < obstacle_distance in +-35 deg."""
        s = self.scan
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and s.range_min <= r < self.obstacle_distance:
                if abs(wrap(s.angle_min + i * s.angle_increment)) <= self.front_sector:
                    return True
        return False

    def rear_clear(self, pts):
        """Free straight strip behind the rover for one recovery back-up (+0.10 m)."""
        back = abs(self.recover_v) * self.recover_s + 0.10
        for (px, py) in pts:
            if -(self.rover_half_len + back) < px < 0.0 and abs(py) < self.half_w + 0.10:
                return False
        return True

    def front_strip_clear(self, pts, ahead=0.6):
        """Free straight strip ahead of the rover (half width + 0.05 m) for `ahead` m."""
        for (px, py) in pts:
            if 0.0 <= px < self.rover_half_len + ahead and abs(py) < self.half_w + 0.05:
                return False
        return True

    def min_point_dist(self, pts):
        return min((math.hypot(px, py) for px, py in pts), default=float('inf'))

    def front_min(self):
        """Nearest return in the front +-35 deg sector (raw range, like the mission manager)."""
        s = self.scan
        best = float('inf')
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and s.range_min <= r <= s.range_max and \
                    abs(wrap(s.angle_min + i * s.angle_increment)) <= self.front_sector:
                best = min(best, r)
        return best

    def wp_blocked(self, seq, gx, gy):
        """Is mission item seq (robot frame gx, gy) covered by an obstacle, persistently?"""
        d = math.hypot(gx, gy)
        now = time.time()
        if d > self.block_range or d < max(self.wp_radius, self.block_min_range):
            self.block_since.pop(seq, None)
            return False
        s = self.scan
        n = 0
        lim = d + self.block_radius
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < s.range_min or r > min(s.range_max, lim):
                continue
            a = s.angle_min + i * s.angle_increment
            px, py = self.laser_x + r * math.cos(a), r * math.sin(a)
            if math.hypot(px - gx, py - gy) < self.block_radius:
                n += 1
        # beam check: the returns around the bearing of the item (+-0.3 m at its range)
        # must end before the item, i.e. the item is behind / inside the obstacle
        b = math.atan2(gy, gx - self.laser_x)
        half = math.atan2(0.3, max(d, 0.5))
        beam = min([r for i, r in enumerate(s.ranges)
                    if math.isfinite(r) and r >= s.range_min and
                    abs(math.atan2(math.sin(s.angle_min + i * s.angle_increment - b),
                                   math.cos(s.angle_min + i * s.angle_increment - b))) <= half]
                   or [float('inf')])
        if n < self.block_min_pts or beam > d:
            self.block_since.pop(seq, None)
            return False
        t0 = self.block_since.setdefault(seq, now)
        return now - t0 >= self.block_persist

    def handle_blocked(self, seq, gx, gy):
        """skip_blocked_waypoints: True if it acted (caller returns)."""
        if seq in self.skipped or not self.wp_blocked(seq, gx, gy):
            return False
        last = len(self.wps.waypoints) - 1
        d = math.hypot(gx, gy)
        self.skipped.add(seq)
        if seq < last:
            self.event('WP %d BLOCKED -> SKIPPED (obstacle within %.1f m of the waypoint, %.1f m ahead) '
                       '-> item %d' % (seq, self.block_radius, d, seq + 1))
            try:
                self.cur_srv(wp_seq=seq + 1)
            except rospy.ServiceException as e:
                rospy.logwarn('set_current failed: %s', e)
            if self.phase == self.AVOID:       # keep avoiding, now toward the next item
                self.ref = (time.time(), float('inf'), self.en_now())
            return True
        self.event('GOAL BLOCKED item %d (obstacle within %.1f m of the goal, %.1f m ahead) -> '
                   'approach, stop at %.1f m clearance, HOLD (no reroute)' %
                   (seq, self.block_radius, d, self.goal_stop_clear))
        self.phase = self.GOAL_STOP
        self.t_goal = time.time()
        if self.state.mode != 'GUIDED':
            self.send(0.0, 0.0)
            if self.set_mode('GUIDED'):
                self.mode_ours = True
        return True

    def goal_stop_step(self, seq, gx, gy, pts):
        fm = self.front_min()
        dist = math.hypot(gx, gy)
        timeout = time.time() - self.t_goal > self.goal_max_s
        if self.state.mode != 'GUIDED' and not timeout and time.time() - self.t_goal < 3.0:
            return
        if fm <= self.goal_stop_clear or dist <= self.wp_radius or timeout or self.state.mode != 'GUIDED':
            self.send(0.0, 0.0)
            self.mode_ours = False
            self.phase = self.GOAL_HELD          # before HOLD, so state_cb does not see a yield
            self.set_mode('HOLD')
            self.event('GOAL_BLOCKED item %d dist=%.2f clearance=%.2f -> HOLD%s' %
                       (seq, dist, fm, ' (approach timeout)' if timeout else ''))
            return
        best, _ = self.planner.plan(self.v_cmd, self.w_cmd, pts, (gx, gy))
        if best is None:
            self.send(0.0, 0.0)
        else:
            v = min(best[0], self.goal_approach_v if fm > self.goal_stop_clear + 0.7 else 0.12)
            self.send(v, best[1])

    def give_up(self, seq, why):
        self.event('GIVE UP item %d (%s) after %.1f s in GUIDED -> face obstacle, HOLD; '
                   'stuck rule decides on DAGA reroute' % (seq, why, time.time() - self.t_start))
        self.suppressed_seq = seq
        self.phase = self.FACING
        self.t_face = time.time()
        self.face_stage = 'backoff'
        self.t_stage = time.time()
        self.face_logged = False
        self.backoffs = 1

    def find_blocker(self, pts, gx, gy):
        """Closest return in a +-blocker_hw strip along rover -> item (up to item + 1 m).
        Returns (range, bearing, x, y) in the robot frame, or None."""
        d = math.hypot(gx, gy)
        if d < 1e-3:
            return None
        ux, uy = gx / d, gy / d
        best = None
        for (px, py) in pts:
            along = px * ux + py * uy
            lat = -px * uy + py * ux
            if 0.0 < along < d + 1.0 and abs(lat) < self.blocker_hw:
                r = math.hypot(px, py)
                if best is None or r < best[0]:
                    best = (r, math.atan2(py, px), px, py)
        return best

    def robot_to_ll(self, x, y):
        c, s = math.cos(self.hdg), math.sin(self.hdg)
        dn = x * c + y * s
        de = x * s - y * c
        lat0 = math.radians(self.fix.latitude)
        return (self.fix.latitude + math.degrees(dn / R_EARTH),
                self.fix.longitude + math.degrees(de / (R_EARTH * math.cos(lat0))))

    def to_hold(self, why):
        self.send(0.0, 0.0)
        self.phase = self.GAVE_UP
        self.t_hold = time.time()
        self.mode_ours = False
        self.set_mode('HOLD')
        self.event('HOLD (%s; front_min %.2f m, obstacle in front sector: %s)' %
                   (why, self.front_min(), self.front_blocked()))

    def face_blocker_step(self, seq, gx, gy, pts):
        """FACING with give_up_face_blocker: backoff -> turn -> creep -> HOLD."""
        now = time.time()
        b = self.find_blocker(pts, gx, gy)
        if not self.face_logged:
            self.face_logged = True
            if b:
                la, lo = self.robot_to_ll(b[2], b[3])
                self.event('GIVEUP_FACE target=box at (%.7f,%.7f) dist=%.2f bearing=%.0f deg '
                           '(item %d %.1f m)' % (la, lo, b[0], math.degrees(b[1]), seq, math.hypot(gx, gy)))
            else:
                self.event('GIVEUP_FACE target=waypoint bearing=%.0f deg (no return in the path strip)'
                           % math.degrees(math.atan2(gy, gx)))
        ang = b[1] if b else math.atan2(gy, gx)
        if self.face_stage == 'backoff':
            # back up to the turn clearance + 0.1 m, so the corners do not sweep into it
            if self.min_point_dist(pts) >= self.face_min_clear + 0.1 or abs(ang) <= self.face_tol:
                self.face_stage, self.t_stage = 'turn', now
            elif now - self.t_stage < 5.0 and self.rear_clear(pts):
                self.send(self.recover_v, 0.0)
                return
            elif now - self.t_stage < 5.0 and self.front_strip_clear(pts):
                # rear blocked (box beside/behind, e.g. after DWA squeezed past it):
                # pull forward slowly instead until there is room to turn
                self.send(self.creep_v, 0.0)
                return
            else:
                self.to_hold('too close to turn, rear blocked or back-up timeout')
                return
        if self.face_stage == 'turn':
            if abs(ang) <= self.face_tol:
                self.face_stage, self.t_stage = 'creep', now
            elif self.min_point_dist(pts) < self.face_min_clear and self.backoffs < 3 and \
                    now - self.t_face < self.face_blocker_s + 8.0:
                self.backoffs += 1
                self.face_stage, self.t_stage = 'backoff', now
                self.send(0.0, 0.0)
                return
            elif now - self.t_stage > self.face_blocker_s or self.min_point_dist(pts) < self.face_min_clear:
                self.to_hold('turn stopped at %.0f deg off the blocker' % math.degrees(ang))
                return
            else:
                w = max(-0.8, min(0.8, 1.5 * ang))
                self.send(0.0, math.copysign(max(abs(w), 0.25), w))
                return
        if self.face_stage == 'creep':
            fm = self.front_min()
            if not b or fm < self.creep_until or fm <= self.creep_min_clear + 0.05 or \
                    now - self.t_stage > self.creep_max_s:
                self.to_hold('facing the %s' % ('blocker' if b else 'waypoint'))
                return
            self.send(self.creep_v, max(-0.4, min(0.4, 1.0 * ang)))

    def abort(self, why):
        self.event('YIELD: %s' % why)
        self.phase = self.IDLE
        self.mode_ours = False
        self.clear_since = self.no_forward_since = None

    # ------------------------------------------------------------ main loop
    def step(self):
        if not (self.state and self.state.connected and self.state.armed and self.fix and
                self.hdg is not None and self.scan and self.wps and self.wps.waypoints):
            return
        if self.reroute_busy:
            return
        tgt = self.target_robot_frame()
        if tgt is None:
            return
        seq, gx, gy = tgt
        pts = self.scan_points()

        if self.phase == self.FACING and self.face_blocker:
            self.face_blocker_step(seq, gx, gy, pts)
            return
        if self.phase == self.FACING:
            # turn toward the NEAREST return within obstacle_distance (fallback: the target),
            # so the blocking obstacle ends up inside the stuck rule's +-35 deg sector
            near = [(math.hypot(px, py), math.atan2(py, px)) for px, py in pts
                    if math.hypot(px, py) < self.obstacle_distance]
            ang = min(near)[1] if near else math.atan2(gy, gx)
            # never spin in place when a corner could sweep into the obstacle
            if self.front_blocked() or abs(ang) < math.radians(15) or \
                    time.time() - self.t_face > self.face_s or \
                    self.min_point_dist(pts) < self.face_min_clear:
                self.send(0.0, 0.0)
                self.phase = self.GAVE_UP
                self.t_hold = time.time()
                self.mode_ours = False
                self.set_mode('HOLD')
                self.event('HOLD (obstacle in front sector: %s)' % self.front_blocked())
            else:
                self.send(0.0, max(-0.8, min(0.8, 1.5 * ang)))
            return

        if self.phase == self.GAVE_UP:
            if self.state.mode == 'AUTO' and seq != self.suppressed_seq:
                self.phase = self.IDLE   # mission advanced: avoidance allowed again
            elif self.state.mode == 'HOLD' and time.time() - self.t_hold > self.hold_fallback_s:
                # back to the mission WITH local avoidance re-armed (never drive AUTO blind)
                self.event('no reroute request %.0f s after HOLD -> AUTO, avoidance re-armed'
                           % self.hold_fallback_s)
                self.t_hold = float('inf')
                self.suppressed_seq = None
                self.phase = self.IDLE
                self.set_mode('AUTO')
            return

        if self.phase == self.GOAL_HELD:
            return                       # stays until a new mission is uploaded
        if self.phase == self.GOAL_STOP:
            self.goal_stop_step(seq, gx, gy, pts)
            return
        if self.skip_blocked and (self.phase == self.AVOID or
                                  (self.phase == self.IDLE and self.state.mode == 'AUTO')):
            if self.handle_blocked(seq, gx, gy):
                return

        if self.phase == self.IDLE:
            if self.state.mode != 'AUTO' or seq == self.suppressed_seq:
                return
            if math.hypot(gx, gy) <= self.wp_radius:
                return
            if self.corridor_blocked(pts, gx, gy, self.trigger):
                self.target_seq = seq
                self.v_cmd, self.w_cmd = 0.3, 0.0
                self.send(self.v_cmd, 0.0)
                if self.set_mode('GUIDED'):
                    self.mode_ours = True
                    self.phase = self.AVOID
                    self.clear_since = self.no_forward_since = None
                    self.t_start = time.time()
                    self.recoveries = 0
                    self.ref = (self.t_start, math.hypot(gx, gy), self.en_now())
                    self.event('START item %d (obstacle in corridor, target %.1f m)' %
                               (seq, math.hypot(gx, gy)))
            return

        # ---- AVOID / RECOVER (GUIDED) ----
        if self.state.mode != 'GUIDED':
            return  # waiting for the mode change to be reported
        if self.phase == self.RECOVER:
            if time.time() - self.t_rec < self.recover_s and self.rear_clear(pts):
                self.send(self.recover_v, 0.0)
                return
            self.send(0.0, 0.0)
            self.v_cmd, self.w_cmd = 0.0, 0.0
            self.phase = self.AVOID
            self.no_forward_since = None
            self.event('RECOVER done (backed up %.1f s), planning again' % (time.time() - self.t_rec))
            return
        dist = math.hypot(gx, gy)
        blocked = self.corridor_blocked(pts, gx, gy, self.trigger)
        now = time.time()
        if not blocked and now - self.t_start > 1.0:
            self.clear_since = self.clear_since or now
            if now - self.clear_since >= self.exit_clear_s or dist <= self.wp_radius:
                self.event('EXIT item %d (corridor clear, %.1f s in GUIDED)' %
                           (seq, now - self.t_start))
                self.back_to_auto(seq)
                self.phase = self.IDLE
                return
        else:
            self.clear_since = None
        # progress watchdog
        t_ref, d_ref, en_ref = self.ref
        en = self.en_now()
        if d_ref - dist >= self.progress_m or \
                math.hypot(en[0] - en_ref[0], en[1] - en_ref[1]) >= self.progress_m:
            self.ref = (now, dist, en)
        elif now - t_ref >= self.no_progress_s:
            self.give_up(seq, 'no progress > %.1f m for %.0f s' % (self.progress_m, self.no_progress_s))
            return
        if now - self.t_start >= self.max_avoid_s:
            self.give_up(seq, 'max avoidance time %.0f s' % self.max_avoid_s)
            return
        fd = free_direction(pts, (gx, gy), self.gap_half, self.gap_look, prefer=self.w_cmd,
                            max_deg=self.gap_max_deg)
        if fd is None:
            best, forward_ok = None, False
        else:
            best, forward_ok = self.planner.plan(self.v_cmd, self.w_cmd, pts, fd[1])
        if forward_ok:
            self.no_forward_since = None
        else:
            self.no_forward_since = self.no_forward_since or now
            if now - self.no_forward_since >= self.recover_after_s and \
                    self.recoveries < self.max_recoveries and self.rear_clear(pts):
                self.recoveries += 1
                self.phase = self.RECOVER
                self.t_rec = now
                self.send(self.recover_v, 0.0)
                self.event('RECOVER #%d item %d: no forward trajectory -> back up' % (self.recoveries, seq))
                return
            if now - self.no_forward_since >= self.give_up_s:
                self.give_up(seq, 'no admissible forward trajectory for %.1f s' % self.give_up_s)
                return
        if best is None:
            self.send(0.0, 0.0)
        else:
            self.send(best[0], best[1])

    def run(self):
        r = rospy.Rate(self.rate)
        rospy.loginfo('local_avoidance (%s) ready: trigger %.1f m, corridor +-%.2f m, '
                      'skip_blocked_waypoints=%s', self.method, self.trigger, self.half_w + self.margin,
                      self.skip_blocked)
        while not rospy.is_shutdown():
            try:
                self.step()
            except Exception as e:  # keep the node alive; log the cause
                rospy.logerr_throttle(5, 'local_avoidance step error: %s' % e)
            r.sleep()


if __name__ == '__main__':
    LocalAvoidance().run()
