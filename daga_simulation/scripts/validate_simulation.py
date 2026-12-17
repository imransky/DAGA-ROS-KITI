#!/usr/bin/env python3
"""
validate_simulation.py - event logger + acceptance checks for the DAGA
Gazebo/SITL run. It only OBSERVES (never commands the rover).

Timestamped events (wall clock, like daga_mission_manager.py):
  initial route received, mission uploaded, AUTO started, obstacle spawned,
  obstacle detected (front_min < 1.5 m in +/-35 deg), stuck timer started
  (blocked AND speed < 0.05 m/s), reroute request published, MATLAB
  PLANNING status, rerouted route received, replacement mission uploaded,
  AUTO resumed, goal reached.

Also writes a trajectory (Gazebo ground truth XY, ground-truth GPS via the
DAGA calibration, MAVROS GPS, grid row/col, speed, heading, mode, front_min)
and the GPS residual between Gazebo ground truth and SITL/MAVROS GPS.

Output dir: ~output_dir (default ~/.ros/daga_sim/run_<stamp>)
  events.csv, trajectory.csv, report.json, report.md
"""
import csv
import json
import math
import os
import time

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State, WaypointList
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, String

from daga_simulation import daga_geo as geo


class Validator:
    def __init__(self):
        rospy.init_node('validate_simulation')
        self.map_id = int(rospy.get_param('~map_id', 1))
        self.timeout = float(rospy.get_param('~timeout', 900.0))
        self.goal_tol = float(rospy.get_param('~goal_tolerance_m', 1.0))
        self.obstacle_distance = float(rospy.get_param('~obstacle_distance', 1.5))
        self.front_sector = math.radians(float(rospy.get_param('~front_sector_deg', 35.0)))
        self.stuck_speed = float(rospy.get_param('~stuck_speed', 0.05))
        self.expect_reroute = bool(rospy.get_param('~expect_reroute', True))
        self.center_offset = float(rospy.get_param('/daga_mission_manager/obstacle_center_offset_m', 0.0))
        self.rover = rospy.get_param('~rover_model', 'kiti_rover_sim')
        stamp = time.strftime('%Y%m%d_%H%M%S')
        root = os.path.expanduser(rospy.get_param('~log_root', '~/.ros/daga_sim'))
        self.out = os.path.expanduser(rospy.get_param(
            '~output_dir', os.path.join(root, 'run_%s' % stamp)))
        os.makedirs(self.out, exist_ok=True)
        self.cfg = geo.map_config(self.map_id)
        self.cal = geo.compute_calibration(self.cfg)

        self.t0 = time.time()
        self.events = []
        self.flags = {}
        self.fix = None
        self.speed = 0.0
        self.hdg = None
        self.state = None
        self.front_min = float('inf')
        self.gt = None
        self.goal = None
        self.initial = None
        self.requests = []
        self.reroutes = []
        self.obstacle = None
        self.stuck_since = None
        self.blocked_since = None
        self.wps_after = []
        self.traj = []
        self.residuals = []
        self.prev_mode = None
        self.min_goal_dist = float('inf')
        self.min_obs_clear = float('inf')
        self.min_obs_clear_all = float('inf')
        self.collided_after_reroute = False
        self.rr_xy = None

        S = rospy.Subscriber
        S('/daga/initial/route', Float64MultiArray, self.initial_cb)
        S('/daga/initial/status', String, lambda m: self.status_cb('initial_status', m))
        S('/daga/reroute/request', Float64MultiArray, self.request_cb)
        S('/daga/reroute/route', Float64MultiArray, self.route_cb)
        S('/daga/reroute/matlab_status', String, lambda m: self.status_cb('matlab_status', m))
        S('/daga/reroute/jetson_status', String, lambda m: self.status_cb('jetson_status', m))
        S('/daga_sim/obstacle', String, self.obstacle_cb)
        S('/daga_sim/events', String, lambda m: self.event('sim_helper', m.data))
        S('/mavros/state', State, self.state_cb)
        S('/mavros/global_position/global', NavSatFix, self.fix_cb)
        S('/mavros/local_position/velocity_local', TwistStamped, self.vel_cb)
        S('/mavros/global_position/compass_hdg', Float64, self.hdg_cb)
        S('/mavros/mission/waypoints', WaypointList, self.wp_cb)
        S('/scan', LaserScan, self.scan_cb, queue_size=1)
        S('/gazebo/model_states', ModelStates, self.ms_cb, queue_size=1)

    # ------------------------------------------------------------------
    def event(self, name, detail=''):
        t = time.time()
        self.events.append((t, t - self.t0, name, detail))
        rospy.loginfo('[EVENT +%7.2fs] %s %s', t - self.t0, name, detail)

    def once(self, key, name, detail=''):
        if key not in self.flags:
            self.flags[key] = time.time()
            self.event(name, detail)

    # ------------------------------------------------------------------
    def initial_cb(self, m):
        d = list(m.data)
        n = int(round(d[1]))
        self.initial = dict(mission_id=int(round(d[0])), n=n,
                            coords=[(d[2 + 2 * i], d[3 + 2 * i]) for i in range(n)])
        self.goal = self.initial['coords'][-1]
        self.event('initial_route_received', 'id=%d N=%d goal=(%.10f,%.10f)' %
                   (self.initial['mission_id'], n, self.goal[0], self.goal[1]))

    def status_cb(self, which, m):
        s = m.data
        self.event(which, s)
        if s.startswith('INITIAL_UPLOADED_'):
            self.once('uploaded', 'initial_mission_uploaded', s)
        if s.startswith('FAILED_'):
            self.once('matlab_failed', 'matlab_reroute_failed', s)
        if s.startswith('PLANNING_'):
            self.once('planning_%s' % s, 'matlab_planning', s)
        if s.startswith('REROUTE_RECEIVED_'):
            self.once('rr_received_%s' % s, 'rerouted_route_received_by_manager', s)
        if s.startswith('REROUTE_ACTIVE_'):
            self.once('rr_active_%s' % s, 'replacement_mission_uploaded', s)

    def request_cb(self, m):
        d = list(m.data)
        rec = dict(t=time.time(), data=d, n_values=len(d))
        if self.gt:
            rec['gt_xy'] = [self.gt[0], self.gt[1]]
            rec['gt_gps'] = list(geo.gazebo_to_gps(self.gt[0], self.gt[1], self.cfg))
        self.requests.append(rec)
        self.event('reroute_request_published', '%d values: %s' % (len(d), ['%.10f' % v for v in d]))

    def route_cb(self, m):
        d = list(m.data)
        n = int(round(d[1]))
        self.reroutes.append(dict(t=time.time(), id=int(round(d[0])), n=n,
                                  coords=[(d[2 + 2 * i], d[3 + 2 * i]) for i in range(n)]))
        self.event('rerouted_route_published', 'id=%d N=%d last=(%.10f,%.10f)' %
                   (int(round(d[0])), n, d[-2], d[-1]))

    def obstacle_cb(self, m):
        self.obstacle = json.loads(m.data)
        self.event('obstacle_spawned', m.data)

    def state_cb(self, m):
        if self.prev_mode is not None and (m.mode != self.prev_mode):
            self.event('mode_change', '%s -> %s armed=%s' % (self.prev_mode, m.mode, m.armed))
            if m.mode == 'AUTO':
                if self.reroutes and 'auto_resumed' not in self.flags:
                    self.once('auto_resumed', 'auto_resumed_after_reroute')
                else:
                    self.once('auto_started', 'auto_started')
        self.prev_mode = m.mode
        self.state = m

    def fix_cb(self, m):
        if math.isfinite(m.latitude) and abs(m.latitude) > 1e-6:
            self.fix = m

    def vel_cb(self, m):
        self.speed = math.hypot(m.twist.linear.x, m.twist.linear.y)

    def hdg_cb(self, m):
        self.hdg = m.data

    def wp_cb(self, m):
        self.wps_after.append((time.time(), len(m.waypoints), m.current_seq))

    def scan_cb(self, msg):
        best, best_ang = float('inf'), 0.0
        for i, rng in enumerate(msg.ranges):
            if not math.isfinite(rng) or rng < msg.range_min or rng > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) <= self.front_sector and rng < best:
                best, best_ang = rng, ang
        self.front_min = best
        self.front_ang = best_ang

    def ms_cb(self, m):
        if self.rover in m.name:
            p = m.pose[m.name.index(self.rover)]
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.gt = (p.position.x, p.position.y, yaw)

    # ------------------------------------------------------------------
    def tick(self):
        now = time.time()
        blocked = self.front_min < self.obstacle_distance
        stopped = self.speed < self.stuck_speed
        moving_mission = self.state is not None and self.state.armed
        if blocked and moving_mission:
            if self.blocked_since is None:
                self.blocked_since = now
                self.event('obstacle_detected', 'front_min=%.3f m at %.1f deg' %
                           (self.front_min, math.degrees(getattr(self, 'front_ang', 0.0))))
        elif not blocked:
            self.blocked_since = None
        if blocked and stopped and moving_mission:
            if self.stuck_since is None:
                self.stuck_since = now
                self.event('stuck_timer_started', 'front_min=%.3f speed=%.3f' %
                           (self.front_min, self.speed))
        else:
            if self.stuck_since is not None and not self.requests:
                self.event('stuck_timer_reset', 'front_min=%.3f speed=%.3f' %
                           (self.front_min, self.speed))
            self.stuck_since = None

        if self.gt and self.fix:
            glat, glon = geo.gazebo_to_gps(self.gt[0], self.gt[1], self.cfg)
            res = geo.gps_distance(glat, glon, self.fix.latitude, self.fix.longitude)
            rf, cf = geo.gps_to_grid(glat, glon, self.cfg, self.cal)
            self.traj.append([now - self.t0, self.gt[0], self.gt[1], math.degrees(self.gt[2]),
                              glat, glon, self.fix.latitude, self.fix.longitude, res, rf, cf,
                              self.speed, self.hdg if self.hdg is not None else float('nan'),
                              self.state.mode if self.state else '',
                              int(self.state.armed) if self.state else 0,
                              self.front_min])
            self.residuals.append(res)
            if self.goal:
                gd = geo.gps_distance(glat, glon, self.goal[0], self.goal[1])
                self.min_goal_dist = min(self.min_goal_dist, gd)
                if gd <= self.goal_tol and ('auto_started' in self.flags):
                    self.once('goal', 'goal_reached', 'dist=%.3f m (ground truth)' % gd)
            if self.obstacle:
                # rover centre to obstacle box (square) clearance
                dx = self.gt[0] - self.obstacle['x']
                dy = self.gt[1] - self.obstacle['y']
                c, s = math.cos(-self.obstacle['yaw']), math.sin(-self.obstacle['yaw'])
                lx, ly = abs(c * dx - s * dy), abs(s * dx + c * dy)
                h = self.obstacle['size_m'] / 2
                hw = self.obstacle.get('width_m', self.obstacle['size_m']) / 2
                clear = math.hypot(max(lx - h, 0), max(ly - hw, 0))
                self.min_obs_clear_all = min(self.min_obs_clear_all, clear)
                if self.goal and 'passed_obstacle' not in self.flags and \
                        not any(k.startswith('rr_active') for k in self.flags):
                    ogd0 = geo.gps_distance(self.obstacle['lat'], self.obstacle['lon'],
                                            self.goal[0], self.goal[1])
                    if gd < ogd0 - 1.0:
                        self.once('passed_obstacle', 'rover_passed_obstacle',
                                  'without reroute: rover %.2f m from goal, obstacle %.2f m' % (gd, ogd0))
                if any(k.startswith('rr_active') for k in self.flags):
                    if self.rr_xy is None:
                        self.rr_xy = (self.gt[0], self.gt[1])
                    if math.hypot(self.gt[0] - self.rr_xy[0], self.gt[1] - self.rr_xy[1]) > 0.5:
                        self.min_obs_clear = min(self.min_obs_clear, clear)
                    if self.goal:
                        ogd = geo.gps_distance(self.obstacle['lat'], self.obstacle['lon'],
                                               self.goal[0], self.goal[1])
                        if gd < ogd - 1.0:
                            self.once('passed_obstacle', 'rover_passed_obstacle',
                                      'rover %.2f m from goal, obstacle %.2f m' % (gd, ogd))

    def done(self):
        if 'matlab_failed' in self.flags and time.time() - self.flags['matlab_failed'] > 15:
            return True
        if 'goal' in self.flags:
            if self.state and self.state.mode == 'HOLD':
                return True
            if time.time() - self.flags['goal'] > 15:
                return True
        return False

    # ------------------------------------------------------------------
    def checks(self):
        F = self.flags
        C = []

        def add(name, ok, info=''):
            C.append(dict(test=name, result='PASS' if ok else 'FAIL', info=info))

        add('T2 initial route received + uploaded via MAVROS', 'uploaded' in F,
            'initial N=%s' % (self.initial['n'] if self.initial else '-'))
        add('T3 rover moved in AUTO (physical motion)', 'auto_started' in F and len(self.traj) > 0 and
            max((math.hypot(t[1] - self.traj[0][1], t[2] - self.traj[0][2]) for t in self.traj),
                default=0) > 2.0)
        if self.expect_reroute:
            ev = [e[2] for e in self.events]
            add('T4 obstacle seen on /scan in front sector (<1.5 m)', 'obstacle_detected' in ev)
            n8 = [r for r in self.requests if r['n_values'] == 8]
            add('T5 exactly one reroute request', len(self.requests) == 1,
                '%d request(s)' % len(self.requests))
            stuck = [e for e in self.events if e[2] == 'stuck_timer_started']
            if self.requests and stuck:
                dt = self.requests[0]['t'] - max(e[0] for e in stuck if e[0] <= self.requests[0]['t'])
                add('T5 request after >=5 s blocked+stopped', dt >= 4.8, 'dt=%.2f s' % dt)
            if n8:
                r = n8[0]
                d = r['data']
                same_goal = self.goal is not None and abs(d[3] - self.goal[0]) < 1e-9 and \
                    abs(d[4] - self.goal[1]) < 1e-9
                cur_err = geo.gps_distance(d[1], d[2], r['gt_gps'][0], r['gt_gps'][1]) if 'gt_gps' in r else float('nan')
                obs_err = float('nan')
                if self.obstacle:
                    obs_err = geo.gps_distance(d[5], d[6], self.obstacle['lat'], self.obstacle['lon'])
                add('T6 8-value request: same selected goal', same_goal)
                add('T6 8-value request: current GPS vs ground truth', cur_err < 1.0, '%.3f m' % cur_err)
                add('T6 8-value request: obstacle GPS vs obstacle centre', obs_err < 1.2,
                    '%.3f m (estimate = LiDAR hit + obstacle_center_offset_m=%.2f; box half-size %.2f m)' %
                    (obs_err, self.center_offset, self.obstacle['size_m'] / 2 if self.obstacle else 0))
                add('T6 8-value request: radius', abs(d[7] - 1.0) < 1e-9, '%.2f m' % d[7])
            else:
                add('T6 8-value request', False, 'no 8-value request')
            add('T7 reroute planner returned a route (no FAILED_ status)', 'matlab_failed' not in F)
            add('T8 replacement mission uploaded (REROUTE_ACTIVE)', any(k.startswith('rr_active') for k in F))
            add('T8 AUTO resumed after reroute', 'auto_resumed' in F)
            if self.reroutes and self.goal:
                last = self.reroutes[-1]['coords'][-1]
                add('T9 reroute ends at SAME selected goal',
                    geo.gps_distance(last[0], last[1], self.goal[0], self.goal[1]) < 0.01)
            # rover footprint: half-length 0.30 m, half-width 0.28 m (wheels)
            add('T9 rover bypassed obstacle (passed it toward the goal)', 'passed_obstacle' in F)
            C.append(dict(test='INFO min rover-centre clearance to obstacle box after reroute',
                          result='INFO', info='%.2f m (rover footprint corner radius 0.41 m; '
                          'the rover pivots in place at the obstacle)' % self.min_obs_clear))
        if self.obstacle:
            C.append(dict(test='INFO min rover-centre clearance to obstacle box (whole run)',
                          result='INFO', info='%.2f m; reroute requests: %d' %
                          (self.min_obs_clear_all, len(self.requests))))
        if not self.expect_reroute and self.obstacle:
            add('L1 obstacle avoided locally (passed it, no reroute request)',
                'passed_obstacle' in F and len(self.requests) == 0,
                '%d request(s)' % len(self.requests))
        add('T9 goal reached (ground truth)', 'goal' in F, 'min dist %.3f m' % self.min_goal_dist)
        if self.residuals:
            rs = sorted(self.residuals)
            add('Coordinate residual Gazebo GT vs MAVROS GPS (median < 0.5 m)',
                rs[len(rs) // 2] < 0.5, 'median %.3f m, p95 %.3f m, max %.3f m' %
                (rs[len(rs) // 2], rs[int(0.95 * (len(rs) - 1))], rs[-1]))
        return C

    def write(self):
        with open(os.path.join(self.out, 'events.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['wall_time', 't_rel_s', 'event', 'detail'])
            for e in self.events:
                w.writerow(['%.3f' % e[0], '%.3f' % e[1], e[2], e[3]])
        with open(os.path.join(self.out, 'trajectory.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_rel_s', 'gz_x_north_m', 'gz_y_west_m', 'gz_yaw_deg', 'gt_lat', 'gt_lon',
                        'mavros_lat', 'mavros_lon', 'gps_residual_m', 'grid_row', 'grid_col',
                        'speed_mps', 'compass_hdg_deg', 'mode', 'armed', 'front_min_m'])
            for t in self.traj:
                w.writerow(t)
        C = self.checks()
        rep = dict(map_id=self.map_id, output_dir=self.out, checks=C,
                   events=[dict(t_rel_s=round(e[1], 3), event=e[2], detail=e[3]) for e in self.events],
                   initial=self.initial, requests=self.requests, reroutes=self.reroutes,
                   obstacle=self.obstacle, min_goal_dist=self.min_goal_dist)
        with open(os.path.join(self.out, 'report.json'), 'w') as f:
            json.dump(rep, f, indent=1, default=str)
        with open(os.path.join(self.out, 'report.md'), 'w') as f:
            f.write('# DAGA simulation validation run\n\nOutput: `%s`\n\n' % self.out)
            f.write('| Test | Result | Info |\n|---|---|---|\n')
            for c in C:
                f.write('| %s | %s | %s |\n' % (c['test'], c['result'], c['info']))
            f.write('\n## Event timeline\n\n| t (s) | event | detail |\n|---|---|---|\n')
            for e in self.events:
                f.write('| %.2f | %s | %s |\n' % (e[1], e[2], str(e[3]).replace('|', '/')))
        self.plot()
        for c in C:
            rospy.loginfo('%-60s %s %s', c['test'], c['result'], c['info'])
        return all(c['result'] in ('PASS', 'INFO') for c in C)

    def plot(self):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            import numpy as np
        except Exception:
            return
        G = np.array(geo.load_binary_map(self.cfg))
        fig, axs = plt.subplots(1, 2, figsize=(14, 7))
        ax = axs[0]
        ax.imshow(1 - G, cmap='gray', origin='upper', extent=(0.5, 50.5, 50.5, 0.5))
        if self.traj:
            T = np.array([[t[9], t[10]] for t in self.traj])
            ax.plot(T[:, 1], T[:, 0], 'g-', lw=2, label='rover (Gazebo ground truth)')

        def rc_of(coords):
            return np.array([geo.gps_to_grid(a, b, self.cfg, self.cal) for a, b in coords])
        if self.initial:
            P = rc_of(self.initial['coords'])
            ax.plot(P[:, 1], P[:, 0], 'b--o', ms=4, label='initial mission')
        for rr in self.reroutes:
            P = rc_of(rr['coords'])
            ax.plot(P[:, 1], P[:, 0], 'r-o', ms=4, label='reroute %d' % rr['id'])
        if self.obstacle:
            orc = self.obstacle['grid_rc_float']
            ax.plot(orc[1], orc[0], 'ms', ms=10, label='Gazebo obstacle')
        for r in self.requests:
            if r['n_values'] >= 8:
                orc = geo.gps_to_grid(r['data'][5], r['data'][6], self.cfg, self.cal)
                ax.plot(orc[1], orc[0], 'kx', ms=12, mew=2, label='obstacle in request')
        ax.set_xlabel('Column')
        ax.set_ylabel('Row')
        ax.set_title('DAGA grid frame (map %d)' % self.map_id)
        ax.legend(fontsize=8)
        ax = axs[1]
        if self.traj:
            T = np.array([[t[1], t[2]] for t in self.traj])
            ax.plot(-T[:, 1], T[:, 0], 'g-', lw=2, label='rover track')
        ax.set_aspect('equal')
        ax.grid(True)
        ax.set_xlabel('East (m) = -Gazebo Y')
        ax.set_ylabel('North (m) = Gazebo X')
        ax.set_title('Local metric frame (origin = SITL home = ref cell)')
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(self.out, 'trajectory.png'), dpi=130)
        plt.close(fig)

    def run(self):
        r = rospy.Rate(10)
        rospy.loginfo('validate_simulation writing to %s', self.out)
        while not rospy.is_shutdown() and time.time() - self.t0 < self.timeout:
            self.tick()
            if self.done():
                break
            r.sleep()
        if time.time() - self.t0 >= self.timeout:
            self.event('timeout', '%.0f s' % self.timeout)
        ok = self.write()
        rospy.logwarn('VALIDATION %s -> %s', 'PASS' if ok else 'FAIL', self.out)
        rospy.signal_shutdown('done')


if __name__ == '__main__':
    Validator().run()
