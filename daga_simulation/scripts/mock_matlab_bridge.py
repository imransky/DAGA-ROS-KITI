#!/usr/bin/env python3
"""
mock_matlab_bridge.py - UBUNTU-ONLY MOCK of the MATLAB side, ROS-message level.

    *** NOT DAGA. Validates ROS / MAVROS / SITL / Gazebo plumbing only. ***
    Disable this node (mock_matlab:=false) whenever real Windows MATLAB is
    connected. Results produced with it must not be reported as DAGA results.

It reproduces, with the EXACT v2.2 message contracts, what
DAGA_initial_mission_ros.m and daga_ros_reroute_server_integrated.m do on
the ROS network:

  initial : /daga/initial/route  [mission_id, N, lat1, lon1, ..., latN, lonN]
            (waits for JETSON_INITIAL_MISSION_READY first, then for the
             INITIAL_UPLOADED_<id> acknowledgement, like MATLAB)
  reroute : /daga/reroute/request (5 or 8 values) ->
            /daga/reroute/matlab_status MATLAB_DAGA_READY / PLANNING_<id> /
                                        ROUTE_READY_<id>_N_<n> / FAILED_<id>
            /daga/reroute/route  [request_id, N, lat1, lon1, ..., latN, lonN]

Reroute logic mirrors requestCB in daga_ros_reroute_server_integrated.m:
  current GPS -> grid (round, clamp, snap-to-free 3 cells on static map)
  goal        = the goal selected for the initial mission (never cfg.goalGridRC)
  8 values    -> daga_mark_dynamic_obstacle(radius = max(r, 0.25))
  5 values    -> manual test obstacle only if ~manual_test_obstacle
  planner     -> mock A* + DAGA-style thinning  (stand-in, NOT DAGA)

Goal-only missions (~start_from_rover_gps, like the updated DAGA_initial_mission_ros):
  START = rover GPS -> grid (round, clamp, snap to free), GOAL = next entry of
  ~mock_goals. Goal within ~goal_tolerance_m (or same cell) -> no route, publish
  /daga/initial/goal_check "ALREADY_AT_GOAL_<id>_DIST_<d>". The next goal is sent
  a few seconds after /daga_sim/goal_status reports GOAL_REACHED / ALREADY_AT_GOAL.

Initial route source (in priority order):
  ~initial_csv : a MATLAB-generated MapX_DAGA_initial_route_ROS.csv
                 (uses its Latitude_deg/Longitude_deg and GridRow/GridColumn)
  otherwise    : mock planner from ~start_rc to ~goal_rc
"""
import csv
import json
import math
import os
import time

import rospy
from std_msgs.msg import Float64MultiArray, String

from daga_simulation import daga_geo as geo
from daga_simulation import mock_planner


class MockMatlab:
    def __init__(self):
        rospy.init_node('mock_matlab_bridge')
        self.map_id = int(rospy.get_param('~map_id', 1))
        self.mission_id = int(rospy.get_param('~mission_id', 1))
        # 0 0 (the launch default) = the map's calibration cells refGridRC / goalGridRC, see below
        self.start_rc = tuple(int(v) for v in rospy.get_param('~start_rc', [0, 0]))
        self.goal_rc = tuple(int(v) for v in rospy.get_param('~goal_rc', [0, 0]))
        self.initial_csv = rospy.get_param('~initial_csv', '')
        self.publish_initial = bool(rospy.get_param('~publish_initial', True))
        self.wait_fcu = bool(rospy.get_param('~wait_for_fcu', True))
        self.start_from_rover = bool(rospy.get_param('~start_from_rover_gps', False))
        self.goals = [tuple(int(v) for v in g) for g in rospy.get_param('~mock_goals', [])] or [self.goal_rc]
        self.goal_tol = float(rospy.get_param('~goal_tolerance_m', 1.0))
        self.next_delay = float(rospy.get_param('~next_goal_delay_s', 5.0))
        self.gs = []
        self.manual_test_obstacle = bool(rospy.get_param('~manual_test_obstacle', False))
        self.manual_radius = float(rospy.get_param('~manual_test_obstacle_radius_m', 1.5))
        self.out_dir = os.path.expanduser(rospy.get_param(
            '~output_dir', '~/.ros/daga_sim/mock_matlab'))
        os.makedirs(self.out_dir, exist_ok=True)

        self.cfg = geo.map_config(self.map_id)
        self.cal = geo.compute_calibration(self.cfg)
        self.G = geo.load_binary_map(self.cfg)
        if min(self.start_rc) <= 0:
            self.start_rc = tuple(int(v) for v in self.cfg['refGridRC'])
        if min(self.goal_rc) <= 0:
            self.goal_rc = tuple(int(v) for v in self.cfg['goalGridRC'])
        self.goals = [self.goal_rc if min(g) <= 0 else g for g in self.goals]

        self.route_pub = rospy.Publisher('/daga/initial/route', Float64MultiArray, queue_size=1)
        self.rr_pub = rospy.Publisher('/daga/reroute/route', Float64MultiArray, queue_size=1)
        self.st_pub = rospy.Publisher('/daga/reroute/matlab_status', String, queue_size=10)
        self.jetson_initial = []
        rospy.Subscriber('/daga/initial/status', String, self.initial_status_cb)
        rospy.Subscriber('/daga/reroute/request', Float64MultiArray, self.request_cb, queue_size=5)
        self.check_pub = rospy.Publisher('/daga/initial/goal_check', String, queue_size=5, latch=True)
        rospy.Subscriber('/daga_sim/goal_status', String, lambda m: self.gs.append(m.data))

        self.initial_path_rc = None
        self.initial_gps = None
        rospy.logwarn('MOCK MATLAB BRIDGE (Ubuntu-only plumbing test, NOT DAGA). map=%d', self.map_id)

    # ------------------------------------------------------------------
    def initial_status_cb(self, m):
        self.jetson_initial.append(m.data)
        rospy.loginfo('Jetson status: %s', m.data)

    def status(self, text):
        self.st_pub.publish(String(data=text))

    # ------------------------------------------------------------------
    def build_initial(self):
        if self.initial_csv:
            path = os.path.expanduser(self.initial_csv)
            with open(path) as f:
                rows = list(csv.DictReader(f))
            rc = [(int(round(float(r['GridRow']))), int(round(float(r['GridColumn'])))) for r in rows]
            gps = [(float(r['Latitude_deg']), float(r['Longitude_deg'])) for r in rows]
            src = 'MATLAB CSV %s' % path
            self.start_rc, self.goal_rc = rc[0], rc[-1]
        else:
            rc = mock_planner.plan(self.G, self.start_rc, self.goal_rc)
            gps = [(p[0], p[1]) for p in geo.grid_to_gps(rc, self.cfg, self.cal)]
            src = 'mock A* planner (NOT DAGA)'
        self.initial_path_rc, self.initial_gps = rc, gps
        sel = geo.grid_to_gps([self.goal_rc], self.cfg, self.cal)[0]
        self.selected_goal_gps = (sel[0], sel[1])
        rec = dict(source=src, map_id=self.map_id, mission_id=self.mission_id,
                   initialStartRC=list(self.start_rc), initialGoalRC=list(self.goal_rc),
                   initialPathRC=[list(p) for p in rc], initialLatLon=[list(g) for g in gps])
        with open(os.path.join(self.out_dir, 'Map%d_MOCK_initial_path.json' % self.map_id), 'w') as f:
            json.dump(rec, f, indent=1)
        rospy.loginfo('Initial route (%s): %d waypoints %s', src, len(rc), rc)

    def send_initial(self):
        self.wait_ready()
        self.publish_route()

    def wait_ready(self):
        rospy.loginfo('Waiting for JETSON_INITIAL_MISSION_READY on /daga/initial/status ...')
        while not rospy.is_shutdown() and 'JETSON_INITIAL_MISSION_READY' not in self.jetson_initial:
            rospy.sleep(0.5)
        # Harness-only readiness gate (the human operator does this check before
        # running DAGA_initial_mission_ros in MATLAB): FCU connected + valid GPS.
        if self.wait_fcu:
            from mavros_msgs.msg import State
            from sensor_msgs.msg import NavSatFix
            rospy.loginfo('Waiting for MAVROS FCU connection and a valid GPS fix ...')
            while not rospy.is_shutdown():
                try:
                    st = rospy.wait_for_message('/mavros/state', State, timeout=5)
                    fx = rospy.wait_for_message('/mavros/global_position/global', NavSatFix, timeout=5)
                    if st.connected and abs(fx.latitude) > 1e-6:
                        break
                except rospy.ROSException:
                    pass
            rospy.sleep(float(rospy.get_param('~settle_s', 10.0)))

    def publish_route(self):
        # give the mission manager's subscriber time to connect to us
        t0 = time.time()
        while self.route_pub.get_num_connections() == 0 and time.time() - t0 < 10:
            rospy.sleep(0.2)
        rospy.sleep(1.0)
        payload = [float(self.mission_id), float(len(self.initial_gps))]
        for lat, lon in self.initial_gps:
            payload += [lat, lon]
        self.route_pub.publish(Float64MultiArray(data=payload))
        rospy.loginfo('Published /daga/initial/route mission %d N=%d goal=(%.10f, %.10f)',
                      self.mission_id, len(self.initial_gps), *self.initial_gps[-1])
        tag = 'INITIAL_UPLOADED_%d' % self.mission_id
        t0 = time.time()
        while not rospy.is_shutdown() and time.time() - t0 < 30:
            if any(s.startswith(tag) for s in self.jetson_initial):
                rospy.loginfo('SUCCESS: initial mission acknowledged (%s).', tag)
                return
            if any(s.startswith('INITIAL_UPLOAD_FAILED_%d' % self.mission_id) for s in self.jetson_initial):
                rospy.logerr('Jetson reported initial mission upload failure.')
                return
            rospy.sleep(0.2)
        rospy.logwarn('No INITIAL_UPLOADED acknowledgement within 30 s.')

    # ------------------------------------------------------------------
    def request_cb(self, msg):
        d = list(msg.data)
        if len(d) < 5:
            rospy.logwarn('Invalid reroute request: at least 5 values are required.')
            return
        if self.initial_path_rc is None:
            rospy.logerr('No initial path known to the mock; ignoring request.')
            return
        rid = int(round(d[0]))
        cur_lat, cur_lon, req_glat, req_glon = d[1], d[2], d[3], d[4]
        n = self.cfg['gridSize']
        rf, cf = geo.gps_to_grid(cur_lat, cur_lon, self.cfg, self.cal)
        start = (min(max(geo.mround(rf), 1), n), min(max(geo.mround(cf), 1), n))
        start = geo.snap_to_nearest_free(start, self.G, self.cfg['snapSearchRadiusCells'])
        goal = self.goal_rc
        mismatch = geo.gps_distance(self.selected_goal_gps[0], self.selected_goal_gps[1], req_glat, req_glon)
        if mismatch > 1.0:
            rospy.logwarn('Requested goal differs from the selected mission goal by %.2f m; '
                          'the selected mission goal is used.', mismatch)
        Gplan, obs_rc, obs = self.G, None, None
        source = 'none'
        if len(d) >= 8 and all(math.isfinite(v) for v in d[5:8]):
            obs = (d[5], d[6], max(d[7], 0.25))
            source = 'ROS request'
        elif self.manual_test_obstacle:
            trc = geo.MANUAL_TEST_OBSTACLE_RC[self.map_id]
            tg = geo.grid_to_gps([trc], self.cfg, self.cal)[0]
            obs = (tg[0], tg[1], max(self.manual_radius, 0.25))
            source = 'manual test grid'
        else:
            rospy.logwarn('No dynamic obstacle supplied; replanning on the static map only.')
        if obs is not None:
            Gplan, obs_rc = geo.mark_dynamic_obstacle(self.G, obs[0], obs[1], obs[2],
                                                      self.cfg, self.cal, start, goal)
        rospy.logwarn('REROUTE REQUEST %d (%d values) current=(%.10f,%.10f) grid=%s goal=%s '
                      'obstacle(%s)=%s rc=%s', rid, len(d), cur_lat, cur_lon, start, goal,
                      source, obs, obs_rc)
        self.status('PLANNING_%d' % rid)
        t0 = time.time()
        try:
            path = mock_planner.plan(Gplan, start, goal)
        except Exception as e:  # noqa
            rospy.logerr('mock planner failed for request %d: %s', rid, e)
            self.status('FAILED_%d' % rid)
            return
        dt = time.time() - t0
        gps = geo.grid_to_gps(path, self.cfg, self.cal)
        payload = [float(rid), float(len(gps))]
        for g in gps:
            payload += [g[0], g[1]]
        rec = dict(planner='mock A* (NOT DAGA)', request=d, request_values=len(d),
                   currentRC=list(start), goalRC=list(goal), obstacle_source=source,
                   obstacle=obs, obstacleRC=obs_rc, reroutePathRC=[list(p) for p in path],
                   rerouteLatLon=[[g[0], g[1]] for g in gps], planning_time_s=dt,
                   initialPathRC=[list(p) for p in self.initial_path_rc])
        with open(os.path.join(self.out_dir, 'Map%d_MOCK_Reroute_Request_%04d.json'
                               % (self.map_id, rid)), 'w') as f:
            json.dump(rec, f, indent=1)
        self.plot(rec, Gplan, rid)
        self.rr_pub.publish(Float64MultiArray(data=payload))
        self.status('ROUTE_READY_%d_N_%d' % (rid, len(gps)))
        rospy.logwarn('Published /daga/reroute/route id=%d N=%d path=%s', rid, len(gps), path)

    def plot(self, rec, Gplan, rid):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            import numpy as np
        except Exception:
            return
        G = np.array(self.G)
        Gp = np.array(Gplan)
        fig, ax = plt.subplots(figsize=(7, 7))
        ax.imshow(1 - G, cmap='gray', origin='upper', extent=(0.5, 50.5, 50.5, 0.5))
        dyn = np.argwhere((Gp == 1) & (G == 0))
        if len(dyn):
            ax.scatter(dyn[:, 1] + 1, dyn[:, 0] + 1, c='m', marker='s', s=40, label='temp. obstacle')
        ip = np.array(rec['initialPathRC'])
        rp = np.array(rec['reroutePathRC'])
        ax.plot(ip[:, 1], ip[:, 0], 'b--o', ms=3, label='initial route')
        ax.plot(rp[:, 1], rp[:, 0], 'r-o', ms=4, label='reroute (MOCK planner)')
        ax.plot(rec['currentRC'][1], rec['currentRC'][0], 'co', ms=10, label='current')
        ax.plot(rec['goalRC'][1], rec['goalRC'][0], 'ys', ms=10, mec='k', label='selected goal')
        ax.set_title('MOCK bridge (NOT DAGA) - map %d request %d' % (self.map_id, rid))
        ax.set_xlabel('Column')
        ax.set_ylabel('Row')
        ax.legend(loc='best', fontsize=8)
        fig.savefig(os.path.join(self.out_dir, 'Map%d_MOCK_Initial_vs_Reroute_%04d.png'
                                 % (self.map_id, rid)), dpi=150)
        plt.close(fig)

    def rover_rc(self):
        from sensor_msgs.msg import NavSatFix
        fx = rospy.wait_for_message('/mavros/global_position/global', NavSatFix)
        n = self.cfg['gridSize']
        rf, cf = geo.gps_to_grid(fx.latitude, fx.longitude, self.cfg, self.cal)
        rc = (min(max(geo.mround(rf), 1), n), min(max(geo.mround(cf), 1), n))
        return geo.snap_to_nearest_free(rc, self.G, self.cfg['snapSearchRadiusCells']), \
            (fx.latitude, fx.longitude)

    def goal_only_missions(self):
        """Goal-only mode: every mission starts at the rover's own GPS position."""
        self.wait_ready()
        base_id = self.mission_id
        for k, goal in enumerate(self.goals):
            if rospy.is_shutdown():
                return
            self.mission_id = base_id + k
            start, fix = self.rover_rc()
            g = geo.grid_to_gps([goal], self.cfg, self.cal)[0]
            d = geo.gps_distance(fix[0], fix[1], g[0], g[1])
            n_gs = len(self.gs)
            rospy.logwarn('MOCK goal-only mission %d: START = rover GPS -> grid %s, GOAL %s (%.2f m away)',
                          self.mission_id, start, goal, d)
            if d <= self.goal_tol or tuple(start) == tuple(goal):
                msg = 'ALREADY_AT_GOAL_%d_DIST_%.2f' % (self.mission_id, d)
                self.check_pub.publish(String(data=msg))
                rospy.logwarn('MOCK: %s (no route sent)', msg)
            else:
                self.start_rc, self.goal_rc = tuple(start), tuple(goal)
                self.build_initial()
                self.publish_route()
            if k + 1 == len(self.goals):
                break
            while not rospy.is_shutdown() and not any(
                    x.startswith(('GOAL_REACHED', 'ALREADY_AT_GOAL')) for x in self.gs[n_gs:]):
                rospy.sleep(0.5)
            rospy.sleep(self.next_delay)

    def run(self):
        if self.start_from_rover and self.publish_initial:
            rospy.sleep(1.0)
            self.status('MATLAB_DAGA_READY')
            self.goal_only_missions()
            rospy.spin()
            return
        self.build_initial()
        rospy.sleep(1.0)
        self.status('MATLAB_DAGA_READY')
        if self.publish_initial:
            self.send_initial()
        rospy.spin()


if __name__ == '__main__':
    MockMatlab().run()
