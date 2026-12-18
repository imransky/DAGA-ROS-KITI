#!/usr/bin/env python3
"""
mission_recorder.py - records every DAGA mission into its own folder (read-only node).

A mission starts with a new /daga/initial/route, or with an ALREADY_AT_GOAL on
/daga/initial/goal_check (goal-only mode, no route).  Folder:

  <~out_dir>/<YYYYmmdd_HHMMSS>_mission<id>/      (default <daga_jackal>/results/missions)

   PLANNED path  = what MATLAB/DAGA sends
     planned_path_initial.csv     wp, lat, lon              (/daga/initial/route)
     planned_path_reroute_<k>.csv wp, lat, lon              (k-th /daga/reroute/route)
     planned_path_all.csv         source, wp, lat, lon, received_time (all of them, in order)
   EXECUTED path = the path the rover really drove (its live GPS record)
     executed_path.csv            every /mavros/global_position/global fix at its native rate:
                                  ros_time, utc_time, lat, lon, alt, fix_status, h_acc_m,
                                  heading_deg, ground_speed_mps, mode, armed, current_wp,
                                  cross_track_m (distance to the planned path in effect),
                                  GPS quality from /mavros/gpsstatus/gps1/raw: fix_type
                                  (3=3D, 4=DGPS, 5=RTK float, 6=RTK fixed), satellites, hdop, vdop,
                                  gps_h_acc_m, gps_v_acc_m; v_acc_m from the fix covariance
     executed_waypoints.*         a minimal waypoint mission derived from executed_path
                                  (5-10 m apart, denser at corners): .csv, .waypoints (QGC WPL 110,
                                  Mission Planner), .gpx, .png  -> path_simplify.py
     executed_path.gpx            same track as GPX (+ planned path as <rte>)
   Pixhawk side
     uploaded_waypoints.csv       every waypoint really uploaded to the Pixhawk, in order:
                                  seq, source (initial|reroute_k), wp_index_in_that_mission,
                                  fcu_seq, lat, lon, uploaded_time, reached_time,
                                  status (reached|superseded|skipped|not_reached)
     pixhawk_mission_<k>.csv      raw FCU mission each time /mavros/mission/waypoints changes
   Other
     reroute_requests.csv         time + the 8-value request payloads
     events.csv                   time, source, text  (DAGA status topics, /jackal_sim/events incl.
                                  AVOID ..., goal status, mode/arm changes, FCU status text)
     mission.geojson              layers planned_initial, planned_reroute_<k>, executed_path,
                                  uploaded_waypoints, obstacles, start, goal
                                  (Google Earth via import, QGIS, geojson.io)
     summary.json                 planned vs executed length, cross-track deviation
                                  (max/mean/p95), duration, reroutes, goal error, ...

The mission is closed on GOAL_REACHED / ALREADY_AT_GOAL (/jackal_sim/goal_status or
/daga/initial/goal_check) or when the next mission starts.  The folder name carries a
timestamp, so repeated mission ids never overwrite each other.  The same route
re-published while its mission is still open (same id + same points) is logged as a
duplicate, not as a new mission.

Only subscribes; never sends anything to the vehicle.
"""
import csv
import datetime
import json
import math
import os
import threading

import rospy
from mavros_msgs.msg import GPSRAW, State, StatusText, WaypointList, WaypointReached
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, String

R_EARTH = 6378137.0


def dist_m(a, b):
    lat0 = math.radians(a[0])
    dn = math.radians(b[0] - a[0]) * R_EARTH
    de = math.radians(b[1] - a[1]) * R_EARTH * math.cos(lat0)
    return math.hypot(dn, de)


def enu(o, p):
    return (math.radians(p[1] - o[1]) * R_EARTH * math.cos(math.radians(o[0])),
            math.radians(p[0] - o[0]) * R_EARTH)


def cross_track(p, pts):
    """Shortest distance (m) from point p to polyline pts."""
    if not pts:
        return None
    if len(pts) == 1:
        return dist_m(p, pts[0])
    best = float('inf')
    for a, b in zip(pts[:-1], pts[1:]):
        ax, ay = enu(p, a)
        bx, by = enu(p, b)
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, -(ax * dx + ay * dy) / L2))
        best = min(best, math.hypot(ax + t * dx, ay + t * dy))
    return best


def path_len(pts):
    return sum(dist_m(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def route_from(data):
    """v2.2 layout: [mission_id, N, lat1, lon1, ..., latN, lonN]."""
    d = list(data)
    if len(d) < 2:
        return None, None
    rid, n = int(round(d[0])), int(round(d[1]))
    if n < 1 or len(d) < 2 + 2 * n:
        return None, None
    return rid, [(d[2 + 2 * i], d[3 + 2 * i]) for i in range(n)]


def iso(t):
    return datetime.datetime.fromtimestamp(t).isoformat(timespec='milliseconds')


def line(pts, props):
    return dict(type='Feature', properties=props,
                geometry=dict(type='LineString', coordinates=[[p[1], p[0]] for p in pts]))


def point(p, props):
    return dict(type='Feature', properties=props,
                geometry=dict(type='Point', coordinates=[p[1], p[0]]))


def circle(c, r, props, n=36):
    lat0 = math.radians(c[0])
    ring = []
    for i in range(n + 1):
        a = 2 * math.pi * i / n
        dlat = math.degrees(r * math.cos(a) / R_EARTH)
        dlon = math.degrees(r * math.sin(a) / (R_EARTH * math.cos(lat0)))
        ring.append([c[1] + dlon, c[0] + dlat])
    return dict(type='Feature', properties=props, geometry=dict(type='Polygon', coordinates=[ring]))


def make_executed_waypoints(mdir, p):
    """EXECUTED WAYPOINTS (5-10 m, denser at corners) from executed_path.csv, see path_simplify."""
    try:
        from daga_jackal import path_simplify
        st = path_simplify.make_for_mission(mdir, p['min_spacing'], p['max_spacing'], p['tol'],
                                            merge_tol=p['merge_tol'])
        if st:
            rospy.loginfo('[mission_recorder] executed waypoints: %s fixes -> %s waypoints (%s)',
                          st.get('good_fixes'), st.get('waypoints'), mdir)
    except Exception as e:
        rospy.logwarn('[mission_recorder] executed waypoints failed for %s: %s', mdir, e)


class Mission(object):
    def __init__(self, root, mid, kind, route, fix):
        self.t0 = rospy.get_time()
        self.wall0 = datetime.datetime.now()
        base = os.path.join(root, '%s_mission%s' % (self.wall0.strftime('%Y%m%d_%H%M%S'), mid))
        d, k = base, 1
        while os.path.exists(d):
            k += 1
            d = '%s_%d' % (base, k)
        os.makedirs(d)
        self.dir = d
        self.id, self.kind = mid, kind
        self.route = route or []
        self.start_fix = fix
        self.reroutes, self.requests, self.track = [], [], []
        self.pix_n, self.pix_last = 0, None
        self.obstacles = []          # sim truth from /jackal_sim/obstacle
        self.t_auto = None
        self.closed = False
        self.result, self.goal_status = None, ''
        self.goal_error = None
        self.ev_f = open(os.path.join(d, 'events.csv'), 'w', newline='')
        self.ev = csv.writer(self.ev_f)
        self.ev.writerow(['time', 'source', 'text'])
        self.tr_f = open(os.path.join(d, 'executed_path.csv'), 'w', newline='')
        self.tr = csv.writer(self.tr_f)
        self.tr.writerow(['ros_time', 'utc_time', 'lat', 'lon', 'alt', 'fix_status', 'h_acc_m',
                          'heading_deg', 'ground_speed_mps', 'mode', 'armed', 'current_wp',
                          'cross_track_m', 'fix_type', 'fix_type_name', 'satellites', 'hdop', 'vdop',
                          'gps_h_acc_m', 'gps_v_acc_m', 'v_acc_m'])
        self.xtrack = []             # cross-track distance of every fix to the planned path in effect
        self.planned_all = []        # (source, pts, time)
        self.n_track_unflushed = 0
        self.plan = []               # executed waypoints (dicts), in upload order
        self.upload_rows = {}        # fcu seq -> plan row of the CURRENT upload
        self.cur_seq = None
        self.rq_f = open(os.path.join(d, 'reroute_requests.csv'), 'w', newline='')
        self.rq = csv.writer(self.rq_f)
        self.rq.writerow(['time', 'id', 'cur_lat', 'cur_lon', 'goal_lat', 'goal_lon',
                          'obs_lat', 'obs_lon', 'radius_m'])
        if route:
            self.add_planned('initial', route)

    def planned_now(self):
        return self.reroutes[-1][1] if self.reroutes else self.route

    def add_planned(self, source, pts):
        self.planned_all.append((source, pts, rospy.get_time()))
        self.write_route('planned_path_%s.csv' % source, pts)
        with open(os.path.join(self.dir, 'planned_path_all.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['source', 'wp', 'lat', 'lon', 'received_time'])
            for src, ps, t in self.planned_all:
                for i, q in enumerate(ps, 1):
                    w.writerow([src, i, '%.9f' % q[0], '%.9f' % q[1], iso(t)])

    def write_route(self, name, pts):
        with open(os.path.join(self.dir, name), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['wp', 'lat', 'lon'])
            for i, p in enumerate(pts, 1):
                w.writerow([i, '%.9f' % p[0], '%.9f' % p[1]])

    def write_plan(self):
        with open(os.path.join(self.dir, 'uploaded_waypoints.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seq', 'source', 'wp_index_in_that_mission', 'fcu_seq', 'lat', 'lon',
                        'uploaded_time', 'reached_time', 'status'])
            for i, r in enumerate(self.plan, 1):
                w.writerow([i, r['source'], r['idx'], r['fcu_seq'], '%.9f' % r['lat'], '%.9f' % r['lon'],
                            iso(r['up']), iso(r['reached']) if r['reached'] else '', r['status']])

    def uploaded_pts(self):
        return [(r['lat'], r['lon']) for r in self.plan if r['status'] in ('reached', 'not_reached', 'pending')]

    def write_gpx(self):
        out = ['<?xml version="1.0" encoding="UTF-8"?>',
               '<gpx version="1.1" creator="daga_jackal mission_recorder" '
               'xmlns="http://www.topografix.com/GPX/1/1">',
               '<metadata><name>DAGA mission %s</name></metadata>' % self.id]
        for src, ps, _ in self.planned_all:
            out.append('<rte><name>planned %s (MATLAB/DAGA)</name>' % src)
            out += ['<rtept lat="%.9f" lon="%.9f"/>' % q for q in ps]
            out.append('</rte>')
        for k, r in enumerate([r for r in self.plan if r['status'] != 'superseded'], 1):
            out.append('<wpt lat="%.9f" lon="%.9f"><name>%s wp%d (%s)</name></wpt>' %
                       (r['lat'], r['lon'], r['source'], r['idx'], r['status']))
        out.append('<trk><name>DAGA mission %s executed path (rover GPS)</name><trkseg>' % self.id)
        for t, la, lo, alt in self.track:
            out.append('<trkpt lat="%.9f" lon="%.9f"><ele>%.2f</ele><time>%s</time></trkpt>' %
                       (la, lo, alt, datetime.datetime.utcfromtimestamp(t).strftime('%Y-%m-%dT%H:%M:%S.%fZ')))
        out.append('</trkseg></trk></gpx>')
        with open(os.path.join(self.dir, 'executed_path.gpx'), 'w') as f:
            f.write('\n'.join(out) + '\n')

    def event(self, source, text):
        if self.closed:
            return
        self.ev.writerow([iso(rospy.get_time()), source, text])
        self.ev_f.flush()

    def goal(self):
        if self.kind == 'already_at_goal':
            return self.start_fix
        if self.reroutes:
            return self.reroutes[-1][1][-1]
        return self.route[-1] if self.route else None

    def summary(self, end_reason):
        t_end = rospy.get_time()
        trk = [(r[1], r[2]) for r in self.track]
        ex = self.uploaded_pts()
        xs = [x for x in self.xtrack if x is not None]
        goal = self.goal()
        last = trk[-1] if trk else self.start_fix
        start = self.start_fix or (self.route[0] if self.route else None)
        return dict(
            mission_id=self.id, kind=self.kind, folder=self.dir,
            start_time=iso(self.t0), end_time=iso(t_end), end_reason=end_reason,
            result=self.result, goal_status=self.goal_status,
            start_gps=list(start) if start else None,
            route_start=list(self.route[0]) if self.route else None,
            goal_gps=list(goal) if goal else None,
            straight_distance_m=round(dist_m(start, goal), 2) if start and goal else None,
            planned_initial_length_m=round(path_len(self.route), 2) if self.route else None,
            planned_initial_waypoints=len(self.route),
            planned_final_length_m=round(path_len(self.planned_now()), 2) if self.planned_now() else None,
            executed_length_m=round(path_len(trk), 2) if len(trk) > 1 else 0.0,
            cross_track_max_m=round(max(xs), 3) if xs else None,
            cross_track_mean_m=round(sum(xs) / len(xs), 3) if xs else None,
            cross_track_p95_m=round(sorted(xs)[int(0.95 * (len(xs) - 1))], 3) if xs else None,
            cross_track_note='distance of every executed GPS fix to the planned path in effect '
                             '(initial, then the latest reroute)',
            duration_s=round(t_end - self.t0, 1),
            drive_time_s=round(t_end - self.t_auto, 1) if self.t_auto else None,
            reroute_requests=len(self.requests),
            reroute_routes=len(self.reroutes),
            pixhawk_mission_uploads=self.pix_n,
            goal_error_m=(self.goal_error if self.kind == 'already_at_goal' else
                          round(dist_m(last, goal), 2) if last and goal else None),
            planned_paths=[dict(source=src, waypoints=len(ps), length_m=round(path_len(ps), 2),
                                received_time=iso(t)) for src, ps, t in self.planned_all],
            executed_gps_fixes=len(self.track),
            gps_rate_hz=round((len(self.track) - 1) / (self.track[-1][0] - self.track[0][0]), 1)
            if len(self.track) > 1 and self.track[-1][0] > self.track[0][0] else None,
            uploaded_waypoints=len(self.plan),
            uploaded_waypoints_reached=sum(r['status'] == 'reached' for r in self.plan),
            uploaded_plan_length_m=round(path_len(([start] if start else []) + ex), 2) if ex else 0.0,
            uploaded_waypoint_list=[dict(seq=i, source=r['source'], idx=r['idx'], lat=r['lat'], lon=r['lon'],
                                status=r['status'],
                                reached_time=iso(r['reached']) if r['reached'] else None)
                           for i, r in enumerate(self.plan, 1)])

    def geojson(self):
        f = []
        for src, pts, _ in self.planned_all:
            f.append(line(pts, dict(name='planned path %s (MATLAB/DAGA)' % src, layer='planned_' + src,
                                    stroke='#2196f3' if src == 'initial' else '#ff9800',
                                    **{'stroke-width': 4 if src == 'initial' else 3})))
        ex = self.uploaded_pts()
        if len(ex) > 1:
            f.append(line(ex, dict(name='waypoints uploaded to Pixhawk', layer='uploaded_waypoints',
                                   stroke='#9e9e9e', **{'stroke-width': 1})))
        for i, r in enumerate(self.plan, 1):
            if r['status'] != 'superseded':
                f.append(point((r['lat'], r['lon']), dict(name='uploaded wp %d (%s #%d)' % (i, r['source'], r['idx']),
                                                          layer='uploaded_waypoints', status=r['status'],
                                                          **{'marker-size': 'small', 'marker-color': '#9e9e9e'})))
        trk = [(r[1], r[2]) for r in self.track]
        if len(trk) > 1:
            f.append(line(trk, dict(name='executed path (rover GPS)', layer='executed_path',
                                    stroke='#00c853', **{'stroke-width': 2})))
        for q in self.requests:
            f.append(point(q['obs'], dict(name='obstacle (reroute request %d)' % q['id'],
                                          layer='obstacle', radius_m=q['radius'],
                                          **{'marker-color': '#f44336'})))
            f.append(circle(q['obs'], q['radius'], dict(name='DAGA blocked radius', layer='obstacle',
                                                        stroke='#f44336', fill='#f44336',
                                                        **{'fill-opacity': 0.2})))
        for o in self.obstacles:
            f.append(point(o, dict(name='sim obstacle (Gazebo truth)', layer='sim_obstacle',
                                   **{'marker-color': '#795548'})))
        start = self.start_fix or (self.route[0] if self.route else None)
        if start:
            f.append(point(start, dict(name='START (rover GPS)', layer='start', **{'marker-color': '#2962ff'})))
        g = self.goal()
        if g:
            f.append(point(g, dict(name='GOAL', layer='goal', **{'marker-color': '#00c853'})))
        return dict(type='FeatureCollection', properties=dict(mission_id=self.id), features=f)

    def write_outputs(self, end_reason='open'):
        self.write_plan()
        self.write_gpx()
        with open(os.path.join(self.dir, 'summary.json'), 'w') as fp:
            json.dump(self.summary(end_reason), fp, indent=2)
        with open(os.path.join(self.dir, 'mission.geojson'), 'w') as fp:
            json.dump(self.geojson(), fp)

    def close(self, reason, wp_params=None):
        if self.closed:
            return
        for r in self.plan:
            if r['status'] == 'pending':
                r['status'] = 'not_reached'
        self.event('recorder', 'MISSION_CLOSED reason=%s' % reason)
        self.write_outputs(reason)
        self.closed = True
        self.tr_f.flush()
        for f in (self.ev_f, self.tr_f, self.rq_f):
            f.close()
        if self.track and wp_params is not None:
            if reason == 'shutdown':          # the process is ending: do it now
                make_executed_waypoints(self.dir, wp_params)
            else:
                threading.Thread(target=make_executed_waypoints, args=(self.dir, wp_params)).start()


class Recorder(object):
    def __init__(self):
        rospy.init_node('mission_recorder')
        default = '~/.ros/jackal_sim/missions'
        try:
            import rospkg
            default = os.path.join(rospkg.RosPack().get_path('daga_jackal'), 'results', 'missions')
        except Exception:
            pass
        self.root = os.path.expanduser(rospy.get_param('~out_dir', default))
        os.makedirs(self.root, exist_ok=True)
        self.lock = threading.RLock()
        self.m = None
        self.fix = None
        self.hdg = None
        self.speed = None
        self.mode, self.armed = '', False
        self.cur_wp = None
        self.gpsraw = None
        self.obstacles = []
        self.wp_params = dict(min_spacing=float(rospy.get_param('~wp_min_spacing_m', 5.0)),
                              max_spacing=float(rospy.get_param('~wp_max_spacing_m', 10.0)),
                              tol=float(rospy.get_param('~wp_tolerance_m', 0.3)),
                              merge_tol=float(rospy.get_param('~wp_merge_tolerance_m', 0.5)))
        S = rospy.Subscriber
        S('/daga/initial/route', Float64MultiArray, self.initial_cb, queue_size=5)
        S('/daga/initial/goal_check', String, self.goal_check_cb, queue_size=5)
        S('/daga/reroute/route', Float64MultiArray, self.reroute_cb, queue_size=5)
        S('/daga/reroute/request', Float64MultiArray, self.request_cb, queue_size=5)
        S('/mavros/mission/waypoints', WaypointList, self.wps_cb, queue_size=5)
        S('/mavros/mission/reached', WaypointReached, self.reached_cb, queue_size=20)
        S('/mavros/global_position/global', NavSatFix, self.fix_cb, queue_size=50)
        S('/mavros/global_position/compass_hdg', Float64, self.hdg_cb, queue_size=1)
        S('/mavros/gpsstatus/gps1/raw', GPSRAW, self.gpsraw_cb, queue_size=1)
        S('/mavros/local_position/velocity_local', TwistStamped, self.vel_cb, queue_size=1)
        S('/mavros/state', State, self.state_cb, queue_size=5)
        S('/mavros/statustext/recv', StatusText, self.text_cb, queue_size=20)
        S('/jackal_sim/goal_status', String, self.goal_status_cb, queue_size=10)
        S('/jackal_sim/obstacle', String, self.obstacle_cb, queue_size=5)
        for t, src in (('/daga/initial/status', 'initial_status'),
                       ('/daga/reroute/jetson_status', 'jetson_status'),
                       ('/daga/reroute/matlab_status', 'matlab_status'),
                       # the operator's enable of the Jackal (ENABLED | DISABLED <reason>)
                       (rospy.get_param('~enable_state_topic', '/jackal_base_bridge/state'), 'enable'),
                       # ~events_source: the label in events.csv (the real robot's launch sets another one)
                       ('/jackal_sim/events', rospy.get_param('~events_source', 'sim_event'))):
            S(t, String, self.text_topic_cb(src), queue_size=20)
        rospy.Timer(rospy.Duration(10.0), self.flush_tick)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo('[mission_recorder] recording missions into %s', self.root)

    # ---- mission life cycle -------------------------------------------------
    def start(self, mid, kind, route):
        if self.m and not self.m.closed:
            self.m.close('next_mission', self.wp_params)
        self.m = Mission(self.root, mid, kind, route, self.fix)
        self.m.obstacles = list(self.obstacles)
        self.m.event('recorder', 'MISSION_START id=%s kind=%s waypoints=%d rover=%s' %
                     (mid, kind, len(route or []),
                      '%.7f,%.7f' % self.fix if self.fix else 'unknown'))
        rospy.loginfo('[mission_recorder] mission %s -> %s', mid, self.m.dir)

    def initial_cb(self, msg):
        mid, pts = route_from(msg.data)
        if pts is None:
            return
        with self.lock:
            m = self.m
            if m and not m.closed and m.id == mid and m.kind == 'route' and \
                    [tuple(p) for p in m.route] == pts:
                m.event('initial_route', 'DUPLICATE id=%d (same route re-published)' % mid)
                return
            self.start(mid, 'route', pts)

    def goal_check_cb(self, msg):
        t = msg.data
        if not t.startswith('ALREADY_AT_GOAL'):
            return
        parts = t.split('_')
        mid = parts[3] if len(parts) > 3 else '?'
        with self.lock:
            if self.m and self.m.kind == 'already_at_goal' and self.m.id == mid:
                return                        # latched message seen again
            self.start(mid, 'already_at_goal', None)
            self.m.event('goal_check', t)
            self.m.result = 'ALREADY_AT_GOAL'
            try:
                self.m.goal_error = float(parts[5])
            except (IndexError, ValueError):
                pass
            self.m.goal_status = t
            self.m.close('ALREADY_AT_GOAL')

    def reroute_cb(self, msg):
        rid, pts = route_from(msg.data)
        if pts is None:
            return
        with self.lock:
            m = self.m
            if not m or m.closed:
                return
            m.reroutes.append((rid, pts))
            k = len(m.reroutes)
            m.add_planned('reroute_%d' % k, pts)
            m.event('reroute_route', 'REROUTE_ROUTE k=%d id=%d n=%d' % (k, rid, len(pts)))

    def request_cb(self, msg):
        d = list(msg.data)
        if len(d) < 8:
            return
        with self.lock:
            m = self.m
            if not m or m.closed:
                return
            m.requests.append(dict(id=int(round(d[0])), obs=(d[5], d[6]), radius=d[7]))
            m.rq.writerow([iso(rospy.get_time()), int(round(d[0]))] + ['%.9f' % v for v in d[1:7]] +
                          ['%.3f' % d[7]])
            m.rq_f.flush()
            m.event('reroute_request', 'REQUEST id=%d obs=%.7f,%.7f r=%.2f' % (d[0], d[5], d[6], d[7]))

    def wps_cb(self, msg):
        with self.lock:
            self.cur_wp = msg.current_seq
            m = self.m
            if not m or m.closed:
                return
            now = rospy.get_time()
            sig = [(w.x_lat, w.y_long, w.command) for w in msg.waypoints]
            if not sig:
                if m.pix_last:
                    m.event('pixhawk_mission', 'FCU_MISSION cleared (items=0)')
                m.pix_last = sig
                return
            if sig != m.pix_last:
                self.new_upload(m, msg, sig, now)
            self.advance(m, msg.current_seq, now)

    def new_upload(self, m, msg, sig, now):
        m.pix_last = sig
        m.pix_n += 1
        name = 'pixhawk_mission_%d.csv' % m.pix_n
        with open(os.path.join(m.dir, name), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seq', 'lat', 'lon', 'is_current', 'command'])
            for i, wp in enumerate(msg.waypoints):
                w.writerow([i, '%.9f' % wp.x_lat, '%.9f' % wp.y_long, int(wp.is_current), wp.command])
        # executed plan: whatever was still waiting from the previous upload is superseded
        for r in m.plan:
            if r['status'] == 'pending':
                r['status'] = 'superseded'
        source = 'reroute_%d' % len(m.reroutes) if m.reroutes else 'initial'
        m.upload_rows, idx = {}, 0
        for i, wp in enumerate(msg.waypoints):
            if i == 0 or wp.command != 16:          # item 0 = home; only NAV_WAYPOINTs
                continue
            idx += 1
            r = dict(source=source, idx=idx, fcu_seq=i, lat=wp.x_lat, lon=wp.y_long, up=now,
                     reached=None, status='pending')
            m.plan.append(r)
            m.upload_rows[i] = r
        m.cur_seq = None
        m.write_plan()
        m.event('pixhawk_mission', 'FCU_MISSION k=%d source=%s items=%d nav_wps=%d current=%d' %
                (m.pix_n, source, len(msg.waypoints), idx, msg.current_seq))

    def mark(self, m, seq, status, now):
        r = m.upload_rows.get(seq)
        if r and r['status'] == 'pending':
            r['status'] = status
            if status == 'reached':
                r['reached'] = now
            return True
        return False

    def advance(self, m, cur, now):
        """current wp moved a -> b (b > a): a reached, a+1..b-1 skipped."""
        prev = m.cur_seq
        m.cur_seq = cur
        if prev is None or cur <= prev:
            return
        changed = self.mark(m, prev, 'reached', now)
        for s in range(prev + 1, cur):
            changed = self.mark(m, s, 'skipped', now) or changed
        if changed:
            m.write_plan()

    def reached_cb(self, msg):
        with self.lock:
            m = self.m
            if not m or m.closed:
                return
            if self.mark(m, msg.wp_seq, 'reached', rospy.get_time()):
                m.write_plan()
                m.event('mission_reached', 'WP_REACHED fcu_seq=%d' % msg.wp_seq)

    def fix_cb(self, msg):
        """LIVE GPS RECORD: every fix at its native rate."""
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        self.fix = (msg.latitude, msg.longitude)
        with self.lock:
            m = self.m
            if not m or m.closed:
                return
            t = rospy.get_time()
            cov = msg.position_covariance[0]
            hacc = math.sqrt(cov) if cov > 0 else ''
            vcov = msg.position_covariance[8]
            g = self.gpsraw
            names = {0: 'NO_GPS', 1: 'NO_FIX', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK_FLOAT',
                     6: 'RTK_FIXED', 7: 'STATIC', 8: 'PPP'}
            q = ['', '', '', '', '', '', ''] if g is None else [
                g.fix_type, names.get(g.fix_type, str(g.fix_type)), g.satellites_visible,
                '' if g.eph == 65535 else '%.2f' % (g.eph / 100.0),
                '' if g.epv == 65535 else '%.2f' % (g.epv / 100.0),
                '%.3f' % (g.h_acc / 1000.0) if g.h_acc else '',
                '%.3f' % (g.v_acc / 1000.0) if g.v_acc else '']
            q.append('%.3f' % math.sqrt(vcov) if vcov > 0 else '')
            m.track.append((t, msg.latitude, msg.longitude, msg.altitude))
            xt = cross_track(self.fix, m.planned_now())
            m.xtrack.append(xt)
            m.tr.writerow(['%.3f' % t, iso(t), '%.9f' % msg.latitude, '%.9f' % msg.longitude,
                           '%.3f' % msg.altitude, msg.status.status,
                           '%.3f' % hacc if hacc != '' else '',
                           '' if self.hdg is None else '%.1f' % self.hdg,
                           '' if self.speed is None else '%.3f' % self.speed,
                           self.mode, int(self.armed), '' if self.cur_wp is None else self.cur_wp,
                           '' if xt is None else '%.3f' % xt] + q)
            m.n_track_unflushed += 1
            if m.n_track_unflushed >= 10:
                m.tr_f.flush()
                m.n_track_unflushed = 0

    def gpsraw_cb(self, msg):
        self.gpsraw = msg

    def hdg_cb(self, msg):
        self.hdg = msg.data

    def vel_cb(self, msg):
        self.speed = math.hypot(msg.twist.linear.x, msg.twist.linear.y)

    def state_cb(self, msg):
        with self.lock:
            changed = (msg.mode, msg.armed) != (self.mode, self.armed)
            self.mode, self.armed = msg.mode, msg.armed
            m = self.m
            if m and not m.closed:
                if changed:
                    m.event('mavros_state', 'mode=%s armed=%s' % (msg.mode, msg.armed))
                if m.t_auto is None and msg.armed and msg.mode == 'AUTO':
                    m.t_auto = rospy.get_time()

    def text_cb(self, msg):
        with self.lock:
            if self.m and not self.m.closed:
                self.m.event('fcu_text', msg.text)

    def text_topic_cb(self, src):
        def cb(msg):
            with self.lock:
                if self.m and not self.m.closed:
                    self.m.event(src, msg.data)
        return cb

    def obstacle_cb(self, msg):
        try:
            info = json.loads(msg.data)
            p = (float(info['lat']), float(info['lon']))
        except Exception:
            return
        with self.lock:
            self.obstacles = [p]
            if self.m and not self.m.closed:
                self.m.obstacles.append(p)
                self.m.event('sim_obstacle', msg.data)

    def goal_status_cb(self, msg):
        t = msg.data
        with self.lock:
            m = self.m
            if not m or m.closed:
                return
            m.event('goal_status', t)
            if t.startswith(('GOAL_REACHED', 'GOAL_BLOCKED')):
                if m.route and 'mission_id=%s ' % m.id not in t + ' ':
                    return                    # a stale latched message of an older mission
                res = t.split(' ')[0]
                m.result, m.goal_status = res, t
                m.close(res, self.wp_params)
                rospy.loginfo('[mission_recorder] mission %s closed: %s', m.id, m.dir)

    # ---- periodic -------------------------------------------------------------
    def flush_tick(self, _):
        with self.lock:
            if self.m and not self.m.closed:
                self.m.write_outputs('open')

    def shutdown(self):
        with self.lock:
            if self.m and not self.m.closed:
                self.m.close('shutdown', self.wp_params)


if __name__ == '__main__':
    Recorder()
    rospy.spin()
