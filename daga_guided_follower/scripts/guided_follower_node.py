#!/usr/bin/env python3
"""
guided_follower_node.py - the Jetson as the FULL path follower in GUIDED (DAGA routes).

  MATLAB DAGA --/daga/initial/route, /daga/reroute/route--> this node
  this node  --/mavros/setpoint_raw/local (FRAME_BODY_NED, velocity.x = v, yaw_rate = w)--> Pixhawk
  Pixhawk (ArduRover GUIDED) keeps speed and turn rate with its own EKF3 + gyro.

All GPS / IMU / compass fusion stays on the Pixhawk (EKF3). The node only READS what
MAVROS publishes from it: local pose (ENU, EKF origin), odom, global position, state,
and the LiDAR /scan. Nothing is uploaded as a Pixhawk mission; the node never arms and
never selects AUTO. It switches to HOLD only at the end (goal reached / goal blocked /
failure). The operator (or sim_guided_starter.py in SITL) arms and selects GUIDED.

Each control cycle (~rate, default 10 Hz): pose -> projection on the dense route ->
pure-pursuit (v, w) -> path-following DWA with the LiDAR points -> setpoint. See
daga_guided_follower/follower_core.py for the state machine.

DAGA v2.2 topics and payloads are UNCHANGED (MATLAB needs no change):
  sub /daga/initial/route    [mission_id, N, lat1, lon1, ..., latN, lonN]
  sub /daga/reroute/route    [request_id, N, lat1, lon1, ...]
  sub /daga/reroute/matlab_status   FAILED_<id> ends a reroute wait
  sub /daga/initial/goal_check      ALREADY_AT_GOAL_<id>_DIST_<d>
  pub /daga/initial/status   JETSON_INITIAL_MISSION_READY, INITIAL_RECEIVED_<id>_N_<n>,
                             INITIAL_UPLOADED_<id>_N_<n> (= route accepted by the follower; the
                             name is kept because MATLAB waits for it), INITIAL_UPLOAD_FAILED_<id>_...
  pub /daga/reroute/request  [id, lat, lon, goal_lat, goal_lon, obs_lat, obs_lon, obs_radius]
                             (5 values when no obstacle is found)
  pub /daga/reroute/jetson_status  JETSON_REROUTE_READY, REROUTE_REQUEST_<id>,
                             REROUTE_RECEIVED_<id>_N_<n>, REROUTE_ACTIVE_<id>, REROUTE_FAILED_<id>
Own topics (~ = /guided_follower):
  ~goal_status (latched)  WAITING_ROUTE | EN_ROUTE ... | REROUTING request=k |
                          GOAL_REACHED mission_id= dist= time= reroutes= by=follower |
                          GOAL_BLOCKED ... | ALREADY_AT_GOAL ... | FAILED reason=...
  ~status (JSON text, ~status_rate)  state, waypoint k/N, s, cross-track, ages, mode ...
  ~events                 one line per event (also to ~events_mirror_topic if set)
  ~path (nav_msgs/Path, latched), ~lookahead (PointStamped), ~cmd (TwistStamped)

It refuses to drive while /daga_mission_manager or /local_avoidance runs (~conflicting_nodes):
both change the flight mode / upload missions and would fight this node.
"""
import json
import math
import threading

import rosgraph
import rospy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandLong, SetMode
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, String

from daga_guided_follower import geo
from daga_guided_follower.follower_core import DEFAULTS, DONE, REROUTE_WAIT, FollowerCore
from daga_guided_follower.scan import scan_to_points

MAV_CMD_REQUEST_MESSAGE = 512
MSG_ID_GPS_GLOBAL_ORIGIN = 49


def parse_route(data):
    """[id, N, lat1, lon1, ...] -> (id, [(lat, lon), ...]) or (id, None) if invalid."""
    d = list(data)
    if len(d) < 2:
        return None, None
    rid, n = int(round(d[0])), int(round(d[1]))
    if n < 2 or len(d) != 2 + 2 * n:
        return rid, None
    pts = [(float(d[2 + 2 * i]), float(d[3 + 2 * i])) for i in range(n)]
    if not all(math.isfinite(a) and math.isfinite(b) for a, b in pts):
        return rid, None
    return rid, pts


class GuidedFollowerNode(object):
    def __init__(self):
        rospy.init_node('guided_follower')
        g = rospy.get_param
        geo.set_model(g('~latlon_model', 'ardupilot'))      # lat/lon <-> EKF metres, see geo.py
        # ---- core parameters (same names as follower_core.DEFAULTS) ----
        params = {}
        for k, v in DEFAULTS.items():
            params[k] = g('~' + k, v)
        self.core = FollowerCore(params, log=lambda t: rospy.loginfo('[guided_follower] %s', t))
        self.rate = float(params['rate'])

        # ---- node parameters ----
        self.pose_topic = g('~pose_topic', '/mavros/local_position/pose')
        self.odom_topic = g('~odom_topic', '/mavros/local_position/odom')
        self.fix_topic = g('~fix_topic', '/mavros/global_position/global')
        self.origin_topic = g('~origin_topic', '/mavros/global_position/gp_origin')
        self.scan_topic = g('~scan_topic', '/scan')
        self.pose_source = g('~pose_source', 'local')            # local | global
        self.origin_mode = g('~origin_mode', 'auto')             # auto | gp_origin | paired | fixed
        self.origin_wait_s = float(g('~origin_wait_s', 3.0))
        self.route_origin_timeout_s = float(g('~route_origin_timeout_s', 15.0))
        self.request_origin = bool(g('~request_origin', True))
        self.delay_comp = bool(g('~delay_compensation', True))
        self.max_comp = float(g('~max_delay_comp_s', 0.25))
        self.fix_timeout = float(g('~fix_timeout_s', 1.0))
        self.laser_x = float(g('~laser_x_m', 0.10))
        self.laser_y = float(g('~laser_y_m', 0.0))
        self.laser_yaw = math.radians(float(g('~laser_yaw_offset_deg', 0.0)))
        self.laser_upside = bool(g('~laser_upside_down', False))
        self.scan_use_max = float(g('~scan_use_max_m', 4.0))
        self.scan_voxel = float(g('~scan_voxel_m', 0.05))
        self.obs_offset = float(g('~obstacle_center_offset_m', 1.0))
        self.obs_radius = float(g('~obstacle_radius_m', 1.0))
        self.conflicting = list(g('~conflicting_nodes', ['/daga_mission_manager', '/local_avoidance']))
        self.hold_at_end = bool(g('~set_hold_at_end', True))
        self.status_rate = float(g('~status_rate', 2.0))
        self.publish_when_not_guided = bool(g('~publish_when_not_guided', False))
        gs_mirror = g('~goal_status_mirror_topic', '')
        ev_mirror = g('~events_mirror_topic', '')

        # ---- runtime state ----
        self.lock = threading.RLock()
        self.pose_msg = self.pose_recv = None
        self.odom = self.odom_recv = None
        self.fix = self.fix_recv = None
        self.scan = self.scan_recv = None
        self.scan_pts = None
        self.scan_pts_stamp = None
        self.hdg = self.hdg_recv = None
        self.state = None
        self.origin = None
        self.origin_src = None
        self.pair_samples = []
        self.t_start = rospy.get_time()
        self.pending_initial = None
        self.mission_id = None
        self.goal_ll = None
        self.route_ll = None
        self.req_id = 0
        self.waiting_req = None
        self.unsent_request = None
        self.conflict = []
        self.t_engaged = None
        self.last_status = 0.0
        self.last_origin_req = 0.0
        self.mismatch_since = None
        self.frame_id = 'map'
        self.done_reported = False

        # ---- publishers ----
        self.sp_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
        self.init_status_pub = rospy.Publisher('/daga/initial/status', String, queue_size=10, latch=True)
        self.jetson_pub = rospy.Publisher('/daga/reroute/jetson_status', String, queue_size=10)
        self.req_pub = rospy.Publisher('/daga/reroute/request', Float64MultiArray, queue_size=1)
        self.goal_pub = rospy.Publisher('~goal_status', String, queue_size=5, latch=True)
        self.goal_mirror = rospy.Publisher(gs_mirror, String, queue_size=5, latch=True) if gs_mirror else None
        self.status_pub = rospy.Publisher('~status', String, queue_size=2)
        self.ev_pub = rospy.Publisher('~events', String, queue_size=20)
        self.ev_mirror = rospy.Publisher(ev_mirror, String, queue_size=20) if ev_mirror else None
        self.path_pub = rospy.Publisher('~path', Path, queue_size=1, latch=True)
        self.look_pub = rospy.Publisher('~lookahead', PointStamped, queue_size=1)
        self.cmd_pub = rospy.Publisher('~cmd', TwistStamped, queue_size=1)

        self.mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.cmd_srv = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)

        # ---- subscribers ----
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(self.fix_topic, NavSatFix, self.fix_cb, queue_size=1)
        rospy.Subscriber(self.origin_topic, GeoPointStamped, self.origin_cb, queue_size=1)
        rospy.Subscriber('/mavros/global_position/compass_hdg', Float64, self.hdg_cb, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)
        rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=1)
        rospy.Subscriber('/daga/initial/route', Float64MultiArray, self.initial_cb, queue_size=2)
        rospy.Subscriber('/daga/reroute/route', Float64MultiArray, self.reroute_cb, queue_size=2)
        rospy.Subscriber('/daga/reroute/matlab_status', String, self.matlab_status_cb, queue_size=10)
        rospy.Subscriber('/daga/initial/goal_check', String, self.goal_check_cb, queue_size=5)

        if self.origin_mode == 'fixed':
            self.set_origin(float(g('~origin_lat')), float(g('~origin_lon')), 'fixed parameter')
        self.goal_status('WAITING_ROUTE')
        rospy.Timer(rospy.Duration(2.0), self.check_conflicts)
        threading.Thread(target=self.announce_ready, daemon=True).start()

    # ================================================================== callbacks
    def pose_cb(self, m):
        self.pose_msg, self.pose_recv = m, rospy.get_time()
        self.frame_id = m.header.frame_id or self.frame_id

    def odom_cb(self, m):
        self.odom, self.odom_recv = m, rospy.get_time()

    def fix_cb(self, m):
        if math.isfinite(m.latitude) and math.isfinite(m.longitude) and m.status.status >= 0:
            self.fix, self.fix_recv = m, rospy.get_time()

    def hdg_cb(self, m):
        self.hdg, self.hdg_recv = float(m.data), rospy.get_time()

    def state_cb(self, m):
        self.state = m

    def scan_cb(self, m):
        self.scan, self.scan_recv = m, rospy.get_time()

    def origin_cb(self, m):
        if self.origin_mode not in ('auto', 'gp_origin'):
            return
        lat, lon = geo.origin_from_geopoint(m.position.latitude, m.position.longitude, m.position.altitude)
        if not (math.isfinite(lat) and math.isfinite(lon)) or (abs(lat) < 1e-6 and abs(lon) < 1e-6):
            return
        with self.lock:
            if self.origin_src == 'gp_origin' and geo.distance_m(self.origin[0], self.origin[1], lat, lon) < 0.05:
                return
            self.set_origin(lat, lon, 'gp_origin')

    # ================================================================== origin
    def set_origin(self, lat, lon, src):
        old = self.origin
        self.origin, self.origin_src = (lat, lon), src.split(' ')[0]
        if old is None:
            self.event('EKF_ORIGIN %.8f,%.8f from %s' % (lat, lon, src))
            return
        shift = geo.distance_m(old[0], old[1], lat, lon)
        self.event('EKF_ORIGIN changed by %.2f m (%s) -> route re-converted' % (shift, src))
        if self.route_ll is not None and self.core.route is not None and self.core.state != DONE:
            kind, rid = self.core.route_kind, self.core.route_id
            n_rr, state = self.core.n_reroutes, self.core.state
            self.load_route(self.route_ll, kind, rid, publish=False)
            self.core.n_reroutes = n_rr
            if state == REROUTE_WAIT:
                self.core.state = REROUTE_WAIT

    def update_origin(self, now):
        if self.origin is not None and self.origin_src != 'paired':
            return
        if self.origin is None and self.origin_mode in ('auto', 'gp_origin') and self.request_origin and \
                now - self.last_origin_req > 2.0 and self.state is not None and self.state.connected:
            self.last_origin_req = now
            threading.Thread(target=self.request_origin_msg, daemon=True).start()
        if self.origin is not None:
            return
        if self.pose_source == 'global' and self.fix is not None and self.origin_mode == 'auto' and \
                now - self.t_start > self.origin_wait_s:
            self.set_origin(self.fix.latitude, self.fix.longitude, 'first fix (pose_source=global)')
            return
        if self.origin_mode == 'paired' or (self.origin_mode == 'auto' and now - self.t_start > self.origin_wait_s):
            # the EKF publishes the same solution as local pose and lat/lon: origin = fix - pose
            if self.pose_msg is None or self.fix is None:
                return
            if now - self.pose_recv > 0.3 or now - self.fix_recv > 0.3 or abs(self.pose_recv - self.fix_recv) > 0.15:
                return
            v = self.speed_meas(now)
            if v is not None and abs(v) > 0.1:
                return
            p = self.pose_msg.pose.position
            lat0, lon0 = geo.enu_to_ll(self.fix.latitude, self.fix.longitude, -p.x, -p.y)
            self.pair_samples.append((lat0, lon0))
            if len(self.pair_samples) >= 10:
                la = sum(a for a, _ in self.pair_samples) / len(self.pair_samples)
                lo = sum(b for _, b in self.pair_samples) / len(self.pair_samples)
                self.pair_samples = []
                self.set_origin(la, lo, 'paired (global fix - local pose)')

    def request_origin_msg(self):
        try:
            self.cmd_srv(broadcast=False, command=MAV_CMD_REQUEST_MESSAGE, confirmation=0,
                         param1=MSG_ID_GPS_GLOBAL_ORIGIN, param2=0, param3=0, param4=0, param5=0,
                         param6=0, param7=0)
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logdebug('origin request failed: %s', e)

    def check_origin_consistency(self, now, pose):
        if pose is None or self.fix is None or self.origin is None or self.pose_source != 'local':
            return
        if now - self.fix_recv > 0.3:
            return
        e, n = geo.ll_to_enu(self.origin[0], self.origin[1], self.fix.latitude, self.fix.longitude)
        err = math.hypot(e - pose[0], n - pose[1])
        if err > 1.0:
            self.mismatch_since = self.mismatch_since or now
            if now - self.mismatch_since > 3.0:
                rospy.logwarn_throttle(10, '[guided_follower] local pose and global fix disagree by %.2f m '
                                           '(EKF origin %s): check the origin' % (err, self.origin_src))
        else:
            self.mismatch_since = None

    # ================================================================== inputs
    def speed_meas(self, now):
        if self.odom is None or now - self.odom_recv > 0.5:
            return None
        return float(self.odom.twist.twist.linear.x)

    def current_pose(self, now):
        """(x, y, yaw) in the EKF local ENU frame + its age, or (None, None)."""
        yaw, yaw_age = None, None
        if self.pose_msg is not None:
            q = self.pose_msg.pose.orientation
            yaw = geo.yaw_from_quaternion(q.x, q.y, q.z, q.w)
            yaw_age = now - self.pose_recv
        elif self.hdg is not None:
            yaw, yaw_age = math.radians(90.0 - self.hdg), now - self.hdg_recv
        if yaw is None:
            return None, None
        if self.pose_source == 'global':
            if self.fix is None or self.origin is None:
                return None, None
            x, y = geo.ll_to_enu(self.origin[0], self.origin[1], self.fix.latitude, self.fix.longitude)
            age = max(now - self.fix_recv, yaw_age)
            return (x, y, yaw), age
        if self.pose_msg is None:
            return None, None
        p = self.pose_msg.pose.position
        x, y = p.x, p.y
        age = now - self.pose_recv
        if self.delay_comp:
            lat = now - self.pose_msg.header.stamp.to_sec()
            if 0.0 < lat <= self.max_comp:
                v = self.speed_meas(now)
                v = self.core.v_cmd if v is None else v
                w = self.core.w_cmd
                if self.odom is not None and now - self.odom_recv < 0.5:
                    w = float(self.odom.twist.twist.angular.z)
                yaw_m = yaw + 0.5 * w * lat
                x += v * lat * math.cos(yaw_m)
                y += v * lat * math.sin(yaw_m)
                yaw = geo.wrap(yaw + w * lat)
        return (x, y, yaw), age

    def current_scan(self, now):
        if self.scan is None:
            return None, None
        if self.scan_pts_stamp is not self.scan:
            s = self.scan
            self.scan_pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                           self.scan_use_max, self.laser_x, self.laser_y, self.laser_yaw,
                                           self.laser_upside, self.scan_voxel)
            self.scan_pts_stamp = s
        return self.scan_pts, now - self.scan_recv

    # ================================================================== routes
    def initial_cb(self, m):
        mid, pts = parse_route(m.data)
        if mid is None:
            rospy.logerr('[guided_follower] initial route payload too short')
            return
        if pts is None:
            self.init_status('INITIAL_UPLOAD_FAILED_%d_INVALID_PAYLOAD' % mid)
            return
        self.init_status('INITIAL_RECEIVED_%d_N_%d' % (mid, len(pts)))
        with self.lock:
            self.pending_initial = (mid, pts, rospy.get_time())
            self.process_pending(rospy.get_time())

    def process_pending(self, now):
        if self.pending_initial is None:
            return
        mid, pts, t0 = self.pending_initial
        if self.origin is None:
            if now - t0 > self.route_origin_timeout_s:
                self.pending_initial = None
                self.init_status('INITIAL_UPLOAD_FAILED_%d_NO_EKF_ORIGIN' % mid)
                self.event('ROUTE %d rejected: no EKF origin after %.0f s' % (mid, self.route_origin_timeout_s))
            return
        self.pending_initial = None
        self.mission_id = mid
        self.goal_ll = pts[-1]
        self.waiting_req = None
        self.unsent_request = None
        self.t_engaged = None
        self.done_reported = False
        if self.load_route(pts, 'initial', mid):
            self.init_status('INITIAL_UPLOADED_%d_N_%d' % (mid, len(pts)))
            self.goal_status('EN_ROUTE mission_id=%d goal=%.7f,%.7f' % (mid, pts[-1][0], pts[-1][1]))
        else:
            self.init_status('INITIAL_UPLOAD_FAILED_%d' % mid)

    def load_route(self, pts_ll, kind, rid, publish=True):
        now = rospy.get_time()
        xy = [geo.ll_to_enu(self.origin[0], self.origin[1], la, lo) for la, lo in pts_ll]
        pose, age = self.current_pose(now)
        if age is not None and age > 1.0:
            pose = None
        try:
            route = self.core.load_route(xy, kind, rid, now, pose)
        except ValueError as e:
            self.event('ROUTE %s %s rejected: %s' % (kind, rid, e))
            return False
        self.route_ll = list(pts_ll)
        if publish:
            self.event('ROUTE %s id=%s: %d waypoints, %.1f m (dense %d points)' %
                       (kind, rid, len(pts_ll), route.length, len(route.s)))
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = self.frame_id
        for x, y in route.xy[::2]:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        return True

    def reroute_cb(self, m):
        rid, pts = parse_route(m.data)
        if rid is None:
            return
        with self.lock:
            if rid != self.req_id or self.waiting_req != rid:
                rospy.logwarn('[guided_follower] ignoring reroute route id=%d (waiting for %s)', rid, self.waiting_req)
                return
            if pts is None:
                self.event('REROUTE %d payload invalid' % rid)
                return
            if self.origin is None:
                self.event('REROUTE %d received but no EKF origin' % rid)
                return
            self.jetson_status('REROUTE_RECEIVED_%d_N_%d' % (rid, len(pts)))
            n_rr = self.core.n_reroutes
            if self.load_route(pts, 'reroute', rid):
                self.core.n_reroutes = n_rr
                self.waiting_req = None
                self.goal_ll = pts[-1]
                self.jetson_status('REROUTE_ACTIVE_%d' % rid)
                self.goal_status('EN_ROUTE mission_id=%s reroute_id=%d goal=%.7f,%.7f' %
                                 (self.mission_id, rid, pts[-1][0], pts[-1][1]))

    def matlab_status_cb(self, m):
        t = m.data
        if not t.startswith('FAILED_'):
            return
        try:
            fid = int(t.split('_')[1])
        except (IndexError, ValueError):
            return
        with self.lock:
            if self.waiting_req == fid:
                self.waiting_req = None
                self.jetson_status('REROUTE_FAILED_%d' % fid)
                self.core.reroute_failed('matlab_failed_%d' % fid)

    def goal_check_cb(self, m):
        t = m.data
        if not t.startswith('ALREADY_AT_GOAL'):
            return
        parts = t.split('_')
        mid = parts[3] if len(parts) > 3 else '?'
        dist = parts[5] if len(parts) > 5 else '?'
        with self.lock:
            self.core.clear_route()
            self.waiting_req = None
        self.goal_status('ALREADY_AT_GOAL mission_id=%s dist=%sm' % (mid, dist))

    # ================================================================== outputs
    def init_status(self, text):
        self.init_status_pub.publish(String(data=text))
        rospy.loginfo('[guided_follower] /daga/initial/status %s', text)

    def jetson_status(self, text):
        self.jetson_pub.publish(String(data=text))
        rospy.loginfo('[guided_follower] /daga/reroute/jetson_status %s', text)

    def goal_status(self, text):
        self.goal_pub.publish(String(data=text))
        if self.goal_mirror:
            self.goal_mirror.publish(String(data=text))
        rospy.loginfo('[guided_follower] goal_status %s', text)

    def event(self, text):
        rospy.logwarn('[guided_follower] %s', text)
        self.ev_pub.publish(String(data=text))
        if self.ev_mirror:
            self.ev_mirror.publish(String(data='FOLLOW ' + text))

    def send(self, v, w):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_BODY_NED
        sp.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
                        PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                        PositionTarget.IGNORE_YAW)
        sp.velocity.x = v          # body forward (MAVROS converts base_link FLU -> FRD)
        sp.yaw_rate = w            # CCW positive in ROS (MAVROS converts to NED)
        self.sp_pub.publish(sp)
        tw = TwistStamped()
        tw.header.stamp = sp.header.stamp
        tw.header.frame_id = 'base_link'
        tw.twist.linear.x, tw.twist.angular.z = v, w
        self.cmd_pub.publish(tw)

    def set_mode(self, mode):
        try:
            ok = self.mode_srv(base_mode=0, custom_mode=mode).mode_sent
            if not ok:
                rospy.logwarn('[guided_follower] mode %s rejected', mode)
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logwarn('[guided_follower] set_mode %s failed: %s', mode, e)

    def send_reroute_request(self, rr, pose, now):
        self.req_id += 1
        rid = self.req_id
        if self.fix is not None and now - self.fix_recv <= self.fix_timeout:
            cur = (self.fix.latitude, self.fix.longitude)
        else:
            cur = geo.enu_to_ll(self.origin[0], self.origin[1], pose[0], pose[1])
        goal = self.goal_ll
        data = [float(rid), cur[0], cur[1], goal[0], goal[1]]
        b = rr.get('blocker')
        if b is not None:
            rng = math.hypot(b[0], b[1])
            k = (rng + self.obs_offset) / rng if rng > 1e-3 else 1.0
            bx, by = b[0] * k, b[1] * k
            c, s = math.cos(pose[2]), math.sin(pose[2])
            ox, oy = pose[0] + c * bx - s * by, pose[1] + s * bx + c * by
            olat, olon = geo.enu_to_ll(self.origin[0], self.origin[1], ox, oy)
            data += [olat, olon, self.obs_radius]
            self.event('REROUTE_REQUEST %d reason=%s current=(%.8f,%.8f) obstacle=(%.8f,%.8f) r=%.1f '
                       '(LiDAR hit %.2f m + offset %.1f m)' % (rid, rr['reason'], cur[0], cur[1], olat, olon,
                                                               self.obs_radius, rng, self.obs_offset))
        else:
            self.event('REROUTE_REQUEST %d reason=%s current=(%.8f,%.8f) no obstacle found -> static-map-only '
                       'request (5 values)' % (rid, rr['reason'], cur[0], cur[1]))
        self.waiting_req = rid
        self.unsent_request = data
        self.flush_request()
        self.jetson_status('REROUTE_REQUEST_%d' % rid)
        self.goal_status('REROUTING request=%d' % self.core.n_reroutes)

    def flush_request(self):
        """A request published before a planner subscribes is lost: send it once one listens."""
        if self.unsent_request is None:
            return
        planners = self.req_pub.get_num_connections()
        if planners == 0:
            rospy.logwarn_throttle(5, '[guided_follower] reroute request %d waiting: nobody subscribes to '
                                      '/daga/reroute/request (MATLAB reroute server not running?)' % self.req_id)
            return
        self.req_pub.publish(Float64MultiArray(data=self.unsent_request))
        self.unsent_request = None

    def report_done(self, now):
        c = self.core
        info = c.result_info
        t = (now - self.t_engaged) if self.t_engaged else float('nan')
        if c.result == 'GOAL_REACHED':
            self.goal_status('GOAL_REACHED mission_id=%s dist=%s time=%.1fs reroutes=%d by=follower' %
                             (self.mission_id, info.get('dist', '?'), t, c.n_reroutes))
        elif c.result == 'GOAL_BLOCKED':
            self.goal_status('GOAL_BLOCKED mission_id=%s dist=%s time=%.1fs reroutes=%d' %
                             (self.mission_id, info.get('dist', '?'), t, c.n_reroutes))
        else:
            self.goal_status('FAILED mission_id=%s reason=%s time=%.1fs reroutes=%d' %
                             (self.mission_id, info.get('reason', '?'), t, c.n_reroutes))
        bar = '=' * 62
        rospy.logwarn('\n%s\n      %s  (DAGA mission %s, Jetson GUIDED follower)\n      %s\n'
                      '      DAGA reroutes : %d\n      rover now      : HOLD requested (not disarmed)\n%s',
                      bar, c.result, self.mission_id,
                      ' '.join('%s=%s' % kv for kv in sorted(info.items())), c.n_reroutes, bar)

    def check_conflicts(self, _evt):
        try:
            pubs, subs, _srvs = rosgraph.Master(rospy.get_name()).getSystemState()
        except Exception:
            return
        nodes = set()
        for _t, ns in pubs + subs:
            nodes.update(ns)
        found = sorted(n for n in nodes if n in self.conflicting)
        if found != self.conflict:
            if found:
                self.event('CONFLICT %s running: this node will NOT drive (they switch AUTO/GUIDED/HOLD and '
                           'upload missions). Use only one of the two launch files.' % ', '.join(found))
            elif self.conflict:
                self.event('CONFLICT cleared')
        self.conflict = found

    def announce_ready(self):
        while not rospy.is_shutdown():
            try:
                rospy.wait_for_service('/mavros/set_mode', timeout=5.0)
                break
            except rospy.ROSException:
                rospy.loginfo_throttle(30, '[guided_follower] waiting for MAVROS (/mavros/set_mode) ...')
        if rospy.is_shutdown():
            return
        self.init_status('JETSON_INITIAL_MISSION_READY')
        self.jetson_status('JETSON_REROUTE_READY')
        rospy.loginfo('[guided_follower] READY (Jetson GUIDED path follower; DAGA topics unchanged)')

    # ================================================================== loop
    def step(self):
        now = rospy.get_time()
        with self.lock:
            self.update_origin(now)
            self.process_pending(now)
            self.flush_request()
            pose, pose_age = self.current_pose(now)
            P, scan_age = self.current_scan(now)
            st = self.state
            guided = bool(st and st.connected and st.armed and st.mode == 'GUIDED')
            engaged = guided and not self.conflict
            if engaged and self.t_engaged is None and self.core.route is not None:
                self.t_engaged = now
            self.check_origin_consistency(now, pose)
            out = self.core.step(now, pose, pose_age, P, scan_age, engaged, self.speed_meas(now))
            for e in out.events:
                self.event(e)
            if out.reroute:
                if pose is not None and self.goal_ll is not None and self.origin is not None:
                    self.send_reroute_request(out.reroute, pose, now)
                else:
                    self.core.reroute_failed('no_pose_or_goal_for_request')
            if self.core.state == DONE and not self.done_reported and self.core.result:
                self.done_reported = True
                self.waiting_req = None
                self.report_done(now)
            if engaged or (self.publish_when_not_guided and st and st.connected):
                self.send(out.v, out.w)
            if out.hold and self.hold_at_end and st and st.mode == 'GUIDED':
                threading.Thread(target=self.set_mode, args=('HOLD',), daemon=True).start()
            d = self.core.diag
            if d.get('look_xy') is not None and engaged:
                pt = PointStamped()
                pt.header.stamp = rospy.Time.now()
                pt.header.frame_id = self.frame_id
                pt.point.x, pt.point.y = d['look_xy']
                self.look_pub.publish(pt)
            if now - self.last_status >= 1.0 / max(0.1, self.status_rate):
                self.last_status = now
                s = self.core.status()
                s.update(mode=st.mode if st else None, armed=bool(st and st.armed), engaged=engaged,
                         conflict=self.conflict, origin=self.origin_src,
                         pose_age=None if pose_age is None else round(pose_age, 3),
                         scan_age=None if scan_age is None else round(scan_age, 3),
                         scan_points=0 if P is None else int(len(P)), mission_id=self.mission_id,
                         waiting_reroute=self.waiting_req)
                s = dict((k, None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in s.items())
                self.status_pub.publish(String(data=json.dumps(s, sort_keys=True)))

    def run(self):
        r = rospy.Rate(self.rate)
        rospy.loginfo('[guided_follower] control loop %.0f Hz, pose_source=%s, origin_mode=%s',
                      self.rate, self.pose_source, self.origin_mode)
        while not rospy.is_shutdown():
            try:
                self.step()
            except Exception as e:      # never die silently: stop the rover and log
                rospy.logerr_throttle(2, '[guided_follower] step error: %r' % e)
                st = self.state
                if st and st.armed and st.mode == 'GUIDED':
                    self.send(0.0, 0.0)
            try:
                r.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == '__main__':
    GuidedFollowerNode().run()
