#!/usr/bin/env python3
"""
jackal_nav_supervisor.py - DAGA <-> move_base (DWA) supervisor for a Clearpath Jackal
(node "jackal_nav").

  MATLAB DAGA --/daga/initial/route, /daga/reroute/route--> this node
  this node  --~plan (nav_msgs/Path: the DAGA route in local ENU, from the rover up to the DWA
               target, refreshed while driving)--> move_base's DagaPathPlanner
             --~goal (latched: the end of the DAGA route) + move_base goal (the same point)--> move_base
  move_base: dwa_local_planner (the ONLY local planner) on the LiDAR costmap -> cmd_vel
             -> collision_monitor.py -> jackal_base_bridge.py -> /cmd_vel -> the Jackal's own
             wheel controller (through its twist_mux, where the joystick has priority)

NO PLANNING happens in this node: DAGA (MATLAB) is the only global planner and the only
replanner. The rules (waypoint progress, which part of the route DWA gets, waypoint skipped,
goal reached / stop beside a covered goal, stale pose, when to ask DAGA for a reroute) are in
daga_jackal/nav_supervisor.py.

All GPS / IMU / compass fusion stays on the Pixhawk (EKF3): this node only READS the MAVROS
local pose, odom, global position and state. The Pixhawk is a POSITION SENSOR here: it drives
no motor, nothing is uploaded to it, and this node never arms it and never selects a mode.

The operator's permission to drive is the ENABLE of jackal_base_bridge.py (~enable_topic, Bool,
default /jackal_base_bridge/enabled): joystick button, service or, in simulation, always on.
It takes the place of "armed + GUIDED" on a Pixhawk-driven rover: while it is off (or silent for
~enable_timeout_s) this node holds no move_base goal and its timers stand still, so it does not
ask DAGA for a reroute while the operator drives by hand.

DAGA v2.2 topics and payloads are UNCHANGED (MATLAB needs no change):
  sub /daga/initial/route    [mission_id, N, lat1, lon1, ..., latN, lonN]
  sub /daga/reroute/route    [request_id, N, lat1, lon1, ...]
  sub /daga/reroute/matlab_status   FAILED_<id> ends a reroute wait
  sub /daga/initial/goal_check      ALREADY_AT_GOAL_<id>_DIST_<d>
  pub /daga/initial/status   JETSON_INITIAL_MISSION_READY, INITIAL_RECEIVED_<id>_N_<n>,
                             INITIAL_UPLOADED_<id>_N_<n> (= route accepted; the name is kept
                             because MATLAB waits for it), INITIAL_UPLOAD_FAILED_<id>_...
  pub /daga/reroute/request  [id, lat, lon, goal_lat, goal_lon, obs_lat, obs_lon, obs_radius]
                             (5 values when no obstacle is found)
  pub /daga/reroute/jetson_status  JETSON_REROUTE_READY, REROUTE_REQUEST_<id>,
                             REROUTE_RECEIVED_<id>_N_<n>, REROUTE_ACTIVE_<id>, REROUTE_FAILED_<id>
Own topics (~ = /jackal_nav):
  ~goal_status (latched)  WAITING_ROUTE | EN_ROUTE ... | REROUTING request=k |
                          GOAL_REACHED mission_id= dist= time= reroutes= by=follower
                          [note=stopped_beside_blocked_goal] [skipped_wp=3+5] |
                          GOAL_BLOCKED ... | ALREADY_AT_GOAL ... | FAILED reason=...
  ~status (JSON text)     state, waypoint k/N, s, cross-track, blocked, move_base, ages, enabled ...
  ~events                 one line per event (also to ~events_mirror_topic if set)
  ~route (latched Path)   the whole DAGA route; ~plan (latched Path) the part DWA has now;
  ~goal (latched PoseStamped) the end of the DAGA route (the only goal the plugin accepts)
  ~drive (Bool, 10 Hz)    true while jackal_base_bridge.py may pass DWA commands to the Jackal

It refuses to drive while a node of the Pixhawk-rover stacks runs (~conflicting_nodes, for
example /guided_nav or /mavros_bridge of daga_guided_follower): one ROS master, one robot.
"""
import json
import math
import threading

import actionlib
import dynamic_reconfigure.client
import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatus
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64, Float64MultiArray, Header, String

from daga_jackal import geo
from daga_jackal.costgrid import CostGrid
from daga_jackal.nav_supervisor import DEFAULTS, DONE, REROUTE_WAIT, NavSupervisorCore

MAV_CMD_REQUEST_MESSAGE = 512
MSG_ID_GPS_GLOBAL_ORIGIN = 49
MB_DONE = {GoalStatus.SUCCEEDED: 'SUCCEEDED', GoalStatus.ABORTED: 'ABORTED', GoalStatus.PREEMPTED: 'PREEMPTED',
           GoalStatus.REJECTED: 'REJECTED', GoalStatus.RECALLED: 'PREEMPTED', GoalStatus.LOST: 'LOST'}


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


class JackalNavSupervisor(object):
    def __init__(self):
        rospy.init_node('jackal_nav')
        g = rospy.get_param
        params = dict((k, g('~' + k, v)) for k, v in DEFAULTS.items())
        self.core = NavSupervisorCore(params, log=lambda t: rospy.loginfo('[jackal_nav] %s', t))
        self.rate = float(params['rate'])

        # ---- node parameters ----
        self.pose_topic = g('~pose_topic', '/mavros/local_position/pose')
        self.odom_topic = g('~odom_topic', '/mavros/local_position/odom')
        self.fix_topic = g('~fix_topic', '/mavros/global_position/global')
        self.origin_topic = g('~origin_topic', '/mavros/global_position/gp_origin')
        self.origin_mode = g('~origin_mode', 'auto')             # auto | gp_origin | paired | fixed
        # lat/lon <-> EKF metres: ArduPilot's own conversion (default) or the WGS84 radii (see geo.py)
        self.latlon_model = geo.set_model(g('~latlon_model', 'ardupilot'))
        self.fix_vs_pose = None                                  # m, global fix against local pose
        self.t_latlon_check = None                               # when to report it after a mission
        self.origin_wait_s = float(g('~origin_wait_s', 3.0))
        self.route_origin_timeout_s = float(g('~route_origin_timeout_s', 15.0))
        self.request_origin = bool(g('~request_origin', True))
        self.delay_comp = bool(g('~delay_compensation', True))
        self.max_comp = float(g('~max_delay_comp_s', 0.25))
        self.fix_timeout = float(g('~fix_timeout_s', 1.0))
        self.obs_offset = float(g('~obstacle_center_offset_m', 1.0))
        self.obs_radius = float(g('~obstacle_radius_m', 1.0))
        self.conflicting = list(g('~conflicting_nodes', ['/daga_mission_manager', '/local_avoidance',
                                                         '/guided_follower', '/guided_nav', '/mavros_bridge',
                                                         '/sim_guided_starter']))
        self.enable_topic = g('~enable_topic', '/jackal_base_bridge/enabled')
        self.enable_timeout = float(g('~enable_timeout_s', 0.5))
        self.status_rate = float(g('~status_rate', 2.0))
        self.plan_frame = g('~plan_frame', 'map')
        self.goal_resend_s = float(g('~goal_resend_s', 1.0))
        self.plan_refresh_s = float(g('~plan_refresh_s', 2.0))    # same plan again at least this often
        self.ack_timeout_s = float(g('~plan_ack_timeout_s', 2.0))
        gs_mirror = g('~goal_status_mirror_topic', '')
        ev_mirror = g('~events_mirror_topic', '')

        # ---- runtime state ----
        self.lock = threading.RLock()
        self.pose_msg = self.pose_recv = None
        self.odom = self.odom_recv = None
        self.fix = self.fix_recv = None
        self.hdg = self.hdg_recv = None
        self.state = None
        self.enabled = False
        self.enabled_recv = None
        self.grid = self.grid_recv = None
        self.cmd = None
        self.cmd_recv = None
        self.coll_state = None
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
        self.done_reported = False
        # move_base goal bookkeeping
        self.phase = 'none'              # none | await_ack | sent
        self.t_phase = 0.0
        self.plan_stamp = None
        self.ack = None
        self.goal_id = 0
        self.mb_done = None
        self.last_goal_try = -1e9
        self.plan_key = None
        self.t_plan = -1e9
        # keep-out escape: the costmap's robot radius is made smaller for a moment (see the core)
        self.costmap_ns = g('~local_costmap_ns', '/move_base/local_costmap')
        self.normal_radius = g('~costmap_robot_radius_m', None)   # None: read from move_base
        self.escape_applied = False
        self.escape_busy = False
        # obstacle on the route: DWA's two distance weights are switched (see the core)
        self.dwa_ns = g('~dwa_ns', '/move_base/DWAPlannerROS')
        self.normal_bias = None                                   # read from move_base
        self.pass_applied = False
        self.pass_busy = False

        # ---- publishers ----
        self.init_status_pub = rospy.Publisher('/daga/initial/status', String, queue_size=10, latch=True)
        self.jetson_pub = rospy.Publisher('/daga/reroute/jetson_status', String, queue_size=10)
        self.req_pub = rospy.Publisher('/daga/reroute/request', Float64MultiArray, queue_size=1)
        self.goal_pub = rospy.Publisher('~goal_status', String, queue_size=5, latch=True)
        self.goal_mirror = rospy.Publisher(gs_mirror, String, queue_size=5, latch=True) if gs_mirror else None
        self.status_pub = rospy.Publisher('~status', String, queue_size=2)
        self.ev_pub = rospy.Publisher('~events', String, queue_size=20)
        self.ev_mirror = rospy.Publisher(ev_mirror, String, queue_size=20) if ev_mirror else None
        self.route_pub = rospy.Publisher('~route', Path, queue_size=1, latch=True)
        self.plan_pub = rospy.Publisher('~plan', Path, queue_size=1, latch=True)
        self.goal_pose_pub = rospy.Publisher('~goal', PoseStamped, queue_size=1, latch=True)
        self.drive_pub = rospy.Publisher('~drive', Bool, queue_size=1)

        self.cmd_srv = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)
        self.mb = actionlib.SimpleActionClient(g('~move_base_action', 'move_base'), MoveBaseAction)

        # ---- subscribers ----
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber(self.fix_topic, NavSatFix, self.fix_cb, queue_size=1)
        rospy.Subscriber(self.origin_topic, GeoPointStamped, self.origin_cb, queue_size=1)
        rospy.Subscriber('/mavros/global_position/compass_hdg', Float64, self.hdg_cb, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)
        rospy.Subscriber(self.enable_topic, Bool, self.enabled_cb, queue_size=5)
        rospy.Subscriber(g('~costmap_topic', '/move_base/local_costmap/costmap'), OccupancyGrid, self.grid_cb,
                         queue_size=1, buff_size=1 << 22)
        rospy.Subscriber(g('~plan_ack_topic', '/move_base/DagaPathPlanner/plan_ack'), Header, self.ack_cb,
                         queue_size=5)
        rospy.Subscriber(g('~cmd_topic', '/jackal_nav/cmd_vel_safe'), Twist, self.cmd_cb, queue_size=1)
        rospy.Subscriber(g('~collision_state_topic', '/collision_monitor/state'), String, self.coll_cb, queue_size=5)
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

    def odom_cb(self, m):
        self.odom, self.odom_recv = m, rospy.get_time()

    def fix_cb(self, m):
        if math.isfinite(m.latitude) and math.isfinite(m.longitude) and m.status.status >= 0:
            self.fix, self.fix_recv = m, rospy.get_time()

    def hdg_cb(self, m):
        self.hdg, self.hdg_recv = float(m.data), rospy.get_time()

    def state_cb(self, m):
        self.state = m

    def enabled_cb(self, m):
        self.enabled, self.enabled_recv = bool(m.data), rospy.get_time()

    def grid_cb(self, m):
        try:
            self.grid, self.grid_recv = CostGrid.from_msg(m), rospy.get_time()
        except ValueError as e:
            rospy.logwarn_throttle(10, '[jackal_nav] bad costmap message: %s' % e)

    def ack_cb(self, m):
        self.ack = m

    def cmd_cb(self, m):
        self.cmd, self.cmd_recv = (float(m.linear.x), float(m.angular.z)), rospy.get_time()

    def coll_cb(self, m):
        word = m.data.split(' ')[0]
        old = self.coll_state.split(' ')[0] if self.coll_state else None
        self.coll_state = m.data
        if word != old and (word in ('STOP', 'STALE') or old in ('STOP', 'STALE')):
            self.event('COLLISION_MONITOR %s' % m.data)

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
        if pose is None or self.fix is None or self.origin is None:
            return
        if now - self.fix_recv > 0.3:
            return
        e, n = geo.ll_to_enu(self.origin[0], self.origin[1], self.fix.latitude, self.fix.longitude)
        err = math.hypot(e - pose[0], n - pose[1])
        self.fix_vs_pose = err          # stays at a few cm when latlon_model is the Pixhawk's own
        if err > 1.0:
            self.mismatch_since = self.mismatch_since or now
            if now - self.mismatch_since > 3.0:
                rospy.logwarn_throttle(10, '[jackal_nav] local pose and global fix disagree by %.2f m '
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
        if self.pose_msg is None:
            return None, None
        q = self.pose_msg.pose.orientation
        yaw = geo.yaw_from_quaternion(q.x, q.y, q.z, q.w)
        p = self.pose_msg.pose.position
        x, y = p.x, p.y
        age = now - self.pose_recv
        if self.delay_comp:
            lat = now - self.pose_msg.header.stamp.to_sec()
            if 0.0 < lat <= self.max_comp:
                v = self.speed_meas(now) or 0.0
                w = 0.0
                if self.odom is not None and now - self.odom_recv < 0.5:
                    w = float(self.odom.twist.twist.angular.z)
                yaw_m = yaw + 0.5 * w * lat
                x += v * lat * math.cos(yaw_m)
                y += v * lat * math.sin(yaw_m)
                yaw = geo.wrap(yaw + w * lat)
        return (x, y, yaw), age

    # ================================================================== routes
    def initial_cb(self, m):
        mid, pts = parse_route(m.data)
        if mid is None:
            rospy.logerr('[jackal_nav] initial route payload too short')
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
        self.drop_goal()
        if self.load_route(pts, 'initial', mid):
            self.init_status('INITIAL_UPLOADED_%d_N_%d' % (mid, len(pts)))
            self.goal_status('EN_ROUTE mission_id=%d goal=%.7f,%.7f' % (mid, pts[-1][0], pts[-1][1]))
        else:
            self.init_status('INITIAL_UPLOAD_FAILED_%d' % mid)

    def make_path(self, xy, stamp):
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = self.plan_frame
        for x, y in xy:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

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
        self.route_pub.publish(self.make_path(route.xy[::2], rospy.Time.now()))
        self.goal_pose_pub.publish(self.goal_pose(route))
        return True

    def goal_pose(self, route):
        gx, gy = route.point_at(route.length)
        yaw = float(route.heading[-1])
        ps = PoseStamped()
        ps.header.frame_id = self.plan_frame
        ps.header.stamp = rospy.Time.now()
        ps.pose.position.x, ps.pose.position.y = gx, gy
        ps.pose.orientation.z = math.sin(0.5 * yaw)
        ps.pose.orientation.w = math.cos(0.5 * yaw)
        return ps

    def publish_plan(self, now):
        """Hand DWA the part of the DAGA route up to the current DWA target."""
        self.plan_stamp = rospy.Time.now()
        self.plan_pub.publish(self.make_path(self.core.plan_slice(), self.plan_stamp))
        self.plan_key, self.t_plan = self.core.target_key(), now

    def reroute_cb(self, m):
        rid, pts = parse_route(m.data)
        if rid is None:
            return
        with self.lock:
            if rid != self.req_id or self.waiting_req != rid:
                rospy.logwarn('[jackal_nav] ignoring reroute route id=%d (waiting for %s)', rid, self.waiting_req)
                return
            if pts is None:
                self.event('REROUTE %d payload invalid' % rid)
                return
            if self.origin is None:
                self.event('REROUTE %d received but no EKF origin' % rid)
                return
            self.jetson_status('REROUTE_RECEIVED_%d_N_%d' % (rid, len(pts)))
            n_rr = self.core.n_reroutes
            self.drop_goal()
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
            self.drop_goal()
        self.goal_status('ALREADY_AT_GOAL mission_id=%s dist=%sm' % (mid, dist))

    # ================================================================== move_base goal (no planning)
    def mb_state(self):
        if self.phase == 'none':
            return 'NONE'
        if self.phase == 'await_ack':
            return 'PENDING'
        if self.mb_done is None:
            return 'ACTIVE'
        return MB_DONE.get(self.mb_done, 'LOST')

    def drop_goal(self):
        """Cancel the move_base goal (if any) and forget it."""
        if self.phase == 'sent' and self.mb_done is None:
            try:
                self.mb.cancel_goal()
            except Exception as e:       # action server gone: nothing to cancel
                rospy.logdebug('cancel failed: %s', e)
        self.goal_id += 1                # results of older goals are ignored
        self.phase = 'none'
        self.mb_done = None

    def done_cb(self, gid, status):
        if gid == self.goal_id:
            self.mb_done = status

    def service_goal(self, want, now, seen):
        """Keep a move_base goal alive while the supervisor wants to drive.
        seen: the move_base state the core was given in this cycle."""
        if not want:
            if self.phase != 'none':
                self.drop_goal()
            return
        if self.phase == 'sent' and seen not in ('NONE', 'PENDING', 'ACTIVE'):
            self.phase = 'none'          # the core has seen this result
            self.mb_done = None
        if self.phase == 'sent' and not self.mb.wait_for_server(rospy.Duration(0.01)):
            self.event('MOVE_BASE not reachable: goal dropped, rover stopped until it is back')
            self.drop_goal()
            return
        if self.phase == 'none':
            if now - self.last_goal_try < self.goal_resend_s:
                return
            self.last_goal_try = now
            if not self.mb.wait_for_server(rospy.Duration(0.01)):
                rospy.logwarn_throttle(5, '[jackal_nav] move_base action server not available yet')
                return
            self.ack = None
            self.goal_pose_pub.publish(self.goal_pose(self.core.route))
            self.publish_plan(now)
            self.phase, self.t_phase = 'await_ack', now
        elif self.phase == 'await_ack':
            a = self.ack
            if a is not None and a.stamp == self.plan_stamp:
                if not a.frame_id.startswith('OK'):
                    rospy.logerr_throttle(5, '[jackal_nav] DagaPathPlanner refused the route: %s' % a.frame_id)
                    self.phase = 'none'
                    return
                goal = MoveBaseGoal()
                goal.target_pose = self.goal_pose(self.core.route)
                self.goal_id += 1
                gid = self.goal_id
                self.mb_done = None
                self.mb.send_goal(goal, done_cb=lambda status, _res, gid=gid: self.done_cb(gid, status))
                self.phase = 'sent'
            elif now - self.t_phase > self.ack_timeout_s:
                rospy.logwarn_throttle(5, '[jackal_nav] no plan acknowledgement from DagaPathPlanner '
                                          '(is move_base running with base_global_planner = '
                                          'daga_jackal/DagaPathPlanner?)')
                self.phase = 'none'
        elif self.phase == 'sent':
            # the DWA target moved on (or it is time to repeat the plan): move_base picks the new
            # part of the route up at planner_frequency, without stopping
            if self.core.target_key() != self.plan_key or now - self.t_plan >= self.plan_refresh_s:
                self.publish_plan(now)

    # ================================================================== outputs
    def init_status(self, text):
        self.init_status_pub.publish(String(data=text))
        rospy.loginfo('[jackal_nav] /daga/initial/status %s', text)

    def jetson_status(self, text):
        self.jetson_pub.publish(String(data=text))
        rospy.loginfo('[jackal_nav] /daga/reroute/jetson_status %s', text)

    def goal_status(self, text):
        self.goal_pub.publish(String(data=text))
        if self.goal_mirror:
            self.goal_mirror.publish(String(data=text))
        rospy.loginfo('[jackal_nav] goal_status %s', text)

    def event(self, text):
        rospy.logwarn('[jackal_nav] %s', text)
        self.ev_pub.publish(String(data=text))
        if self.ev_mirror:
            self.ev_mirror.publish(String(data='NAV ' + text))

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
            dx, dy = b[0] - pose[0], b[1] - pose[1]
            rng = math.hypot(dx, dy)
            k = (rng + self.obs_offset) / rng if rng > 1e-3 else 1.0
            ox, oy = pose[0] + dx * k, pose[1] + dy * k
            olat, olon = geo.enu_to_ll(self.origin[0], self.origin[1], ox, oy)
            data += [olat, olon, self.obs_radius]
            self.event('REROUTE_REQUEST %d reason=%s current=(%.8f,%.8f) obstacle=(%.8f,%.8f) r=%.1f '
                       '(costmap obstacle %.2f m away + offset %.1f m)' % (rid, rr['reason'], cur[0], cur[1], olat,
                                                                          olon, self.obs_radius, rng,
                                                                          self.obs_offset))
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
        if self.req_pub.get_num_connections() == 0:
            rospy.logwarn_throttle(5, '[jackal_nav] reroute request %d waiting: nobody subscribes to '
                                      '/daga/reroute/request (MATLAB reroute server not running?)' % self.req_id)
            return
        self.req_pub.publish(Float64MultiArray(data=self.unsent_request))
        self.unsent_request = None

    def report_done(self, now):
        c = self.core
        info = c.result_info
        t = (now - self.t_engaged) if self.t_engaged else float('nan')
        if c.result == 'GOAL_REACHED':
            extra = ''
            if info.get('by') == 'beside_blocked_goal':
                extra += ' note=stopped_beside_blocked_goal'
            if info.get('skipped_wp'):
                extra += ' skipped_wp=%s' % info['skipped_wp']
            self.goal_status('GOAL_REACHED mission_id=%s dist=%s time=%.1fs reroutes=%d by=follower%s' %
                             (self.mission_id, info.get('dist', '?'), t, c.n_reroutes, extra))
        elif c.result == 'GOAL_BLOCKED':
            self.goal_status('GOAL_BLOCKED mission_id=%s dist=%s time=%.1fs reroutes=%d' %
                             (self.mission_id, info.get('dist', '?'), t, c.n_reroutes))
        else:
            self.goal_status('FAILED mission_id=%s reason=%s time=%.1fs reroutes=%d' %
                             (self.mission_id, info.get('reason', '?'), t, c.n_reroutes))
        bar = '=' * 62
        rospy.logwarn('\n%s\n      %s  (DAGA mission %s, Jackal: DAGA route + DWA)\n      %s\n'
                      '      DAGA reroutes : %d\n      robot now      : stopped; the enable goes off (latch mode)\n%s',
                      bar, c.result, self.mission_id,
                      ' '.join('%s=%s' % kv for kv in sorted(info.items())), c.n_reroutes, bar)

    def set_costmap_radius(self, escape):
        """Keep-out escape (decided in the core): DWA cannot move a rover whose centre is inside
        a keep-out band. The local costmap's robot radius goes down to escape_radius_m (still
        more than the circle round the body; the collision monitor is untouched) until the
        rover is out, then back. Every motion still comes from DWA."""
        try:
            if self.normal_radius is None:
                self.normal_radius = float(rospy.get_param(self.costmap_ns + '/robot_radius'))
            r = float(self.core.p['escape_radius_m']) if escape else float(self.normal_radius)
            if escape and r >= self.normal_radius:
                self.escape_applied = escape
                return
            client = dynamic_reconfigure.client.Client(self.costmap_ns, timeout=2.0)
            client.update_configuration({'robot_radius': r})
            client.close()
            self.escape_applied = escape
            self.event('COSTMAP robot_radius %.2f m (%s)' % (r, 'keep-out escape' if escape else 'normal'))
        except Exception as e:
            rospy.logwarn_throttle(5, '[jackal_nav] could not set the costmap radius: %r' % e)
        finally:
            self.escape_busy = False

    def set_dwa_bias(self, pass_mode):
        """Obstacle ON the route (decided in the core): stock DWA only leaves the route line to go
        round something when its goal weight is above its path weight; on a free route that same
        setting lets it drive beside the line. So the two weights of dwa_local_planner are
        switched: pass_path_bias / pass_goal_bias while an obstacle sits on the route ahead, the
        values of dwa_local_planner.yaml otherwise. DWA itself is not changed and still picks
        every trajectory."""
        try:
            if self.normal_bias is None:
                self.normal_bias = (float(rospy.get_param(self.dwa_ns + '/path_distance_bias')),
                                    float(rospy.get_param(self.dwa_ns + '/goal_distance_bias')))
            pb, gb = (float(self.core.p['pass_path_bias']), float(self.core.p['pass_goal_bias'])) \
                if pass_mode else self.normal_bias
            client = dynamic_reconfigure.client.Client(self.dwa_ns, timeout=2.0)
            client.update_configuration({'path_distance_bias': pb, 'goal_distance_bias': gb})
            client.close()
            self.pass_applied = pass_mode
            self.event('DWA_WEIGHTS path %.0f / goal %.0f (%s)' % (
                pb, gb, 'obstacle or wall corner on the route line: go round it' if pass_mode else 'route clear: normal'))
        except Exception as e:
            rospy.logwarn_throttle(5, '[jackal_nav] could not set the DWA weights: %r' % e)
        finally:
            self.pass_busy = False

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
                self.event('CONFLICT %s running: this node will NOT drive (they belong to another stack). '
                           'Use only one launch file.' % ', '.join(found))
            elif self.conflict:
                self.event('CONFLICT cleared')
        self.conflict = found

    def announce_ready(self):
        while not rospy.is_shutdown():
            try:
                rospy.wait_for_service('/mavros/cmd/command', timeout=5.0)
                break
            except rospy.ROSException:
                rospy.loginfo_throttle(30, '[jackal_nav] waiting for MAVROS (/mavros/cmd/command) ...')
        if rospy.is_shutdown():
            return
        self.init_status('JETSON_INITIAL_MISSION_READY')
        self.jetson_status('JETSON_REROUTE_READY')
        rospy.loginfo('[jackal_nav] READY (DAGA route -> move_base DWA; DAGA topics unchanged)')

    # ================================================================== loop
    def step(self):
        now = rospy.get_time()
        with self.lock:
            self.update_origin(now)
            self.process_pending(now)
            self.flush_request()
            pose, pose_age = self.current_pose(now)
            st = self.state
            enabled = bool(self.enabled and self.enabled_recv is not None
                           and now - self.enabled_recv <= self.enable_timeout)
            engaged = bool(st and st.connected) and enabled and not self.conflict
            if engaged and self.t_engaged is None and self.core.route is not None:
                self.t_engaged = now
            self.check_origin_consistency(now, pose)
            grid_age = None if self.grid_recv is None else now - self.grid_recv
            cmd = None if self.cmd is None else (self.cmd[0], self.cmd[1], now - self.cmd_recv)
            mb = self.mb_state()
            out = self.core.step(now, pose, pose_age, engaged, self.grid, grid_age, mb, cmd)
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
                self.t_latlon_check = now + 3.0
            if self.t_latlon_check is not None and now >= self.t_latlon_check:
                # the rover stands: no timing error between the two messages. With the right
                # latlon_model this stays at centimetres however far the rover is from the origin.
                self.t_latlon_check = None
                if self.fix_vs_pose is not None and pose is not None:
                    self.event('LATLON_CHECK model=%s: standing %.1f m from the EKF origin, the Pixhawk GPS fix '
                               'and its local pose agree within %.2f m' %
                               (self.latlon_model, math.hypot(pose[0], pose[1]), self.fix_vs_pose))
            self.service_goal(out.want_goal, now, mb)
            self.drive_pub.publish(Bool(data=bool(out.drive)))
            want_escape = bool(self.core.escape) and self.core.state not in (DONE,)
            if want_escape != self.escape_applied and not self.escape_busy:
                self.escape_busy = True
                threading.Thread(target=self.set_costmap_radius, args=(want_escape,), daemon=True).start()
            want_pass = bool(self.core.pass_mode) and self.core.state not in (DONE,)
            if want_pass != self.pass_applied and not self.pass_busy:
                self.pass_busy = True
                threading.Thread(target=self.set_dwa_bias, args=(want_pass,), daemon=True).start()
            if now - self.last_status >= 1.0 / max(0.1, self.status_rate):
                self.last_status = now
                s = self.core.status()
                s.update(enabled=enabled, fcu_connected=bool(st and st.connected),
                         fcu_mode=st.mode if st else None, engaged=engaged,
                         conflict=self.conflict, origin=self.origin_src, drive=bool(out.drive),
                         pose_age=None if pose_age is None else round(pose_age, 3),
                         costmap_age=None if grid_age is None else round(grid_age, 3),
                         latlon_model=self.latlon_model,
                         fix_vs_pose_m=None if self.fix_vs_pose is None else round(self.fix_vs_pose, 3),
                         move_base=self.phase, collision=self.coll_state, mission_id=self.mission_id,
                         waiting_reroute=self.waiting_req,
                         v_cmd=None if cmd is None else round(cmd[0], 3),
                         w_cmd=None if cmd is None else round(cmd[1], 3))
                s = dict((k, None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in s.items())
                self.status_pub.publish(String(data=json.dumps(s, sort_keys=True)))

    def run(self):
        r = rospy.Rate(self.rate)
        rospy.loginfo('[jackal_nav] supervisor loop %.0f Hz, origin_mode=%s, plan frame %s, latlon_model=%s',
                      self.rate, self.origin_mode, self.plan_frame, self.latlon_model)
        while not rospy.is_shutdown():
            try:
                self.step()
            except Exception as e:      # never die silently: stop the robot and log
                rospy.logerr_throttle(2, '[jackal_nav] step error: %r' % e)
                self.drive_pub.publish(Bool(data=False))
            try:
                r.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == '__main__':
    JackalNavSupervisor().run()
