#!/usr/bin/env python3
"""
offline_glue_check.py - TEST TOOL ONLY. Not part of the navigation stack, never launched.

Runs the three Python nodes of the stack (jackal_nav_supervisor, collision_monitor,
jackal_base_bridge) in ONE process against a FAKE rospy / actionlib: no roscore, no
launch, no Gazebo. It checks the wiring only: DAGA topics, EKF origin, plan + acknowledgement +
goal handshake, the reroute request payload, the operator's enable (nothing moves before it, it
goes off at the end, the operator driving by hand pauses the mission without a reroute), the
command sent to the Jackal's /cmd_vel, and that nothing is ever sent to the Pixhawk.
TF is NOT faked: the package's own tf_lite.py runs here, on the fake topics /tf and /tf_static
(the LiDAR mount comes in on /tf_static, as from the launch file's static publisher).
Case "realtf" is the real robot's TF mode (map_to_odom): a stand-in for the Jackal's own EKF
sends a DRIFTING odom -> base_link, and map -> odom from the bridge must make
map -> base_link equal to the Pixhawk pose all the same.

move_base + DWA + the costmap are C++ ROS nodes and cannot run here. A crude stand-in inside
this file drives along the plan it was given and stops in front of anything (it never steers
around an obstacle). It exists only so that the Python nodes have something to talk to.
The reroute answer is a fixed hand-written route, not DAGA. Nothing here is a navigation result.

    python3 test/offline_glue_check.py            # all six cases
    python3 test/offline_glue_check.py wall       # one case: free | side | wall | goalbox | teleop | realtf

Needs the ROS message packages on the Python path (source /opt/ros/noetic/setup.bash).
"""
import importlib.util
import json
import math
import os
import subprocess
import sys
import types

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASES = ('free', 'side', 'wall', 'goalbox', 'teleop', 'realtf')
if len(sys.argv) < 2 or sys.argv[1] == 'all':
    bad = 0
    for case in CASES:
        bad += subprocess.call([sys.executable, os.path.abspath(__file__), case]) != 0
    print('GLUE CHECK: %d of %d cases passed' % (len(CASES) - bad, len(CASES)))
    sys.exit(1 if bad else 0)
SCEN = sys.argv[1]
if SCEN not in CASES:
    sys.exit('unknown case %r, use one of %s' % (SCEN, ', '.join(CASES)))
sys.path.insert(0, os.path.join(PKG, 'src'))

clock = {'t': 1000.0, 'shutdown': False, 'node': 'x', 'hooks': []}
pubs, subs, log = {}, {}, []


def resolve(name):
    if name.startswith('~'):
        return '/' + clock['node'] + '/' + name[1:]
    return name if name.startswith('/') else '/' + name


PARAMS = {}


class FakePub(object):
    def __init__(self, topic, typ, queue_size=1, latch=False):
        self.topic, self.msgs = resolve(topic), []
        self.resolved_name = self.topic
        pubs[self.topic] = self

    def publish(self, m):
        self.msgs.append(m)
        for cb in list(subs.get(self.topic, [])):
            cb(m)

    def get_num_connections(self):
        return len(subs.get(self.topic, []))


def Subscriber(topic, typ, cb, queue_size=1, buff_size=0):
    subs.setdefault(resolve(topic), []).append(cb)


class FakeTime(object):
    @staticmethod
    def now():
        import genpy
        return genpy.Time.from_sec(clock['t'])

    @staticmethod
    def from_sec(s):
        import genpy
        return genpy.Time.from_sec(s)

    def __new__(cls, *a):
        import genpy
        return genpy.Time(*a)


class Rate(object):
    def __init__(self, hz):
        self.dt = 1.0 / hz

    def sleep(self):
        clock['t'] += self.dt
        for h in clock['hooks']:
            h()


class SrvProxy(object):
    calls = []

    def __init__(self, name, typ):
        self.name = name

    def __call__(self, *a, **k):
        SrvProxy.calls.append((self.name, k.get('custom_mode', k.get('command'))))
        return types.SimpleNamespace(mode_sent=True, success=True)


services = {}


def Service(name, typ, cb):
    services[resolve(name)] = cb


def mk(level):
    def f(msg, *a):
        log.append((level, msg % a if a else msg))
    return f


def throttled(level):
    def f(_period, msg, *a):
        log.append((level, msg % a if a else msg))
    return f


import genpy
rospy = types.ModuleType('rospy')
rospy.init_node = lambda name, **k: clock.__setitem__('node', name)
rospy.get_param = lambda name, default=None: PARAMS.get(resolve(name), default)
rospy.get_time = lambda: clock['t']
rospy.get_name = lambda: '/' + clock['node']
rospy.Publisher, rospy.Subscriber, rospy.Rate, rospy.ServiceProxy = FakePub, Subscriber, Rate, SrvProxy
rospy.Service = Service
rospy.Time, rospy.Duration = FakeTime, genpy.Duration
rospy.Timer = lambda d, cb: None
rospy.is_shutdown = lambda: clock['shutdown']
rospy.wait_for_service = lambda *a, **k: None
rospy.spin = lambda: None
for lv in ('loginfo', 'logwarn', 'logerr', 'logdebug'):
    setattr(rospy, lv, mk(lv))
for lv in ('loginfo_throttle', 'logwarn_throttle', 'logerr_throttle'):
    setattr(rospy, lv, throttled(lv))


class ROSException(Exception):
    pass


rospy.ROSException = rospy.ServiceException = rospy.ROSInterruptException = ROSException
sys.modules['rospy'] = rospy

# ---- fake actionlib (the move_base stand-in lives below) ----
mb = dict(goal=None, done_cb=None, cancelled=0, goals=0)
actionlib = types.ModuleType('actionlib')


class SimpleActionClient(object):
    def __init__(self, name, typ):
        pass

    def wait_for_server(self, d=None):
        return True

    def send_goal(self, goal, done_cb=None):
        mb['goal'], mb['done_cb'] = goal, done_cb
        mb['goals'] += 1

    def cancel_goal(self):
        mb['goal'], mb['done_cb'] = None, None
        mb['cancelled'] += 1


actionlib.SimpleActionClient = SimpleActionClient
sys.modules['actionlib'] = actionlib

# ---- fake dynamic_reconfigure (the node sets move_base parameters with it: costmap radius,
#      DWA weights); the calls are only recorded here ----
dynrec_calls = []


class DynClient(object):
    def __init__(self, ns, timeout=None):
        self.ns = ns

    def update_configuration(self, cfg):
        dynrec_calls.append((self.ns, dict(cfg)))
        return cfg

    def close(self):
        pass


dynrec = types.ModuleType('dynamic_reconfigure')
dynrec.client = types.ModuleType('dynamic_reconfigure.client')
dynrec.client.Client = DynClient
sys.modules['dynamic_reconfigure'] = dynrec
sys.modules['dynamic_reconfigure.client'] = dynrec.client

# ---- TF: not faked. daga_jackal/tf_lite.py publishes and subscribes through the fake rospy above ----

from actionlib_msgs.msg import GoalStatus                                        # noqa: E402
from geographic_msgs.msg import GeoPointStamped                                  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist               # noqa: E402
from mavros_msgs.msg import State                                                # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry                                 # noqa: E402
from sensor_msgs.msg import LaserScan, NavSatFix                                 # noqa: E402
from std_msgs.msg import Float64MultiArray, Header, String                       # noqa: E402
from tf2_msgs.msg import TFMessage                                               # noqa: E402

from daga_jackal import geo                                             # noqa: E402
from daga_jackal.costgrid import CostGrid, inflate                      # noqa: E402
from daga_jackal.simworld import Rover, World                           # noqa: E402


def load(script):
    spec = importlib.util.spec_from_file_location(script, PKG + '/scripts/' + script + '.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


import yaml                                                                      # noqa: E402
for node, files in (('jackal_nav', ['jackal_nav.yaml']),
                    ('collision_monitor', ['collision_monitor.yaml', 'footprint.yaml']),
                    ('jackal_base_bridge', ['base_bridge.yaml'])):
    for f in files:
        for k, v in yaml.safe_load(open(PKG + '/config/nav/' + f)).items():
            PARAMS['/%s/%s' % (node, k)] = v
PARAMS['/jackal_nav/goal_status_mirror_topic'] = '/jackal_sim/goal_status'

ORIGIN = (23.876776053, 90.320386733)         # map 1 reference cell (49,11) since 2026-12-16 21:17
# the Pixhawk is a position sensor: connected, never armed, whatever mode it is in
world = dict(mode='MANUAL', armed=False, w=World(), rover=Rover(0.0, 0.0, math.radians(90.0)), plan=None)
assert PARAMS['/jackal_base_bridge/enable_mode'] == 'latch'          # the real robot's default is what is checked
if SCEN == 'realtf':
    PARAMS['/jackal_base_bridge/tf_mode'] = 'map_to_odom'            # what jackal_nav.launch sets on the real Jackal
sup = load('jackal_nav_supervisor').JackalNavSupervisor()
mon = load('collision_monitor').CollisionMonitorNode()
bridge = load('jackal_base_bridge').JackalBaseBridge()
T0 = clock['t']


def tf_msg(parent, child, x, y, z, yaw, stamp=None):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.header.stamp = stamp if stamp is not None else FakeTime.now()
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return TFMessage([t])


# the LiDAR mount, as the launch file's static_transform_publisher sends it (latched, once)
for cb in list(subs.get('/tf_static', [])):
    cb(tf_msg('base_link', 'laser_link', 0.12, 0.0, 0.23, 0.0))
# case realtf: the Jackal's own EKF (wheels + IMU). It starts at zero in its own odom frame and
# drifts: 2 % too long, turning a little too little. Stand-in, harness only.
jackal_ekf = dict(x=0.0, y=0.0, yaw=0.0)
tf_err = dict(pos=0.0, yaw=0.0, n=0)


def pub(topic, m):
    for cb in list(subs.get(topic, [])):
        cb(m)


# ---- move_base + DWA STAND-IN (harness only; the real ones are ROS C++ nodes) ----
def plan_cb(m):
    world['plan'] = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])
    pub('/move_base/DagaPathPlanner/plan_ack', Header(stamp=m.header.stamp, frame_id='OK_N_%d' % len(m.poses)))


subs.setdefault('/jackal_nav/plan', []).append(plan_cb)
scan_pts_world = {'P': np.zeros((0, 2))}
stand_in = dict(fail_since=None)


def fake_move_base():
    if mb['goal'] is None or world['plan'] is None:
        return
    r = world['rover']
    P = world['plan']
    d = np.hypot(P[:, 0] - r.x, P[:, 1] - r.y)
    i = int(np.argmin(d))
    j = min(len(P) - 1, i + 8)
    if math.hypot(P[-1, 0] - r.x, P[-1, 1] - r.y) < 0.25:
        cb = mb['done_cb']
        mb['goal'] = None
        if cb:
            cb(GoalStatus.SUCCEEDED, None)
        return
    a = geo.wrap(math.atan2(P[j, 1] - r.y, P[j, 0] - r.x) - r.yaw)
    v, w = (0.0, 0.8 * np.sign(a)) if abs(a) > 0.8 else (0.45, 1.5 * a)
    W = scan_pts_world['P']
    if len(W):                                       # stop 0.9 m in front of anything on the way
        c, s = math.cos(r.yaw), math.sin(r.yaw)
        fx = c * (W[:, 0] - r.x) + s * (W[:, 1] - r.y)
        fy = -s * (W[:, 0] - r.x) + c * (W[:, 1] - r.y)
        if np.any((fx > 0) & (fx < 1.3) & (np.abs(fy) < 0.45)) and v > 0:
            v, w = 0.0, 0.0
    tw = Twist()
    tw.linear.x, tw.angular.z = v, w
    if v == 0.0 and w == 0.0:
        stand_in['fail_since'] = stand_in['fail_since'] or clock['t']
        if clock['t'] - stand_in['fail_since'] > 8.0:          # like controller_patience + recovery
            cb = mb['done_cb']
            mb['goal'] = None
            stand_in['fail_since'] = None
            if cb:
                cb(GoalStatus.ABORTED, None)
            return
    else:
        stand_in['fail_since'] = None
    pub('/jackal_nav/cmd_vel_raw', tw)


# ---- fake Pixhawk / MAVROS / LiDAR / costmap ----
k = {'n': 0}
requests, jetson, init_status, goal_status = [], [], [], []
subs.setdefault('/daga/reroute/request', []).append(lambda m: requests.append((clock['t'], list(m.data))))
subs.setdefault('/daga/reroute/jetson_status', []).append(lambda m: jetson.append(m.data))
subs.setdefault('/daga/initial/status', []).append(lambda m: init_status.append(m.data))
subs.setdefault('/jackal_nav/goal_status', []).append(lambda m: goal_status.append(m.data))
min_clear = {'d': float('inf')}
cmd_log = []                                    # (time, v, w) of everything sent to the Jackal's /cmd_vel
subs.setdefault('/cmd_vel', []).append(lambda m: cmd_log.append((clock['t'], m.linear.x, m.angular.z, m)))
JACKAL_CMD_TIMEOUT = 0.25                       # its wheel controller stops this long after the last command
TELEOP = (14.0, 17.0)                           # case "teleop": the operator drives by hand in this time
moved_before_enable = {'d': 0.0}


def tick():
    """Called by the bridge's Rate.sleep(): 20 Hz."""
    k['n'] += 1
    dt = 0.05
    r = world['rover']
    v = w = 0.0
    if cmd_log and clock['t'] - cmd_log[-1][0] <= JACKAL_CMD_TIMEOUT:
        v, w = cmd_log[-1][1], cmd_log[-1][2]
    t_rel = clock['t'] - T0
    if SCEN == 'teleop' and TELEOP[0] <= t_rel < TELEOP[1]:
        # the joystick has priority in the Jackal's twist_mux: the robot does what the operator says
        tw = Twist()
        tw.linear.x = 0.2
        pub('/bluetooth_teleop/cmd_vel', tw)
        v, w = 0.2, 0.0
    if not flags.get('started'):
        moved_before_enable['d'] = max(moved_before_enable['d'], math.hypot(r.x, r.y))
    r.step(v, w, dt)
    e = jackal_ekf
    e['x'] += 1.02 * r.v * dt * math.cos(e['yaw'])
    e['y'] += 1.02 * r.v * dt * math.sin(e['yaw'])
    e['yaw'] += 0.98 * r.w * dt + 0.0005
    min_clear['d'] = min(min_clear['d'], world['w'].min_body_distance(r.x, r.y, r.yaw))
    st = State(connected=True, armed=world['armed'], mode=world['mode'])
    pub('/mavros/state', st)
    if k['n'] % 2:
        return
    now = FakeTime.now()
    p = PoseStamped()
    p.header.stamp, p.header.frame_id = now, 'map'
    p.pose.position.x, p.pose.position.y = r.x, r.y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(r.yaw / 2), math.cos(r.yaw / 2)
    if SCEN == 'realtf':
        pub('/tf', tf_msg('odom', 'base_link', e['x'], e['y'], 0.0, e['yaw'], now))      # the Jackal's EKF
    pub('/mavros/local_position/pose', p)
    if SCEN == 'realtf' and pubs['/tf'].msgs:
        # by hand, without tf_lite: map -> odom (from the bridge) * odom -> base_link (Jackal EKF)
        mo = pubs['/tf'].msgs[-1].transforms[0]
        th = 2.0 * math.atan2(mo.transform.rotation.z, mo.transform.rotation.w)
        bx = mo.transform.translation.x + math.cos(th) * e['x'] - math.sin(th) * e['y']
        by = mo.transform.translation.y + math.sin(th) * e['x'] + math.cos(th) * e['y']
        tf_err['pos'] = max(tf_err['pos'], math.hypot(bx - r.x, by - r.y))
        tf_err['yaw'] = max(tf_err['yaw'], abs(geo.wrap(th + e['yaw'] - r.yaw)))
        tf_err['n'] += 1
    o = Odometry()
    o.header = p.header
    o.twist.twist.linear.x, o.twist.twist.angular.z = r.v, r.w
    pub('/mavros/local_position/odom', o)
    f = NavSatFix()
    f.latitude, f.longitude = geo.enu_to_ll_ap(ORIGIN[0], ORIGIN[1], r.x, r.y)     # a Pixhawk: ArduPilot's conversion
    pub('/mavros/global_position/global', f)
    g = GeoPointStamped()
    g.position.latitude, g.position.longitude = ORIGIN
    pub('/mavros/global_position/gp_origin', g)
    # LiDAR
    n = 720
    ang = -math.pi + 2 * math.pi * np.arange(n) / n
    ox, oy = r.x + 0.12 * math.cos(r.yaw), r.y + 0.12 * math.sin(r.yaw)
    rg = world['w'].raycast(ox, oy, ang + r.yaw, 8.0)
    s = LaserScan()
    s.header.frame_id, s.header.stamp = 'laser_link', now
    s.angle_min, s.angle_increment, s.range_min, s.range_max = -math.pi, 2 * math.pi / n, 0.2, 25.0
    s.ranges = rg.tolist()
    pub('/scan_nav', s)
    ok = np.isfinite(rg) & (rg < 5.0)
    W = np.stack((ox + rg[ok] * np.cos(ang[ok] + r.yaw), oy + rg[ok] * np.sin(ang[ok] + r.yaw)), axis=1)
    scan_pts_world['P'] = W
    # costmap, 8 x 8 m, 0.05 m, like costmap_2d publishes it: lethal cells where the scan hits
    # within obstacle_range (3 m), the 0.55 m keep-out band and the inflation up to 1.0 m
    # (the supervisor of v0.3.0 reads these costs). About 3 Hz.
    if k['n'] % 6 == 0:
        m = OccupancyGrid()
        # the costmap's frame: odom in the simulation, map in the real robot's TF mode (the launch file)
        m.header.frame_id, m.header.stamp = ('map' if SCEN == 'realtf' else 'odom'), now
        m.info.resolution, m.info.width, m.info.height = 0.05, 160, 160
        m.info.origin.position.x, m.info.origin.position.y = r.x - 4.0, r.y - 4.0
        a = np.zeros((160, 160), dtype=np.int16)
        near = W[np.hypot(W[:, 0] - ox, W[:, 1] - oy) <= 3.0] if len(W) else W
        if len(near):
            ix = np.floor((near[:, 0] - (r.x - 4.0)) / 0.05).astype(int)
            iy = np.floor((near[:, 1] - (r.y - 4.0)) / 0.05).astype(int)
            q = (ix >= 0) & (ix < 160) & (iy >= 0) & (iy < 160)
            a[iy[q], ix[q]] = 100
            a = inflate(CostGrid(a, 160, 160, 0.05, r.x - 4.0, r.y - 4.0), 0.55, 1.0).a
        m.data = np.asarray(a, dtype=np.int8).ravel().tolist()
        pub('/move_base/local_costmap/costmap', m)
    fake_move_base()
    sup.step()
    scenario_step()


clock['hooks'].append(tick)

# ---- scenarios: route north 12 m then east 8 m ----
ROUTE = [(0.0, 0.0), (0.0, 12.0), (8.0, 12.0)]


def ll(e, n):
    return geo.enu_to_ll(ORIGIN[0], ORIGIN[1], e, n)


def route_msg(rid, pts):
    d = [float(rid), float(len(pts))]
    for e, n in pts:
        d += list(ll(e, n))
    return Float64MultiArray(data=d)


if SCEN == 'wall':
    world['w'].add_box(0.0, 6.0, 4.0, 0.15, 0.0)             # 8 m wall across the route
elif SCEN == 'goalbox':
    world['w'].add_box(8.0, 12.0, 0.3, 0.3, 0.0)
elif SCEN == 'side':
    world['w'].add_box(1.2, 6.0, 0.3, 0.3, 0.0)              # box 1.2 m beside the route: no reroute
flags = dict(route=False, started=False, answered=0)


def scenario_step():
    t = clock['t'] - T0
    if not flags['route'] and t > 2.0:
        flags['route'] = True
        pub('/daga/initial/route', route_msg(7, ROUTE))
    if flags['route'] and not flags['started'] and any(s.startswith('INITIAL_UPLOADED') for s in init_status) and t > 4.0:
        flags['started'] = True                                # the operator enables (service; a joystick button does the same)
        flags['enable_answer'] = services['/jackal_base_bridge/set_enable'](types.SimpleNamespace(data=True))
    if SCEN == 'teleop' and not flags.get('again') and t > TELEOP[1] + 5.0:
        flags['again'] = True                                  # ... and again after driving by hand
        flags['requests_before_again'] = len(requests)
        services['/jackal_base_bridge/set_enable'](types.SimpleNamespace(data=True))
    if len(requests) > flags['answered']:
        tr, data = requests[flags['answered']]
        if clock['t'] - tr > 5.0:                              # "MATLAB" answers after 5 s
            flags['answered'] += 1
            r = world['rover']
            pub('/daga/reroute/route', route_msg(int(data[0]), [(r.x, r.y), (-5.5, r.y), (-5.5, 12.0), (8.0, 12.0)]))
    if goal_status and goal_status[-1].split(' ')[0] in ('GOAL_REACHED', 'GOAL_BLOCKED', 'FAILED'):
        if 'end' not in flags:
            flags['end'] = clock['t']
        elif clock['t'] - flags['end'] > 5.0:
            clock['shutdown'] = True
    if t > 400.0:
        clock['shutdown'] = True


bridge.run()

r = world['rover']
events = [m.data for m in pubs['/jackal_nav/events'].msgs]
print('SCENARIO', SCEN, 't=%.1f s' % (clock['t'] - T0), 'pos=(%.2f, %.2f)' % (r.x, r.y))
print('initial status:', init_status)
print('goal status   :', goal_status)
print('jetson status :', jetson)
print('requests      :', [(round(t - T0, 1), len(d), [round(x, 7) for x in d]) for t, d in requests])
for t, d in requests:
    if len(d) == 8:
        print('  request obstacle ENU:', [round(x, 2) for x in geo.ll_to_enu(ORIGIN[0], ORIGIN[1], d[5], d[6])])
print('events:')
for e in events:
    print('   ', e)
print('move_base goals sent %d, cancelled %d' % (mb['goals'], mb['cancelled']))
print('srv calls:', sorted(set(SrvProxy.calls)))
print('commands to /cmd_vel %d, max v %.2f, max |w| %.2f, last at t=%.1f s' % (
    len(cmd_log), max([c[1] for c in cmd_log] or [0]), max([abs(c[2]) for c in cmd_log] or [0]),
    (cmd_log[-1][0] - T0) if cmd_log else float('nan')))
en = pubs['/jackal_base_bridge/enabled'].msgs
print('enable states:', [m.data for m in pubs['/jackal_base_bridge/state'].msgs])
tf_sent = [t for m in pubs['/tf'].msgs for t in m.transforms]         # everything the bridge put on /tf
print('TF sent %d (last %s -> %s)' % (len(tf_sent), tf_sent[-1].header.frame_id, tf_sent[-1].child_frame_id))
ekf_drift = 0.0
if SCEN == 'realtf':
    # how far the Jackal EKF drifted = how much map -> odom had to change from the first one sent to
    # the last: both applied to the EKF's last position
    def through(t):
        th = 2.0 * math.atan2(t.transform.rotation.z, t.transform.rotation.w)
        return (t.transform.translation.x + math.cos(th) * jackal_ekf['x'] - math.sin(th) * jackal_ekf['y'],
                t.transform.translation.y + math.sin(th) * jackal_ekf['x'] + math.cos(th) * jackal_ekf['y'])
    (ax, ay), (bx, by) = through(tf_sent[0]), through(tf_sent[-1])
    ekf_drift = math.hypot(ax - bx, ay - by)
    print('real-robot TF: the Jackal EKF stand-in drifted %.2f m over the mission; map -> base_link through TF is '
          'off the Pixhawk pose by at most %.2e m, %.2e rad (%d poses)' % (
              ekf_drift, tf_err['pos'], tf_err['yaw'], tf_err['n']))
print('collision states seen:', sorted(set(m.data.split(' ')[0] for m in pubs['/collision_monitor/state'].msgs)))
print('min footprint clearance %.2f m' % min_clear['d'])
print('status:', pubs['/jackal_nav/status'].msgs[-1].data[:400])
last_status = json.loads(pubs['/jackal_nav/status'].msgs[-1].data)
errs = [m for lv, m in log if lv in ('logerr', 'logerr_throttle')]
print('errors logged:', errs[:5])

# ---- verdict ----
final = goal_status[-1].split(' ')[0] if goal_status else 'NONE'
# goalbox (v0.3.0): the rover stops beside the box and the mission ends as GOAL_REACHED with a note
want = dict(free=('GOAL_REACHED', 0), side=('GOAL_REACHED', 0), wall=('GOAL_REACHED', 1), goalbox=('GOAL_REACHED', 0),
            teleop=('GOAL_REACHED', 0), realtf=('GOAL_REACHED', 0))[SCEN]
note = 'note=stopped_beside_blocked_goal'
checks = [
    ('goal status %s the note "stopped beside the blocked goal"' % ('has' if SCEN == 'goalbox' else 'has not'),
     bool(goal_status) and (note in goal_status[-1]) == (SCEN == 'goalbox')),
    ('final goal status %s' % want[0], final == want[0]),
    ('%d reroute request(s)' % want[1], len(requests) == want[1]),
    ('reroute request has 8 values', all(len(d) == 8 for _t, d in requests)),
    ('INITIAL_UPLOADED sent', any(x.startswith('INITIAL_UPLOADED_7') for x in init_status)),
    ('the robot did not move before the enable', moved_before_enable['d'] < 0.01 and bool(cmd_log)
     and cmd_log[0][0] >= T0 + 4.0),
    ('the enable was accepted', bool(flags.get('enable_answer')) and flags['enable_answer'].success),
    ('the enable went off at the end of the mission', bool(en) and en[-1].data is False
     and pubs['/jackal_base_bridge/state'].msgs[-1].data.startswith('DISABLED')),
    ('command is a plain Twist: only linear.x and angular.z', bool(cmd_log) and all(
        c[3].linear.y == 0 and c[3].linear.z == 0 and c[3].angular.x == 0 and c[3].angular.y == 0 for c in cmd_log)),
    ('speed within 0.5 m/s and 1.0 rad/s, never reverse', bool(cmd_log) and max(c[1] for c in cmd_log) <= 0.5
     and min(c[1] for c in cmd_log) >= 0.0 and max(abs(c[2]) for c in cmd_log) <= 1.0),
    ('zero speed at the end, then silent', bool(cmd_log) and cmd_log[-1][1] == 0.0 and cmd_log[-1][2] == 0.0
     and clock['t'] - cmd_log[-1][0] > 3.0),
    ('nothing was sent to the Pixhawk (no setpoint, no arming, no mode)',
     not any(t.startswith('/mavros/') for t in pubs) and set(n for n, _c in SrvProxy.calls) <= {'/mavros/cmd/command'}
     and all(c == 512 for _n, c in SrvProxy.calls)),
    ('TF odom -> base_link from the Pixhawk pose', bool(tf_sent) and tf_sent[-1].header.frame_id == 'odom'
     and tf_sent[-1].child_frame_id == 'base_link') if SCEN != 'realtf' else
    ('real-robot TF: the bridge sends ONLY map -> odom (odom -> base_link stays the Jackal EKF\'s)',
     bool(tf_sent) and all(t.header.frame_id == 'map' and t.child_frame_id == 'odom' for t in tf_sent)),
    ('no touch (footprint clearance > 0)', min_clear['d'] > 0.0),
    ('no error logged', not errs),
    ('lat/lon model is the Pixhawk\'s (ardupilot)', last_status.get('latlon_model') == 'ardupilot'),
    ('GPS fix and local pose agree within 2 cm at the end', last_status.get('fix_vs_pose_m') is not None
     and last_status['fix_vs_pose_m'] <= 0.02),
    ('LATLON_CHECK event after the mission', any(e.startswith('LATLON_CHECK model=ardupilot') for e in events)),
]
if SCEN == 'realtf':
    checks += [
        ('real-robot TF: map -> base_link through TF equals the Pixhawk pose (1e-6) although the Jackal EKF drifts',
         tf_err['n'] > 100 and tf_err['pos'] < 1e-6 and tf_err['yaw'] < 1e-6),
        ('real-robot TF: the stand-in EKF really drifted (more than 0.2 m), so the check means something',
         ekf_drift > 0.2),
    ]
if SCEN == 'teleop':
    quiet = [c for c in cmd_log if T0 + TELEOP[0] + 1.0 < c[0] < T0 + TELEOP[1] + 5.0]
    burst = [c for c in cmd_log if T0 + TELEOP[0] < c[0] <= T0 + TELEOP[0] + 1.0]
    checks += [
        ('by hand: the stack sent only zero speed, then nothing, while the operator drove',
         not quiet and bool(burst) and all(c[1] == 0.0 and c[2] == 0.0 for c in burst[1:])),
        ('by hand: the supervisor paused', any(e.startswith('PAUSE') for e in events)),
        ('by hand: no reroute was asked for meanwhile', flags.get('requests_before_again') == 0),
        ('by hand: the enable had to be given again',
         [m.data.split(' ')[0] for m in pubs['/jackal_base_bridge/state'].msgs].count('ENABLED') == 2),
    ]
for name, ok in checks:
    print('  %s  %s' % ('ok  ' if ok else 'FAIL', name))
passed = all(ok for _n, ok in checks)
print('CASE %s: %s' % (SCEN, 'PASS' if passed else 'FAIL'))
sys.exit(0 if passed else 1)
