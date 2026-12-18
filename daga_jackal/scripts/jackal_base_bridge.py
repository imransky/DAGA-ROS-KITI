#!/usr/bin/env python3
"""
jackal_base_bridge.py - the only link between the navigation stack and the Jackal base.

Position (read only; all GPS / IMU / compass fusion stays in the Pixhawk EKF3, the Pixhawk is a
SENSOR here: it drives no motor and is never armed):
  /mavros/local_position/pose  ->  TF, chosen with ~tf_mode
      odom_to_base (default)  ~odom_frame -> ~base_frame from the Pixhawk pose (x, y, yaw; z = 0,
                              no roll / pitch, so the 2-D costmap stays level). The launch file
                              publishes map -> odom as a fixed identity. The Jackal's own EKF
                              must NOT publish odom -> base_link then (robot: ENABLE_EKF=false).
      map_to_odom             ~map_frame -> ~odom_frame, so that map -> base_link is the Pixhawk
                              pose, on top of the odom -> base_link the Jackal's own EKF publishes.
      none                    no TF from this node.
Command:
  ~cmd_topic (geometry_msgs/Twist from the collision monitor)
      ->  ~cmd_out (geometry_msgs/Twist, default /cmd_vel = the "external" input of the Jackal's
          twist_mux, lowest priority: the joystick always wins) at ~rate Hz
  A command is sent ONLY while the operator's enable is on (see daga_jackal/base_gate.py:
  ~enable_mode auto | latch | hold; auto needs ~allow_auto_enable, which only the simulation
  launch files set). While enabled, zero speed is sent instead of the DWA command
  when: the supervisor does not allow driving (~drive_topic false or silent), the command is
  older than ~cmd_timeout_s, the Pixhawk pose is older than ~pose_timeout_s or MAVROS is not
  connected. When the enable goes off, zero speed is sent for ~stop_burst_s and then nothing
  (the Jackal's wheel controller stops by itself 0.25 s after the last command).
Enable (replaces "armed + GUIDED" of the Pixhawk rover):
  pub ~enabled (std_msgs/Bool, ~rate Hz)   read by the supervisor: its timers run only while true
  pub ~state   (std_msgs/String, latched)  ENABLED | DISABLED <reason>
  srv ~set_enable (std_srvs/SetBool)       latch mode: on / off
  sub ~enable_cmd (std_msgs/Bool)          the same as a topic
  sub ~joy_topic (sensor_msgs/Joy)         ~joy_enable_button, ~joy_stop_button
  sub ~teleop_topics (Twist)               the operator drives by hand: gate closed meanwhile
  sub ~estop_topic (std_msgs/Bool)         true: gate closed, latch dropped
  sub ~goal_status_topic (String)          a mission that ends drops the latch
"""
import math
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from mavros_msgs.msg import State
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, SetBoolResponse

from daga_jackal.base_gate import EnableGate, limit_command, map_to_odom

TF_MODES = ('odom_to_base', 'map_to_odom', 'none')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class JackalBaseBridge(object):
    def __init__(self):
        rospy.init_node('jackal_base_bridge')
        g = rospy.get_param
        self.rate = float(g('~rate', 20.0))
        self.map_frame = g('~map_frame', 'map')
        self.odom_frame = g('~odom_frame', 'odom')
        self.base_frame = g('~base_frame', 'base_link')
        self.tf_mode = str(g('~tf_mode', 'odom_to_base'))
        if self.tf_mode not in TF_MODES:
            raise ValueError('~tf_mode must be one of %s' % ', '.join(TF_MODES))
        self.cmd_timeout = float(g('~cmd_timeout_s', 0.5))
        self.drive_timeout = float(g('~drive_timeout_s', 0.5))
        self.pose_timeout = float(g('~pose_timeout_s', 0.5))
        self.v_max = float(g('~v_max', 0.5))
        self.v_min = float(g('~v_min', 0.0))            # no reverse by default
        self.w_max = float(g('~w_max', 1.0))
        self.stop_burst = float(g('~stop_burst_s', 0.5))
        if str(g('~enable_mode', 'latch')).strip().lower() == 'auto' and not bool(g('~allow_auto_enable', False)):
            raise ValueError("enable_mode 'auto' is for the simulation only (its launch files set "
                             "~allow_auto_enable); on a robot use latch or hold")
        self.gate = EnableGate(mode=g('~enable_mode', 'latch'),
                               joy_enable_button=int(g('~joy_enable_button', -1)),
                               joy_stop_button=int(g('~joy_stop_button', -1)),
                               joy_timeout_s=float(g('~joy_timeout_s', 0.5)),
                               teleop_pause_s=float(g('~teleop_pause_s', 1.0)),
                               teleop_cancels_latch=bool(g('~teleop_cancels_latch', True)),
                               drop_at_mission_end=bool(g('~drop_at_mission_end', True)))

        self.lock = threading.Lock()          # the gate is fed from the callbacks and read in the loop
        self.state = None
        self.cmd = None
        self.cmd_recv = None
        self.drive = False
        self.drive_recv = None
        self.pose_recv = None
        self.reason = None
        self.was_enabled = False
        self.t_disabled = None
        self.state_text = None

        self.tfb = tf2_ros.TransformBroadcaster()
        self.tf_buf = None
        if self.tf_mode == 'map_to_odom':
            self.tf_buf = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buf)
        self.cmd_pub = rospy.Publisher(g('~cmd_out', '/cmd_vel'), Twist, queue_size=1)
        self.sent_pub = rospy.Publisher('~cmd', TwistStamped, queue_size=1)
        self.enabled_pub = rospy.Publisher('~enabled', Bool, queue_size=1)
        self.state_pub = rospy.Publisher('~state', String, queue_size=1, latch=True)
        rospy.Service('~set_enable', SetBool, self.set_enable_srv)
        rospy.Subscriber('~enable_cmd', Bool, lambda m: self.gated(self.gate.set, m.data, 'topic'), queue_size=5)
        rospy.Subscriber(g('~pose_topic', '/mavros/local_position/pose'), PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(g('~cmd_topic', '/jackal_nav/cmd_vel_safe'), Twist, self.cmd_cb, queue_size=1)
        rospy.Subscriber(g('~drive_topic', '/jackal_nav/drive'), Bool, self.drive_cb, queue_size=1)
        rospy.Subscriber(g('~goal_status_topic', '/jackal_nav/goal_status'), String,
                         lambda m: self.gated(self.gate.mission_status, m.data), queue_size=5)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)
        joy_topic = g('~joy_topic', '/bluetooth_teleop/joy')
        if joy_topic:
            rospy.Subscriber(joy_topic, Joy, lambda m: self.gated(self.gate.joy, list(m.buttons), rospy.get_time()),
                             queue_size=5)
        for t in list(g('~teleop_topics', ['/bluetooth_teleop/cmd_vel', '/joy_teleop/cmd_vel',
                                           '/twist_marker_server/cmd_vel'])):
            rospy.Subscriber(t, Twist, lambda m: self.gated(self.gate.teleop, rospy.get_time()), queue_size=5)
        estop_topic = g('~estop_topic', '/e_stop')
        if estop_topic:
            rospy.Subscriber(estop_topic, Bool, lambda m: self.gated(self.gate.set_estop, m.data), queue_size=5)

    # ------------------------------------------------------------------ callbacks
    def gated(self, fn, *args):
        with self.lock:
            return fn(*args)

    def set_enable_srv(self, req):
        ok, msg = self.gated(self.gate.set, req.data, 'service')
        return SetBoolResponse(success=ok, message=msg)

    def pose_cb(self, m):
        now = rospy.Time.now()
        self.pose_recv = now.to_sec()
        if self.tf_mode == 'none':
            return
        x, y, yaw = m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)
        t = TransformStamped()
        t.header.stamp = now               # receive time: always consistent with the scan stamps
        if self.tf_mode == 'odom_to_base':
            t.header.frame_id, t.child_frame_id = self.odom_frame, self.base_frame
        else:
            try:
                ob = self.tf_buf.lookup_transform(self.odom_frame, self.base_frame, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                rospy.logwarn_throttle(5, '[jackal_base_bridge] tf_mode map_to_odom: no %s -> %s transform yet '
                                          '(is the Jackal EKF running?)' % (self.odom_frame, self.base_frame))
                return
            x, y, yaw = map_to_odom((x, y, yaw), (ob.transform.translation.x, ob.transform.translation.y,
                                                  yaw_of(ob.transform.rotation)))
            t.header.frame_id, t.child_frame_id = self.map_frame, self.odom_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(0.5 * yaw)
        t.transform.rotation.w = math.cos(0.5 * yaw)
        self.tfb.sendTransform(t)

    def cmd_cb(self, m):
        self.cmd, self.cmd_recv = (float(m.linear.x), float(m.angular.z)), rospy.get_time()

    def drive_cb(self, m):
        self.drive, self.drive_recv = bool(m.data), rospy.get_time()

    def state_cb(self, m):
        self.state = m

    # ------------------------------------------------------------------ output
    def send(self, v, w):
        tw = Twist()
        tw.linear.x, tw.angular.z = v, w
        self.cmd_pub.publish(tw)
        ts = TwistStamped()
        ts.header.stamp = rospy.Time.now()
        ts.header.frame_id = self.base_frame
        ts.twist = tw
        self.sent_pub.publish(ts)

    def step(self):
        now = rospy.get_time()
        with self.lock:
            enabled, why_not = self.gate.state(now)
            events, self.gate.events = self.gate.events, []
        for e in events:
            rospy.logwarn('[jackal_base_bridge] %s', e)
        self.enabled_pub.publish(Bool(data=enabled))
        text = 'ENABLED' if enabled else 'DISABLED %s' % why_not
        if text != self.state_text:
            self.state_text = text
            self.state_pub.publish(String(data=text))
            rospy.loginfo('[jackal_base_bridge] %s', text)
        if enabled:
            connected = bool(self.state and self.state.connected)
            v, w, why = limit_command(now, self.cmd, self.cmd_recv, self.drive, self.drive_recv, self.pose_recv,
                                      connected, self.cmd_timeout, self.drive_timeout, self.pose_timeout,
                                      self.v_min, self.v_max, self.w_max)
            if why != self.reason:
                if why:
                    rospy.logwarn('[jackal_base_bridge] sending zero speed: %s', why)
                else:
                    rospy.loginfo('[jackal_base_bridge] driving')
                self.reason = why
            self.send(v, w)
            self.t_disabled = None
        else:
            if self.was_enabled:
                self.t_disabled = now
            if self.t_disabled is not None and now - self.t_disabled <= self.stop_burst:
                self.send(0.0, 0.0)        # stop at once; then silent, so nothing of ours stays in the mux
            self.reason = None
        self.was_enabled = enabled

    def run(self):
        r = rospy.Rate(self.rate)
        rospy.loginfo('[jackal_base_bridge] %.0f Hz, tf_mode %s, enable_mode %s, command -> %s, '
                      'v in [%.2f, %.2f] m/s, |w| <= %.2f rad/s', self.rate, self.tf_mode, self.gate.mode,
                      self.cmd_pub.resolved_name, self.v_min, self.v_max, self.w_max)
        if self.gate.mode == 'auto':
            rospy.logwarn('[jackal_base_bridge] enable_mode auto: the robot drives as soon as a route is '
                          'accepted. SIMULATION ONLY.')
        while not rospy.is_shutdown():
            try:
                self.step()
            except Exception as e:          # never die silently: say it and send nothing
                rospy.logerr_throttle(2, '[jackal_base_bridge] step error: %r' % e)
            try:
                r.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == '__main__':
    JackalBaseBridge().run()
