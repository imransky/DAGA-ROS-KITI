#!/usr/bin/env python3
"""
mavros_bridge.py - the only link between the navigation stack and the Pixhawk (MAVROS).

Pixhawk -> stack (read only; all GPS / IMU / compass fusion stays in the Pixhawk EKF3):
  /mavros/local_position/pose  ->  TF  ~odom_frame -> ~base_frame  (x, y, yaw only; z = 0,
                                   no roll / pitch, so the 2-D costmap stays level)
Stack -> Pixhawk:
  ~cmd_topic (geometry_msgs/Twist from the collision monitor)
      ->  /mavros/setpoint_raw/local  FRAME_BODY_NED, velocity.x = v, yaw_rate = w, at ~rate Hz
  Zero speed is sent instead when: the supervisor does not allow driving (~drive_topic false or
  silent), the command is older than ~cmd_timeout_s, or the pose is older than ~pose_timeout_s.
  Nothing is sent unless the rover is armed AND in GUIDED (the operator stays in charge).
ArduRover stops by itself when no target arrives for 3 s (fixed GUIDED timeout, Rover 4.4).
"""
import math

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from std_msgs.msg import Bool


class MavrosBridge(object):
    def __init__(self):
        rospy.init_node('mavros_bridge')
        g = rospy.get_param
        self.rate = float(g('~rate', 20.0))
        self.odom_frame = g('~odom_frame', 'odom')
        self.base_frame = g('~base_frame', 'base_link')
        self.cmd_timeout = float(g('~cmd_timeout_s', 0.5))
        self.drive_timeout = float(g('~drive_timeout_s', 0.5))
        self.pose_timeout = float(g('~pose_timeout_s', 0.5))
        self.v_max = float(g('~v_max', 0.5))
        self.v_min = float(g('~v_min', 0.0))            # no reverse by default
        self.w_max = float(g('~w_max', 1.0))
        self.publish_tf = bool(g('~publish_tf', True))

        self.state = None
        self.cmd = None
        self.cmd_recv = None
        self.drive = False
        self.drive_recv = None
        self.pose_recv = None
        self.reason = ''

        self.tfb = tf2_ros.TransformBroadcaster()
        self.sp_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
        self.sent_pub = rospy.Publisher('~cmd', TwistStamped, queue_size=1)
        rospy.Subscriber(g('~pose_topic', '/mavros/local_position/pose'), PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber(g('~cmd_topic', '/guided_nav/cmd_vel_safe'), Twist, self.cmd_cb, queue_size=1)
        rospy.Subscriber(g('~drive_topic', '/guided_nav/drive'), Bool, self.drive_cb, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)

    def pose_cb(self, m):
        now = rospy.Time.now()
        self.pose_recv = now.to_sec()
        if not self.publish_tf:
            return
        q = m.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = TransformStamped()
        t.header.stamp = now               # receive time: always consistent with the scan stamps
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = m.pose.position.x
        t.transform.translation.y = m.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(0.5 * yaw)
        t.transform.rotation.w = math.cos(0.5 * yaw)
        self.tfb.sendTransform(t)

    def cmd_cb(self, m):
        self.cmd, self.cmd_recv = m, rospy.get_time()

    def drive_cb(self, m):
        self.drive, self.drive_recv = bool(m.data), rospy.get_time()

    def state_cb(self, m):
        self.state = m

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
        tw.header.frame_id = self.base_frame
        tw.twist.linear.x, tw.twist.angular.z = v, w
        self.sent_pub.publish(tw)

    def command(self, now):
        """(v, w, reason-for-zero or '')."""
        if not self.drive or self.drive_recv is None or now - self.drive_recv > self.drive_timeout:
            return 0.0, 0.0, 'supervisor does not allow driving'
        if self.pose_recv is None or now - self.pose_recv > self.pose_timeout:
            return 0.0, 0.0, 'pose stale'
        if self.cmd is None or now - self.cmd_recv > self.cmd_timeout:
            return 0.0, 0.0, 'no fresh command'
        v, w = float(self.cmd.linear.x), float(self.cmd.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return 0.0, 0.0, 'command not finite'
        return min(max(v, self.v_min), self.v_max), min(max(w, -self.w_max), self.w_max), ''

    def run(self):
        r = rospy.Rate(self.rate)
        rospy.loginfo('[mavros_bridge] %.0f Hz, TF %s -> %s, v in [%.2f, %.2f] m/s, |w| <= %.2f rad/s',
                      self.rate, self.odom_frame, self.base_frame, self.v_min, self.v_max, self.w_max)
        while not rospy.is_shutdown():
            st = self.state
            if st and st.connected and st.armed and st.mode == 'GUIDED':
                v, w, why = self.command(rospy.get_time())
                if why != self.reason:
                    if why:
                        rospy.logwarn('[mavros_bridge] sending zero speed: %s', why)
                    else:
                        rospy.loginfo('[mavros_bridge] driving')
                    self.reason = why
                self.send(v, w)
            else:
                self.reason = ''
            try:
                r.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == '__main__':
    MavrosBridge().run()
