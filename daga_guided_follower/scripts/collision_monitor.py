#!/usr/bin/env python3
"""
collision_monitor.py - safety filter between the local planner (DWA) and the Pixhawk.

  sub ~cmd_in   (default /guided_nav/cmd_vel_raw)   geometry_msgs/Twist from move_base (DWA)
  sub ~scan     (default /scan_nav)                 LiDAR
  pub ~cmd_out  (default /guided_nav/cmd_vel_safe)  geometry_msgs/Twist to mavros_bridge.py
  pub ~state    (latched String)  FREE | SLOW | APPROACH | STOP | ESCAPE | STALE | IDLE  d= ttc= ratio=

It looks at the raw LiDAR points (not the costmap), like Nav2's Collision Monitor. It can
only scale the command down or stop it; it never steers and it is not a planner. The rules
are in daga_guided_follower/collision.py. The footprint is the same list the costmaps use
(~footprint, corners [[x, y], ...] in base_link, metres). The LiDAR position comes from TF
(base_link <- scan frame), i.e. from the one static transform in the launch file.
"""
import math

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from daga_guided_follower.collision import DEFAULTS, STALE, CollisionMonitor, kiti_footprint


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CollisionMonitorNode(object):
    def __init__(self):
        rospy.init_node('collision_monitor')
        g = rospy.get_param
        params = dict((k, g('~' + k, v)) for k, v in DEFAULTS.items())
        fp = g('~footprint', None) or kiti_footprint()
        self.mon = CollisionMonitor(fp, params)
        self.base_frame = g('~base_frame', 'base_link')
        self.range_max = float(params['check_range_m']) + self.mon.reach + 0.5
        self.scan = None
        self.scan_recv = None
        self.pts = None
        self.pts_of = None
        self.tf_cache = {}
        self.last_state = None
        self.last_pub = 0.0
        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf)
        self.pub = rospy.Publisher(g('~cmd_out', '/guided_nav/cmd_vel_safe'), Twist, queue_size=1)
        self.state_pub = rospy.Publisher('~state', String, queue_size=5, latch=True)
        rospy.Subscriber(g('~scan', '/scan_nav'), LaserScan, self.scan_cb, queue_size=1, buff_size=1 << 20)
        rospy.Subscriber(g('~cmd_in', '/guided_nav/cmd_vel_raw'), Twist, self.cmd_cb, queue_size=1)
        rospy.loginfo('[collision_monitor] footprint %s, stop margin %.2f m, slow margin %.2f m (x%.2f), '
                      'look-ahead %.1f s', np.round(self.mon.poly, 3).tolist(), params['stop_margin_m'],
                      params['slow_margin_m'], params['slow_ratio'], params['ttc_horizon_s'])

    def scan_cb(self, m):
        self.scan, self.scan_recv = m, rospy.get_time()

    def laser_tf(self, frame):
        """(R 3x3, t 3) base_link <- laser frame; static, looked up once per frame."""
        if frame in self.tf_cache:
            return self.tf_cache[frame]
        try:
            tr = self.tfbuf.lookup_transform(self.base_frame, frame, rospy.Time(0), rospy.Duration(0.2))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(5, '[collision_monitor] no TF %s <- %s (%s): commands are stopped'
                                   % (self.base_frame, frame, e))
            return None
        t = tr.transform.translation
        self.tf_cache[frame] = (quat_to_matrix(tr.transform.rotation), np.array([t.x, t.y, t.z]))
        return self.tf_cache[frame]

    def points(self):
        s = self.scan
        if s is None:
            return None
        if self.pts_of is s:
            return self.pts
        tf = self.laser_tf(s.header.frame_id)
        if tf is None:
            return None
        R, t = tf
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + s.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= max(s.range_min, 1e-3)) & (r <= min(s.range_max, self.range_max))
        r, a = r[ok], a[ok]
        L = np.stack((r * np.cos(a), r * np.sin(a), np.zeros(len(r))), axis=1)
        B = L.dot(R.T) + t
        self.pts, self.pts_of = B[:, :2], s
        return self.pts

    def cmd_cb(self, m):
        now = rospy.get_time()
        P = self.points()
        age = None if (self.scan_recv is None or P is None) else now - self.scan_recv
        v, w, state, info = self.mon.filter(float(m.linear.x), float(m.angular.z), P, age)
        out = Twist()
        out.linear.x, out.angular.z = v, w
        self.pub.publish(out)
        if state != self.last_state or now - self.last_pub > 1.0:
            text = '%s d=%s ttc=%s ratio=%.2f' % (
                state, 'inf' if not math.isfinite(info['d']) else '%.2f' % info['d'],
                'inf' if not math.isfinite(info['ttc']) else '%.1f' % info['ttc'], info['ratio'])
            self.state_pub.publish(String(data=text))
            if state != self.last_state and state in ('STOP', STALE):
                rospy.logwarn('[collision_monitor] %s', text)
            self.last_state, self.last_pub = state, now


if __name__ == '__main__':
    CollisionMonitorNode()
    rospy.spin()
