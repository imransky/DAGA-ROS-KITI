#!/usr/bin/env python3
"""
scan_prefilter.py - LiDAR scan -> scan for the costmap and the collision monitor.

  sub ~in_topic  (default /scan)       sensor_msgs/LaserScan from the RPLIDAR / Gazebo
  pub ~out_topic (default /scan_nav)   same scan, ready for costmap_2d

What it does (no obstacle logic here):
  * restamp: Gazebo stamps /scan with SIMULATION time while MAVROS and TF use wall time, so
    costmap_2d could never transform it. ~restamp: auto (default: restamp only when the stamp
    is more than 1 s away from now), always, never.
  * ~frame_id: replace the scan frame (empty = keep). It must be a TF frame fixed to base_link.
  * ~min_range_m: returns closer than this are the rover's own parts -> dropped (NaN:
    costmap_2d neither marks nor clears with them). 0 = keep the sensor's range_min.
  * ~max_range_m: returns farther than this become +inf (free ray). 0 = keep.
A real RPLIDAR A3 reports inf for "no return" (also for objects closer than ~0.2 m).
"""
import math

import rospy
from sensor_msgs.msg import LaserScan


class ScanPrefilter(object):
    def __init__(self):
        rospy.init_node('scan_prefilter')
        g = rospy.get_param
        self.restamp = str(g('~restamp', 'auto')).lower()
        self.frame_id = g('~frame_id', '')
        self.min_range = float(g('~min_range_m', 0.0))
        self.max_range = float(g('~max_range_m', 0.0))
        self.warned = False
        self.pub = rospy.Publisher(g('~out_topic', '/scan_nav'), LaserScan, queue_size=1)
        rospy.Subscriber(g('~in_topic', '/scan'), LaserScan, self.cb, queue_size=1, buff_size=1 << 20)
        rospy.loginfo('[scan_prefilter] %s -> %s (restamp=%s)', g('~in_topic', '/scan'),
                      g('~out_topic', '/scan_nav'), self.restamp)

    def cb(self, m):
        now = rospy.Time.now()
        off = abs((now - m.header.stamp).to_sec())
        if self.restamp == 'always' or (self.restamp == 'auto' and off > 1.0):
            if not self.warned and self.restamp == 'auto':
                self.warned = True
                rospy.logwarn('[scan_prefilter] scan stamp is %.1f s away from ROS time (Gazebo sim time?): '
                              'restamping with the receive time', off)
            m.header.stamp = now
        if self.frame_id:
            m.header.frame_id = self.frame_id
        if self.min_range > 0.0 or self.max_range > 0.0:
            nan, inf = float('nan'), float('inf')
            lo, hi = self.min_range, self.max_range
            r = list(m.ranges)
            for i, v in enumerate(r):
                if math.isnan(v):
                    continue
                if lo > 0.0 and v < lo:
                    r[i] = nan
                elif hi > 0.0 and v > hi:
                    r[i] = inf
            m.ranges = r
        self.pub.publish(m)


if __name__ == '__main__':
    ScanPrefilter()
    rospy.spin()
