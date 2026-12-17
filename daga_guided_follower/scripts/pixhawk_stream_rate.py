#!/usr/bin/env python3
"""
pixhawk_stream_rate.py - keeps the Pixhawk pose fast enough for the navigation stack (real robot).

  sub /mavros/state, /mavros/global_position/global, /mavros/local_position/pose, /mavros/imu/data
  srv /mavros/set_stream_rate (position and attitude streams only, and only while they are too slow)

ArduRover sends 1 message per second unless told otherwise; the simulation sets 10 Hz in
daga_simulation/config/rover_sitl.params. ArduRover SAVES the requested rate in its own parameters
(SR<n>_POSITION, SR<n>_EXTRA1 of the port MAVROS is on). Nothing else on the Pixhawk is touched; the
node never arms, never changes the mode and never sends a motion command.
  ~rate_hz (10)   ~window_s (3)   ~max_tries (5)
"""
import threading

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import StreamRate
from sensor_msgs.msg import Imu, NavSatFix

from daga_guided_follower.stream_rate import EXTRA1, POSITION, StreamRateKeeper


class PixhawkStreamRate(object):
    def __init__(self):
        rospy.init_node('pixhawk_stream_rate')
        g = rospy.get_param
        self.window = max(1.0, float(g('~window_s', 3.0)))
        self.keeper = StreamRateKeeper(g('~rate_hz', 10.0), max_tries=g('~max_tries', 5))
        self.lock = threading.Lock()
        self.n = dict(pose=0, fix=0, imu=0)
        self.connected = False
        self.srv = rospy.ServiceProxy('/mavros/set_stream_rate', StreamRate)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)
        # the local pose needs a GPS fix, the global position message does not: the faster one counts
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, lambda m: self.count('pose'), queue_size=50)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, lambda m: self.count('fix'), queue_size=50)
        rospy.Subscriber('/mavros/imu/data', Imu, lambda m: self.count('imu'), queue_size=50)

    def state_cb(self, m):
        self.connected = bool(m.connected)

    def count(self, key):
        with self.lock:
            self.n[key] += 1

    def step(self, dt):
        with self.lock:
            n, self.n = self.n, dict(pose=0, fix=0, imu=0)
        ask, text, warn = self.keeper.update(self.connected, {POSITION: max(n['pose'], n['fix']) / dt,
                                                              EXTRA1: n['imu'] / dt})
        if text:
            (rospy.logwarn if warn else rospy.loginfo)('[pixhawk_stream_rate] %s', text)
        for stream in ask:
            try:
                self.srv(stream_id=stream, message_rate=int(round(self.keeper.want)), on_off=True)
            except (rospy.ServiceException, rospy.ROSException) as e:
                rospy.logwarn('[pixhawk_stream_rate] request failed: %s', e)

    def run(self):
        was = False
        t0 = rospy.get_time()
        while not rospy.is_shutdown():
            try:
                rospy.sleep(self.window)
            except rospy.ROSInterruptException:
                break
            t = rospy.get_time()
            if self.connected and not was:      # first window after a (re)connection is incomplete: throw it away
                with self.lock:
                    self.n = dict(pose=0, fix=0, imu=0)
            else:
                self.step(max(0.1, t - t0))
            was, t0 = self.connected, t


if __name__ == '__main__':
    PixhawkStreamRate().run()
