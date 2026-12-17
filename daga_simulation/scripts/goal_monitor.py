#!/usr/bin/env python3
"""
goal_monitor.py - publishes the mission/goal state of the DAGA run (read-only).

  /daga_sim/goal_status (std_msgs/String, latched):
      WAITING_ROUTE
      EN_ROUTE mission_id=<id> goal=<lat>,<lon>
      REROUTING request=<k>
      GOAL_REACHED mission_id=<id> dist=<m>m time=<s>s reroutes=<k> by=<mission_complete|distance>
      ALREADY_AT_GOAL mission_id=<id> dist=<m>m   (MATLAB goal-only mode sent no route,
                                                   /daga/initial/goal_check)
      GOAL_BLOCKED mission_id=<id> dist=<m>m time=<s>s reroutes=<k>
                                                  (local_avoidance: an obstacle covers the goal,
                                                   the rover stopped in front of it, HOLD)

GOAL REACHED when, after the latest DAGA route:
  (a) ArduRover reports "Mission Complete" (/mavros/statustext/recv) and the rover is
      within ~goal_radius_m + 1 m of the DAGA goal, or
  (b) distance to the DAGA goal <= ~goal_radius_m (WP radius 0.5 m) and speed
      < ~stop_speed for ~stop_time_s.
Published once per mission; reset by a new initial route. Nothing is sent to the
vehicle: ArduRover keeps its standard end-of-mission behaviour (HOLD, armed).
"""
import math

import rospy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State, StatusText
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64MultiArray, String

R_EARTH = 6378137.0


def dist_m(a, b):
    lat0 = math.radians(a[0])
    dn = math.radians(b[0] - a[0]) * R_EARTH
    de = math.radians(b[1] - a[1]) * R_EARTH * math.cos(lat0)
    return math.hypot(dn, de)


class GoalMonitor(object):
    def __init__(self):
        rospy.init_node('goal_monitor')
        self.radius = float(rospy.get_param('~goal_radius_m', 0.5))
        self.stop_speed = float(rospy.get_param('~stop_speed', 0.1))
        self.stop_time = float(rospy.get_param('~stop_time_s', 2.0))
        self.pub = rospy.Publisher('/daga_sim/goal_status', String, queue_size=5, latch=True)
        self.ev = rospy.Publisher('/daga_sim/events', String, queue_size=5)
        self.reset(None)
        self.fix = None
        self.speed = 0.0
        self.state = None
        rospy.Subscriber('/daga/initial/route', Float64MultiArray, self.initial_cb, queue_size=5)
        rospy.Subscriber('/daga/initial/goal_check', String, self.goal_check_cb, queue_size=5)
        rospy.Subscriber('/daga/reroute/route', Float64MultiArray, self.reroute_cb, queue_size=5)
        rospy.Subscriber('/daga/reroute/request', Float64MultiArray, self.request_cb, queue_size=5)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self.fix_cb, queue_size=1)
        rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped, self.vel_cb, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=5)
        rospy.Subscriber('/mavros/statustext/recv', StatusText, self.text_cb, queue_size=20)
        rospy.Subscriber('/daga_sim/events', String, self.event_cb, queue_size=20)
        self.publish('WAITING_ROUTE')

    def reset(self, mission_id):
        self.mission_id = mission_id
        self.goal = None
        self.reroutes = 0
        self.t_auto = None
        self.done = False
        self.mission_complete = False
        self.slow_since = None

    def publish(self, text):
        self.pub.publish(String(data=text))
        rospy.loginfo('[goal_monitor] %s', text)

    @staticmethod
    def parse(data):
        d = list(data)
        if len(d) < 4:
            return None, None
        n = int(round(d[1]))
        if n < 1 or len(d) < 2 + 2 * n:
            return None, None
        return int(round(d[0])), (d[2 + 2 * (n - 1)], d[3 + 2 * (n - 1)])

    def initial_cb(self, m):
        mid, goal = self.parse(m.data)
        if goal is None:
            return
        self.reset(mid)
        self.goal = goal
        self.publish('EN_ROUTE mission_id=%d goal=%.7f,%.7f' % (mid, goal[0], goal[1]))

    def goal_check_cb(self, m):
        # e.g. ALREADY_AT_GOAL_1_DIST_0.42
        t = m.data
        if not t.startswith('ALREADY_AT_GOAL'):
            return
        parts = t.split('_')
        mid = parts[3] if len(parts) > 3 else '?'
        dist = parts[5] if len(parts) > 5 else '?'
        self.reset(mid)
        self.done = True
        self.publish('ALREADY_AT_GOAL mission_id=%s dist=%sm' % (mid, dist))
        bar = '=' * 62
        rospy.logwarn('\n%s\n      ALREADY AT GOAL  (DAGA mission %s): no route needed\n'
                      '      distance to goal : %s m\n%s', bar, mid, dist, bar)

    def reroute_cb(self, m):
        mid, goal = self.parse(m.data)
        if goal is None or self.done:
            return
        self.goal = goal
        self.mission_complete = False
        self.publish('EN_ROUTE mission_id=%s reroute_id=%d goal=%.7f,%.7f' %
                     (self.mission_id, mid, goal[0], goal[1]))

    def request_cb(self, m):
        if self.done or self.goal is None:
            return
        self.reroutes += 1
        self.publish('REROUTING request=%d' % self.reroutes)

    def fix_cb(self, m):
        if math.isfinite(m.latitude) and math.isfinite(m.longitude):
            self.fix = (m.latitude, m.longitude)

    def vel_cb(self, m):
        self.speed = math.hypot(m.twist.linear.x, m.twist.linear.y)

    def state_cb(self, m):
        self.state = m
        if self.goal is not None and self.t_auto is None and m.armed and m.mode == 'AUTO':
            self.t_auto = rospy.get_time()

    def event_cb(self, m):
        if self.done or self.goal is None or not m.data.startswith('AVOID GOAL_BLOCKED'):
            return
        d = dist_m(self.fix, self.goal) if self.fix else float('nan')
        t = rospy.get_time() - self.t_auto if self.t_auto else float('nan')
        self.done = True
        self.publish('GOAL_BLOCKED mission_id=%s dist=%.2fm time=%.1fs reroutes=%d' %
                     (self.mission_id, d, t, self.reroutes))
        bar = '=' * 62
        rospy.logwarn('\n%s\n      GOAL BLOCKED  (DAGA mission %s): an obstacle covers the goal\n'
                      '      stopped %.2f m from the goal, HOLD (no reroute)\n%s', bar, self.mission_id, d, bar)

    def text_cb(self, m):
        if self.goal is not None and 'mission complete' in m.text.lower():
            self.mission_complete = True

    def check(self):
        if self.done or self.goal is None or self.fix is None or self.t_auto is None:
            return
        d = dist_m(self.fix, self.goal)
        by = None
        if self.mission_complete and d <= self.radius + 1.0:
            by = 'mission_complete'
        elif d <= self.radius and self.speed < self.stop_speed:
            self.slow_since = self.slow_since or rospy.get_time()
            if rospy.get_time() - self.slow_since >= self.stop_time:
                by = 'distance'
        else:
            self.slow_since = None
        if by is None:
            return
        self.done = True
        t = rospy.get_time() - self.t_auto
        mode = '%s, %s' % (self.state.mode, 'armed' if self.state.armed else 'disarmed') if self.state else '?'
        self.publish('GOAL_REACHED mission_id=%s dist=%.2fm time=%.1fs reroutes=%d by=%s' %
                     (self.mission_id, d, t, self.reroutes, by))
        self.ev.publish(String(data='GOAL REACHED dist=%.2f m time=%.1f s reroutes=%d' % (d, t, self.reroutes)))
        bar = '=' * 62
        rospy.logwarn('\n%s\n      GOAL REACHED SUCCESSFULLY  (DAGA mission %s)\n'
                      '      distance to goal : %.2f m\n      time since AUTO  : %.1f s\n'
                      '      DAGA reroutes    : %d\n      rover now        : %s (ArduRover standard end)\n%s',
                      bar, self.mission_id, d, t, self.reroutes, mode, bar)

    def run(self):
        r = rospy.Rate(5)
        while not rospy.is_shutdown():
            self.check()
            r.sleep()


if __name__ == '__main__':
    GoalMonitor().run()
