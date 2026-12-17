#!/usr/bin/env python3
"""
sim_replay_route.py - SIMULATION / TEST ONLY: send a RECORDED DAGA route again.

It plans nothing. It reads the waypoints of a route that real DAGA (MATLAB) produced earlier
(a mission record: .../missions/<time>_mission<id>/planned_path_initial.csv, columns
wp,lat,lon) and publishes them on /daga/initial/route exactly like MATLAB does. So a route
on which the rover had trouble can be driven again and again without MATLAB.

~route_csv       file with the columns lat, lon (one waypoint per line)
~mission_id      id put in the payload (default 1)
~on_reroute      what to answer to a reroute request (this node cannot replan):
                   fail    publish FAILED_<id> on /daga/reroute/matlab_status (default)
                   ignore  answer nothing (the supervisor times out)
~start_delay_s   wait after the Jetson side is ready (default 2 s)
Never run it together with MATLAB or with mock_matlab_bridge, and never on the rover.
"""
import csv

import rospy
from std_msgs.msg import Float64MultiArray, String


def read_route(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError('%s has no waypoint lines' % path)
    la = [k for k in rows[0] if k and 'lat' in k.lower()]
    lo = [k for k in rows[0] if k and 'lon' in k.lower()]
    if not la or not lo:
        raise ValueError('%s needs the columns lat and lon' % path)
    pts = [(float(r[la[0]]), float(r[lo[0]])) for r in rows]
    if len(pts) < 2:
        raise ValueError('%s has fewer than 2 waypoints' % path)
    return pts


class Replay(object):
    def __init__(self):
        rospy.init_node('sim_replay_route')
        g = rospy.get_param
        self.pts = read_route(g('~route_csv'))
        self.mid = int(g('~mission_id', 1))
        self.on_reroute = g('~on_reroute', 'fail')
        self.delay = float(g('~start_delay_s', 2.0))
        self.ready = False
        self.requests = 0
        self.route_pub = rospy.Publisher('/daga/initial/route', Float64MultiArray, queue_size=1)
        self.status_pub = rospy.Publisher('/daga/reroute/matlab_status', String, queue_size=5)
        rospy.Subscriber('/daga/initial/status', String, self.status_cb, queue_size=10)
        rospy.Subscriber('/daga/reroute/request', Float64MultiArray, self.request_cb, queue_size=5)

    def status_cb(self, m):
        if m.data.startswith('JETSON_INITIAL_MISSION_READY'):
            self.ready = True

    def request_cb(self, m):
        self.requests += 1
        rid = int(round(m.data[0])) if m.data else -1
        rospy.logwarn('[sim_replay_route] reroute request %d received (%d values): this node cannot replan '
                      '(answer: %s)', rid, len(m.data), self.on_reroute)
        if self.on_reroute == 'fail':
            rospy.sleep(1.0)
            self.status_pub.publish(String(data='FAILED_%d' % rid))

    def run(self):
        rospy.logwarn('[sim_replay_route] TEST ONLY: replays a recorded DAGA route (%d waypoints), plans nothing',
                      len(self.pts))
        r = rospy.Rate(5)
        while not rospy.is_shutdown() and not (self.ready and self.route_pub.get_num_connections() > 0):
            r.sleep()
        rospy.sleep(self.delay)
        data = [float(self.mid), float(len(self.pts))]
        for la, lo in self.pts:
            data += [la, lo]
        self.route_pub.publish(Float64MultiArray(data=data))
        rospy.loginfo('[sim_replay_route] route %d sent: %d waypoints', self.mid, len(self.pts))
        rospy.spin()


if __name__ == '__main__':
    Replay().run()
