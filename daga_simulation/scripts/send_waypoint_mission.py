#!/usr/bin/env python3
"""
send_waypoint_mission.py - send recorded EXECUTED WAYPOINTS back to the rover as a DAGA
initial route (v2.2 payload [mission_id, N, lat1, lon1, ..., latN, lonN] on /daga/initial/route).

usage:
  rosrun daga_simulation send_waypoint_mission.py <mission_dir | field_route_dir | *_waypoints.csv | *.waypoints>
         [--id 900] [--reverse] [--from-rover]

  --reverse     drive the route backwards (goal -> start)
  --from-rover  replace waypoint 1 by the rover's current GPS position (/mavros/global_position/global)
                so the mission starts where the rover is (like goal-only missions)

The mission manager uploads it exactly like a MATLAB route (HOLD, upload, INITIAL_UPLOADED_<id>);
in the simulation sim_auto_starter then arms and sets AUTO; on the real rover the operator does.
Nothing else is sent. Do not run it while MATLAB is sending a route.
"""
import argparse
import csv
import os
import sys

import rospy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64MultiArray, String


def load(path):
    if os.path.isdir(path):
        for name in ('field_waypoints.csv', 'executed_waypoints.csv'):   # field route or mission
            if os.path.exists(os.path.join(path, name)):
                path = os.path.join(path, name)
                break
    pts = []
    if path.endswith('.waypoints'):
        with open(path) as fp:
            for ln in fp.read().splitlines()[1:]:
                c = ln.split('\t')
                if len(c) >= 12 and c[3] == '16':
                    pts.append((float(c[8]), float(c[9])))   # row 0 = home = start
    else:
        with open(path) as fp:
            pts = [(float(r['lat']), float(r['lon'])) for r in csv.DictReader(fp)]
    return pts, path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('source')
    ap.add_argument('--id', type=int, default=900)
    ap.add_argument('--reverse', action='store_true')
    ap.add_argument('--from-rover', action='store_true')
    a = ap.parse_args(rospy.myargv()[1:])
    pts, path = load(a.source)
    if a.reverse:
        pts = pts[::-1]
    rospy.init_node('send_waypoint_mission', anonymous=True)
    if a.from_rover:
        fix = rospy.wait_for_message('/mavros/global_position/global', NavSatFix, timeout=10)
        pts[0] = (fix.latitude, fix.longitude)
    if len(pts) < 2:
        sys.exit('need at least 2 waypoints, got %d from %s' % (len(pts), path))
    pub = rospy.Publisher('/daga/initial/route', Float64MultiArray, queue_size=1, latch=True)
    status = []
    rospy.Subscriber('/daga/initial/status', String, lambda m: status.append(m.data))
    t0 = rospy.get_time()
    while not rospy.is_shutdown() and pub.get_num_connections() == 0 and rospy.get_time() - t0 < 10:
        rospy.sleep(0.2)
    if pub.get_num_connections() == 0:
        sys.exit('nobody subscribes /daga/initial/route (mission manager not running?)')
    pub.publish(Float64MultiArray(data=[float(a.id), float(len(pts))] + [v for p in pts for v in p]))
    rospy.loginfo('sent mission %d with %d waypoints from %s', a.id, len(pts), path)
    t0 = rospy.get_time()
    while not rospy.is_shutdown() and rospy.get_time() - t0 < 15:
        if any(s.startswith(('INITIAL_UPLOADED_%d' % a.id, 'INITIAL_UPLOAD_FAILED_%d' % a.id)) for s in status):
            break
        rospy.sleep(0.2)
    rospy.loginfo('initial status: %s', status[-1] if status else '(none received)')


if __name__ == '__main__':
    main()
