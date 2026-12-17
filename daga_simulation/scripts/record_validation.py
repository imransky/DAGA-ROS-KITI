#!/usr/bin/env python3
"""
record_validation.py - rosbag helper recording every topic needed to prove
the DAGA event chain. Usage (or via launch arg record:=true):

  rosrun daga_simulation record_validation.py [_output_dir:=~/.ros/daga_sim/bags]
"""
import os
import subprocess
import time

import rospy

TOPICS = [
    '/mavros/state',
    '/mavros/global_position/global',
    '/mavros/global_position/raw/fix',
    '/mavros/local_position/velocity_local',
    '/mavros/global_position/compass_hdg',
    '/mavros/mission/waypoints',
    '/mavros/mission/reached',
    '/scan',
    '/daga/initial/route',
    '/daga/initial/status',
    '/daga/reroute/request',
    '/daga/reroute/route',
    '/daga/reroute/matlab_status',
    '/daga/reroute/jetson_status',
    '/daga_sim/obstacle',
    '/daga_sim/events',
    '/gazebo/model_states',
    '/rosout_agg',
]


def main():
    rospy.init_node('record_validation', anonymous=True)
    out = os.path.expanduser(rospy.get_param('~output_dir', '~/.ros/daga_sim/bags'))
    os.makedirs(out, exist_ok=True)
    bag = os.path.join(out, 'daga_sim_%s.bag' % time.strftime('%Y%m%d_%H%M%S'))
    rospy.loginfo('Recording %d topics to %s', len(TOPICS), bag)
    p = subprocess.Popen(['rosbag', 'record', '-O', bag] + TOPICS)
    rospy.on_shutdown(lambda: p.send_signal(2))
    rospy.spin()
    p.wait()


if __name__ == '__main__':
    main()
