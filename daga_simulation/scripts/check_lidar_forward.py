#!/usr/bin/env python3
"""
check_lidar_forward.py - Test 4: prove /scan angle 0 is vehicle-forward and
+angle is left, empirically, using Gazebo ground truth.

Places a thin test pole at ~distance_m straight ahead of the rover, then
at +90 deg (left); reads /scan and checks where the minimum range appears.
Removes the pole afterwards. Run with the rover stationary (before AUTO).
"""
import math
import sys

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose
from sensor_msgs.msg import LaserScan

POLE = """<?xml version="1.0"?><sdf version="1.6"><model name="{n}"><static>true</static>
<link name="l"><collision name="c"><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry></collision>
<visual name="v"><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry></visual></link></model></sdf>"""

LIDAR_X = 0.10   # laser_link offset forward of base_link (model.sdf)


def rover_pose(name):
    m = rospy.wait_for_message('/gazebo/model_states', ModelStates, timeout=10)
    p = m.pose[m.name.index(name)]
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return p.position.x, p.position.y, yaw


def scan_min(sector_deg=60):
    s = rospy.wait_for_message('/scan', LaserScan, timeout=10)
    best, ang = float('inf'), 0.0
    for i, r in enumerate(s.ranges):
        a = s.angle_min + i * s.angle_increment
        if math.isfinite(r) and s.range_min <= r <= s.range_max and r < best:
            best, ang = r, a
    return best, math.degrees(math.atan2(math.sin(ang), math.cos(ang)))


def main():
    rospy.init_node('check_lidar_forward')
    rover = rospy.get_param('~rover_model', 'kiti_rover_sim')
    d = float(rospy.get_param('~distance_m', 1.0))
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
    delete = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    x, y, yaw = rover_pose(rover)
    lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    ok = True
    base, base_ang = scan_min()
    print('baseline nearest return: %.3f m at %.1f deg (static map)' % (base, base_ang))
    for label, rel in (('forward', 0.0), ('left', 90.0)):
        name = 'lidar_test_pole_%s' % label
        a = yaw + math.radians(rel)
        p = Pose()
        p.position.x, p.position.y, p.position.z = lx + d * math.cos(a), ly + d * math.sin(a), 0.5
        p.orientation.w = 1.0
        spawn(model_name=name, model_xml=POLE.format(n=name), robot_namespace='',
              initial_pose=p, reference_frame='world')
        rospy.sleep(1.5)
        rng, ang = scan_min()
        delete(model_name=name)
        rospy.sleep(0.5)
        good = abs(ang - rel) <= 3.0 and abs(rng - (d - 0.05)) < 0.1
        ok = ok and good
        print('%-8s pole at %.2f m / %+.0f deg -> scan min %.3f m at %+.1f deg : %s' %
              (label, d, rel, rng, ang, 'PASS' if good else 'FAIL'))
    print('LIDAR ORIENTATION RESULT: %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
