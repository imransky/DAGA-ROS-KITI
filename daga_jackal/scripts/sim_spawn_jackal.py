#!/usr/bin/env python3
"""
sim_spawn_jackal.py - SIMULATION ONLY: put the Jackal of /robot_description into Gazebo at a
DAGA grid cell.

The cell is converted to the Gazebo world with the fixed DAGA calibration (origin =
cfg.refGridRC = SITL home, +X North, +Y West). With real MATLAB choose the same cell as START.

Params:
  ~map_id (int, 1)
  ~start_row, ~start_col (int)   grid cell, 1-based like MATLAB; 0 0 = the home cell of the map
  ~heading_deg (float, -1)       compass heading (deg, clockwise from North);
                                 < 0: face the grid "up" direction (-row)
  ~model_name (str, jackal)
  ~spawn_z (float, 0.08)         m: base_link is 0.0635 m above the ground when the robot stands
"""
import math
import sys

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

from daga_jackal import daga_geo as geo


def main():
    rospy.init_node('sim_spawn_jackal')
    map_id = int(rospy.get_param('~map_id', 1))
    row = int(rospy.get_param('~start_row', 0))
    col = int(rospy.get_param('~start_col', 0))
    hdg = float(rospy.get_param('~heading_deg', -1.0))
    name = rospy.get_param('~model_name', 'jackal')
    z = float(rospy.get_param('~spawn_z', 0.08))

    cfg = geo.map_config(map_id)
    cal = geo.compute_calibration(cfg)
    G = geo.load_binary_map(cfg)
    if row <= 0 or col <= 0:
        row, col = int(cfg['refGridRC'][0]), int(cfg['refGridRC'][1])
        rospy.loginfo('No start cell given: the Jackal starts at the home cell [%d,%d] of map %d.',
                      row, col, map_id)
    if G[row - 1][col - 1] != 0:
        rospy.logfatal('Start cell [%d,%d] is an obstacle on map %d.', row, col, map_id)
        sys.exit(1)
    x, y = geo.grid_to_gazebo(row, col, cfg, cal)
    if hdg < 0:
        yaw = geo.grid_axes_gazebo_yaw(cal) + math.pi     # -row direction
    else:
        yaw = geo.gazebo_yaw_from_compass(hdg)
    lat, lon = geo.gazebo_to_gps(x, y, cfg)

    t_end = rospy.get_time() + 30.0
    while not rospy.has_param('/robot_description'):
        if rospy.is_shutdown() or rospy.get_time() > t_end:
            rospy.logfatal('No /robot_description: the Jackal model was not built (see jackal_urdf.py above).')
            sys.exit(1)
        rospy.sleep(0.2)
    urdf = rospy.get_param('/robot_description')

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)
    rospy.wait_for_service('/gazebo/spawn_urdf_model')
    srv = rospy.ServiceProxy('/gazebo/spawn_urdf_model', SpawnModel)
    resp = srv(model_name=name, model_xml=urdf, robot_namespace='', initial_pose=pose, reference_frame='world')
    rospy.set_param('/jackal_sim/rover_start', dict(
        map_id=map_id, row=row, col=col, x=x, y=y, yaw_rad=yaw,
        compass_deg=geo.compass_from_gazebo_yaw(yaw), lat=lat, lon=lon))
    if resp.success:
        rospy.loginfo('Spawned %s at grid [%d,%d] -> gazebo (%.3f, %.3f) yaw %.1f deg '
                      '(compass %.1f) -> GPS %.9f, %.9f', name, row, col, x, y,
                      math.degrees(yaw), geo.compass_from_gazebo_yaw(yaw), lat, lon)
    else:
        rospy.logfatal('Spawn failed: %s', resp.status_message)
        sys.exit(1)


if __name__ == '__main__':
    main()
