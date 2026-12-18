#!/usr/bin/env python3
"""
spawn_rover.py - spawn kiti_rover_sim at a DAGA grid cell.

The cell is converted to the Gazebo world with the fixed DAGA calibration
(origin = cfg.refGridRC = SITL home, +X North, +Y West). In Mode B choose
the same cell you will click as START in MATLAB.

Params:
  ~map_id (int, 1)
  ~start_row, ~start_col (int)       grid cell, 1-based like MATLAB
  ~heading_deg (float, -1)           compass heading (deg, CW from North);
                                     <0 -> face the grid "up" direction (-row)
  ~model_name (str, kiti_rover_sim)
"""
import math
import os
import sys
import rospy
import rospkg
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

from daga_simulation import daga_geo as geo


def main():
    rospy.init_node('spawn_rover')
    map_id = int(rospy.get_param('~map_id', 1))
    # 0 (the launch default) = the home cell of the map: refGridRC, the calibration reference
    # (= SITL home) in daga_map_config.m / daga_geo.MAP_CONFIGS; map 1 (49,11), map 2 (40,16), ...
    row = int(rospy.get_param('~start_row', 0))
    col = int(rospy.get_param('~start_col', 0))
    hdg = float(rospy.get_param('~heading_deg', -1.0))
    name = rospy.get_param('~model_name', 'kiti_rover_sim')

    cfg = geo.map_config(map_id)
    cal = geo.compute_calibration(cfg)
    G = geo.load_binary_map(cfg)
    if row <= 0 or col <= 0:
        row, col = int(cfg['refGridRC'][0]), int(cfg['refGridRC'][1])
        rospy.loginfo('No start cell given: rover starts at the home cell [%d,%d] of map %d.',
                      row, col, map_id)
    if G[row - 1][col - 1] != 0:
        rospy.logfatal('Rover start cell [%d,%d] is an obstacle on map %d.', row, col, map_id)
        sys.exit(1)
    x, y = geo.grid_to_gazebo(row, col, cfg, cal)
    if hdg < 0:
        yaw = geo.grid_axes_gazebo_yaw(cal) + math.pi     # -row direction
    else:
        yaw = geo.gazebo_yaw_from_compass(hdg)
    lat, lon = geo.gazebo_to_gps(x, y, cfg)

    sdf_path = os.path.join(rospkg.RosPack().get_path('daga_simulation'),
                            'models', 'kiti_rover_sim', 'model.sdf')
    with open(sdf_path) as f:
        sdf = f.read()
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, 0.0
    pose.orientation.z = math.sin(yaw / 2.0)
    pose.orientation.w = math.cos(yaw / 2.0)

    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    srv = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
    resp = srv(model_name=name, model_xml=sdf, robot_namespace='',
               initial_pose=pose, reference_frame='world')
    rospy.set_param('/daga_sim/rover_start', dict(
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
