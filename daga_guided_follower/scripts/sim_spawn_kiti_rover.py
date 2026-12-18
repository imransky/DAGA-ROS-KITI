#!/usr/bin/env python3
"""
sim_spawn_kiti_rover.py - SIMULATION ONLY: the simulated rover with the look of the real KITI.

Used by guided_nav_sim.launch rover_model:=kiti in place of daga_simulation's spawn_rover.py.
It spawns the SAME vehicle: daga_simulation/models/kiti_rover_sim/model.sdf is read as it is and
only its <visual> elements are swapped for the parts of the kiti_description URDF
(see daga_guided_follower/kiti_model.py). Mass, wheels, friction, collision shapes, IMU, LiDAR
and the ArduPilot plugin are untouched; the node checks that before it spawns and falls back to
the plain model if the check fails. The wheels of the picture do not turn.

The start pose is worked out exactly like spawn_rover.py does it (same daga_geo calls, same
/daga_sim/rover_start parameter, same model name), so every other node sees no difference.

If the URDF or one of its mesh files is missing the plain model is spawned (on_error: plain),
so a simulation run never fails because of the picture.

Params:
  ~map_id (int, 1), ~start_row, ~start_col (int), ~heading_deg (float, -1)   as spawn_rover.py
  ~model_name (str, kiti_rover_sim)
  ~urdf_param (str, /kiti_model/robot_description)   URDF text (xacro already expanded)
  ~physics_sdf (str, '')         '' = daga_simulation/models/kiti_rover_sim/model.sdf
  ~mount_link (str, base_link)   link of the simulator model that carries the picture
  ~visual_x, ~visual_y, ~visual_z (m, 0), ~visual_yaw_deg (0)
                                 where the URDF root sits in the simulator model frame
                                 (180 turns the picture round if the CAD front is at -X)
  ~on_error (str, plain)         plain | fail
"""
import math
import os
import sys

import rospkg
import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

from daga_guided_follower import kiti_model as km
from daga_simulation import daga_geo as geo


def kiti_sdf(plain_sdf, rp):
    """Plain model text -> model text with the KITI picture. Raises on any problem."""
    g = rospy.get_param
    urdf_param = g('~urdf_param', '/kiti_model/robot_description')
    if not rospy.has_param(urdf_param):
        raise RuntimeError('parameter %s is not set (the URDF was not loaded)' % urdf_param)
    model = km.load_urdf(rospy.get_param(urdf_param))
    if not model['visuals']:
        raise RuntimeError('the URDF has no visual parts')
    # The LiDAR of the real KITI is on top at the front. With ~lidar_move the simulated sensor
    # (link ~lidar_link) is put there, so its rays start where the picture shows the LiDAR.
    # Everything else of the vehicle stays as in the plain model (checked below).
    lidar = None
    if g('~lidar_move', False):
        lidar = (float(g('~lidar_x', 0.196)), float(g('~lidar_y', 0.0)), float(g('~lidar_z', 0.645)))
        plain_sdf = km.move_link(plain_sdf, g('~lidar_link', 'laser_link'), lidar)
    sdf, rep = km.sim_model_with_visuals(
        plain_sdf, model, rp.get_path, mount_link=g('~mount_link', 'base_link'),
        offset_xyz=(float(g('~visual_x', 0.0)), float(g('~visual_y', 0.0)), float(g('~visual_z', 0.0))),
        offset_yaw=math.radians(float(g('~visual_yaw_deg', 0.0))))
    if rep['missing']:
        raise RuntimeError('%d of %d mesh files are missing, e.g. %s' % (
            len(rep['missing']), len(model['visuals']), rep['missing'][0][2] or rep['missing'][0][1]))
    if km.physics_signature(sdf) != km.physics_signature(plain_sdf):
        raise RuntimeError('internal check failed: the model with the KITI picture is not the same '
                           'vehicle as the plain model')
    rospy.loginfo('KITI picture: %d parts of robot "%s" on link %s, %d plain visuals removed. '
                  'Physics, IMU and ArduPilot plugin: identical to the plain model (checked). LiDAR: %s.',
                  len(rep['added']), model['name'], g('~mount_link', 'base_link'), len(rep['removed']),
                  'moved to x %.3f y %.3f z %.3f m (top front, as on the real KITI)' % lidar if lidar
                  else 'where the plain model has it')
    return sdf


def main():
    rospy.init_node('spawn_rover')
    map_id = int(rospy.get_param('~map_id', 1))
    # 0 (the launch default) = the home cell of the map: refGridRC, the calibration reference
    # (= SITL home) in daga_map_config.m / daga_geo.MAP_CONFIGS; map 1 (49,11), map 2 (40,16), ...
    row = int(rospy.get_param('~start_row', 0))
    col = int(rospy.get_param('~start_col', 0))
    hdg = float(rospy.get_param('~heading_deg', -1.0))
    name = rospy.get_param('~model_name', 'kiti_rover_sim')
    on_error = rospy.get_param('~on_error', 'plain')

    # ---- start pose: the same steps as daga_simulation/scripts/spawn_rover.py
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

    rp = rospkg.RosPack()
    sdf_path = rospy.get_param('~physics_sdf', '') or os.path.join(
        rp.get_path('daga_simulation'), 'models', 'kiti_rover_sim', 'model.sdf')
    with open(sdf_path) as f:
        plain = f.read()

    look = 'KITI'
    try:
        sdf = kiti_sdf(plain, rp)
    except Exception as e:                                # the picture must never stop a run
        if on_error == 'fail':
            rospy.logfatal('KITI picture not possible: %s', e)
            sys.exit(1)
        rospy.logerr('KITI picture not possible: %s. Spawning the plain rover model instead.', e)
        sdf, look = plain, 'plain'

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
    rospy.set_param('/daga_sim/rover_look', look)
    if resp.success:
        rospy.loginfo('Spawned %s (%s look) at grid [%d,%d] -> gazebo (%.3f, %.3f) yaw %.1f deg '
                      '(compass %.1f) -> GPS %.9f, %.9f', name, look, row, col, x, y,
                      math.degrees(yaw), geo.compass_from_gazebo_yaw(yaw), lat, lon)
    else:
        rospy.logfatal('Spawn failed: %s', resp.status_message)
        sys.exit(1)


if __name__ == '__main__':
    main()
