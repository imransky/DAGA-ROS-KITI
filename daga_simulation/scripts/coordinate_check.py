#!/usr/bin/env python3
"""
coordinate_check.py - Stage 4 coordinate sanity test.

Offline (default): for >=3 non-collinear grid cells of the selected map,
prints  grid -> expected GPS (DAGA formula, Python port)  ->  Gazebo XY ->
GPS back (the path SITL uses: Gazebo NED offset from home), and the
round-trip residuals. With --reference FILE it also compares against
values produced by the ORIGINAL MATLAB helpers (e.g. from GNU Octave:
test/octave_reference.m), proving the Python port matches MATLAB.

Online (--online, ROS running, rover stationary): compares the rover's
Gazebo ground-truth position converted with the DAGA calibration against
/mavros/global_position/global and /mavros/global_position/raw/fix.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from daga_simulation import daga_geo as geo  # noqa: E402

DEFAULT_POINTS = {1: [(49, 11), (2, 29), (22, 28), (22, 45)],
                  2: [(44, 13), (2, 32), (24, 28), (30, 40)],
                  3: [(42, 23), (2, 24), (26, 23), (30, 30)]}


def offline(map_id, ref_file):
    cfg = geo.map_config(map_id)
    cal = geo.compute_calibration(cfg)
    ref = None
    if ref_file:
        with open(ref_file) as f:
            ref = json.load(f)[str(map_id)]
    print('Map %d: yaw %.6f deg, scale %.6f, ref %s = origin' %
          (map_id, cal['yawDeg'], cal['scaleFactor'], list(cfg['refGridRC'])))
    worst = 0.0
    for k, (r, c) in enumerate(DEFAULT_POINTS[map_id]):
        lat, lon, e, n = geo.grid_to_gps([(r, c)], cfg, cal)[0]
        x, y = geo.grid_to_gazebo(r, c, cfg, cal)
        lat2, lon2 = geo.gazebo_to_gps(x, y, cfg)
        rf, cf = geo.gps_to_grid(lat2, lon2, cfg, cal)
        rt = geo.gps_distance(lat, lon, lat2, lon2)
        line = ('[%2d,%2d] -> GPS %.10f, %.10f  E %+7.3f N %+7.3f -> gazebo x %+7.3f y %+7.3f '
                '-> back [%.6f, %.6f]  roundtrip %.2e m' % (r, c, lat, lon, e, n, x, y, rf, cf, rt))
        if ref:
            mlat, mlon = ref['lat'][k], ref['lon'][k]
            dm = geo.gps_distance(lat, lon, mlat, mlon)
            worst = max(worst, dm)
            line += '  | MATLAB/Octave %.10f, %.10f diff %.2e m' % (mlat, mlon, dm)
        worst = max(worst, rt)
        print(line)
    print('max residual: %.3e m' % worst)
    return worst


def online(map_id, rover):
    import rospy
    from gazebo_msgs.msg import ModelStates
    from sensor_msgs.msg import NavSatFix
    rospy.init_node('coordinate_check', anonymous=True)
    cfg = geo.map_config(map_id)
    cal = geo.compute_calibration(cfg)
    m = rospy.wait_for_message('/gazebo/model_states', ModelStates, timeout=10)
    p = m.pose[m.name.index(rover)].position
    glat, glon = geo.gazebo_to_gps(p.x, p.y, cfg)
    rf, cf = geo.gps_to_grid(glat, glon, cfg, cal)
    print('Gazebo ground truth x=%.3f y=%.3f -> DAGA GPS %.10f, %.10f -> grid [%.3f, %.3f]' %
          (p.x, p.y, glat, glon, rf, cf))
    for t in ('/mavros/global_position/global', '/mavros/global_position/raw/fix'):
        f = rospy.wait_for_message(t, NavSatFix, timeout=10)
        print('%-34s %.10f, %.10f  residual %.3f m' %
              (t, f.latitude, f.longitude, geo.gps_distance(glat, glon, f.latitude, f.longitude)))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', type=int, default=1)
    ap.add_argument('--reference', default=None)
    ap.add_argument('--online', action='store_true')
    ap.add_argument('--rover', default='kiti_rover_sim')
    a, _ = ap.parse_known_args()
    if a.online:
        online(a.map, a.rover)
    else:
        offline(a.map, a.reference)
