"""scan.py - LaserScan ranges -> obstacle points in the rover frame (no ROS).

Rover frame: x forward, y left, origin = rover centre (the point MAVROS reports).
The LiDAR sits at (laser_x, laser_y) with yaw offset laser_yaw_offset (rad); an
upside-down mount mirrors the angles. Invalid returns (nan, inf, < range_min,
> range_max) are dropped; only returns up to use_max are kept, then thinned to
one point per voxel x voxel cell (the RPLIDAR A3 gives 1600 returns per scan).
NOTE: a real A3 reports 0 / inf for objects closer than ~0.2 m, so a very close
obstacle can disappear from the scan (see project notes).
"""
import numpy as np


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max,
                   use_max=4.0, laser_x=0.10, laser_y=0.0, laser_yaw_offset=0.0,
                   upside_down=False, voxel=0.05):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    if upside_down:
        a = -a
    a = a + laser_yaw_offset
    ok = np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= min(range_max, use_max))
    r, a = r[ok], a[ok]
    P = np.stack((laser_x + r * np.cos(a), laser_y + r * np.sin(a)), axis=1)
    if voxel and len(P):
        keys = np.floor(P / voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        P = P[np.sort(idx)]
    return P
