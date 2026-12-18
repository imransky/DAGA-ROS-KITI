"""
daga_geo.py - Python port of the DAGA v2.2 map / calibration helpers.

This is a line-by-line port of the MATLAB files shipped with DAGA v2.2:

    daga_map_config.m          -> MAP_CONFIGS / map_config()
    daga_load_binary_map.m     -> load_binary_map()
    daga_compute_calibration.m -> compute_calibration()
    daga_grid_to_gps_fixed.m   -> grid_to_gps()
    daga_gps_to_grid_fixed.m   -> gps_to_grid()
    daga_mark_dynamic_obstacle.m -> mark_dynamic_obstacle()

It is used ONLY by the simulator (world generation, rover spawn pose, the
Ubuntu-only mock MATLAB bridge and the validators). The MATLAB files remain
the authoritative implementation; nothing here changes the calibration.

The LAST block of this file ("Simulator frame") is not a port of MATLAB: it says
where a DAGA grid point / a lat/lon lies in the Gazebo world. Since 2026-12-16 it
uses ArduPilot's own lat/lon <-> metres conversion there (SIM_LATLON_MODEL), so
that a wall stands at the lat/lon the DAGA calibration gives it AS ArduRover
SITL REPORTS lat/lon. The DAGA port above it is unchanged.

Grid indices are MATLAB-style 1-based [row, column] throughout.

Simulator frame convention (fixed by the legacy ArduPilot Gazebo plugin,
whose default gazeboXYZToNED rotation is roll=pi):

    Gazebo world origin   = calibration reference cell cfg.refGridRC
                          = ArduRover SITL home (cfg.refGps)
    Gazebo +X             = North
    Gazebo +Y             = West   (i.e. East = -Y)
    Gazebo +Z             = Up

DAGA local metric frame (from daga_grid_to_gps_fixed.m):

    baseE = (row - refRow) * rho
    baseN = (col - refCol) * rho
    [E;N] = scale * R(yaw) * [baseE; baseN]
"""

import math
import os

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

# Values copied verbatim from daga_map_config.m (v2.2).
MAP_CONFIGS = {
    # Map 1 since 2026-12-16 21:17 (user): a NEW picture, cut exactly 50 x 50 m and north up,
    # corners NW (23.87721395, 90.32028364) ... SE (23.87676251, 90.32077456). The old cells
    # (49,14) and (2,31) are walls on it, so the two calibration cells are now (49,11) and
    # (2,29); their GPS = the cell centres by imageBounds. Must equal the user's
    # daga_map_config.m. Before that day: ref (49,14) 23.876769444444, 90.320416666667,
    # goal (2,31) 23.877183333333, 90.320613888889, bounds 23.877208333333, 23.876758333333,
    # 90.320275000000, 90.320766666667 (backup: ~/backups/map1_new50m_2026-12-16_before).
    1: dict(refGridRC=(49, 11), goalGridRC=(2, 29),
            refGps=(23.876776053, 90.320386733),
            goalGps=(23.877200407, 90.320563464),
            imageBounds=(23.877213950000, 23.876762510000,
                         90.320283640000, 90.320774560000)),
    # Maps 2 and 3 since 2026-12-18 (user): NEW pictures, 1000 x 1000 px, cut 50 x 50 m north up,
    # like map 1. The old reference points were walls on them, so (user's ok 2026-12-18 19:52)
    # the reference (= SITL home) is now a free cell, map 2 (40,16), map 3 (38,20), and both GPS
    # points are the cell centres by imageBounds (yaw -90.000, scale 1.0000), as for map 1.
    # Must equal the user's daga_map_config.m. Before 2026-12-18: map 2 ref (44,13) goal (2,32),
    # refGps 23.878238888889, 90.321352777778, goalGps 23.878605555556, 90.321552777778, bounds
    # 23.878627777778, 23.878163888889, 90.321238888889, 90.321722222222; map 3 ref (42,23)
    # goal (2,24), refGps 23.879355555556, 90.321402777778, goalGps 23.879700000000,
    # 90.321419444444, bounds 23.879725000000, 23.879269444444, 90.321194444444, 90.321683333333.
    2: dict(refGridRC=(40, 16), goalGridRC=(2, 33),
            refGps=(23.878266402, 90.321385811),
            goalGps=(23.878609497, 90.321552731),
            imageBounds=(23.878623040000, 23.878171600000,
                         90.321233620000, 90.321724560000)),
    3: dict(refGridRC=(38, 20), goalGridRC=(3, 22),
            refGps=(23.879383890, 90.321396357),
            goalGps=(23.879699898, 90.321415994),
            imageBounds=(23.879722470000, 23.879271030000,
                         90.321204890000, 90.321695830000)),
}

# Manual regression test cells from daga_ros_reroute_server_integrated.m
MANUAL_TEST_OBSTACLE_RC = {1: (25, 28), 2: (24, 28), 3: (26, 23)}
MANUAL_CURRENT_GPS = {1: (23.876970, 90.320547),
                      2: (23.878456, 90.321518),
                      3: (23.879472, 90.321402)}


def _pkg_maps_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    # src/daga_simulation/daga_geo.py -> <pkg>/maps
    cand = os.path.normpath(os.path.join(here, '..', '..', 'maps'))
    if os.path.isdir(cand):
        return cand
    try:
        import rospkg
        return os.path.join(rospkg.RosPack().get_path('daga_simulation'), 'maps')
    except Exception:
        return cand


def map_config(map_id, map_dir=None):
    if map_id not in MAP_CONFIGS:
        raise ValueError('mapId must be 1, 2, or 3.')
    cfg = dict(MAP_CONFIGS[map_id])
    cfg['mapId'] = map_id
    cfg['gridSize'] = 50
    cfg['mapWidthM'] = 50.0
    cfg['mapHeightM'] = 50.0
    cfg['rho'] = cfg['mapWidthM'] / cfg['gridSize']
    cfg['mapFile'] = os.path.join(map_dir or _pkg_maps_dir(), 'map%d.png' % map_id)
    # Optional exact occupancy grid exported from MATLAB:
    #   dlmwrite('map1_grid.csv', daga_load_binary_map(daga_map_config(1)))
    # If maps/mapN_grid.csv exists it is used instead of re-deriving the grid
    # from the PNG (MATLAB imresize 'nearest' can differ by boundary cells
    # between MATLAB / Octave / Python implementations).
    cfg['gridCsv'] = os.path.join(map_dir or _pkg_maps_dir(), 'map%d_grid.csv' % map_id)
    cfg['useScaleCalibration'] = True
    cfg['dynamicObstacleRadiusM'] = 1.0
    cfg['snapSearchRadiusCells'] = 3
    return cfg


# ---------------------------------------------------------------------------
# Map loading (daga_load_binary_map.m)
# ---------------------------------------------------------------------------

def _matlab_nearest_indices(in_len, out_len):
    """Indices chosen by MATLAB imresize(...,'nearest') (antialiasing off)."""
    scale = float(out_len) / float(in_len)
    idx = []
    for u in range(1, out_len + 1):
        x = u / scale + 0.5 * (1.0 - 1.0 / scale)
        j = int(math.floor(x + 0.5))
        j = min(max(j, 1), in_len)
        idx.append(j - 1)
    return idx


def load_binary_map(cfg):
    """Return G as a list of lists, G[r-1][c-1] (0 free, 1 obstacle)."""
    gcsv = cfg.get('gridCsv')
    if gcsv and os.path.isfile(gcsv):
        with open(gcsv) as f:
            G = [[int(round(float(v))) for v in line.replace(';', ',').split(',') if v.strip()]
                 for line in f if line.strip()]
        n = cfg['gridSize']
        if len(G) != n or any(len(r) != n for r in G):
            raise ValueError('%s is not %dx%d' % (gcsv, n, n))
        return G
    from PIL import Image
    import numpy as np
    img = Image.open(cfg['mapFile'])
    arr = np.array(img)
    if arr.ndim == 3:
        arr = arr[:, :, 0]          # I(:,:,1)
    if arr.dtype == bool:
        free = arr
    else:
        free = arr >= 128
    n = cfg['gridSize']
    if free.shape[0] != n or free.shape[1] != n:
        ri = _matlab_nearest_indices(free.shape[0], n)
        ci = _matlab_nearest_indices(free.shape[1], n)
        free = free[np.ix_(ri, ci)]
    G = (~free.astype(bool)).astype(int)
    return G.tolist()


# ---------------------------------------------------------------------------
# Calibration (daga_compute_calibration.m)
# ---------------------------------------------------------------------------

def _radii(lat0_deg):
    lat0 = math.radians(lat0_deg)
    s = math.sin(lat0)
    nphi = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    mphi = WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s * s) ** 1.5
    return nphi, mphi, lat0


def wgs84_to_local_enu(lat0, lon0, lat, lon):
    nphi, mphi, lat0r = _radii(lat0)
    north = math.radians(lat - lat0) * mphi
    east = math.radians(lon - lon0) * nphi * math.cos(lat0r)
    return east, north


def local_enu_to_wgs84(lat0, lon0, east, north):
    nphi, mphi, lat0r = _radii(lat0)
    lat = lat0 + math.degrees(north / mphi)
    lon = lon0 + math.degrees(east / (nphi * math.cos(lat0r)))
    return lat, lon


def _wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def compute_calibration(cfg):
    base_e = (cfg['goalGridRC'][0] - cfg['refGridRC'][0]) * cfg['rho']
    base_n = (cfg['goalGridRC'][1] - cfg['refGridRC'][1]) * cfg['rho']
    meas_e, meas_n = wgs84_to_local_enu(cfg['refGps'][0], cfg['refGps'][1],
                                        cfg['goalGps'][0], cfg['goalGps'][1])
    yaw = _wrap180(math.degrees(math.atan2(meas_n, meas_e)) -
                   math.degrees(math.atan2(base_n, base_e)))
    if cfg['useScaleCalibration']:
        scale = math.hypot(meas_e, meas_n) / math.hypot(base_e, base_n)
    else:
        scale = 1.0
    return dict(yawDeg=yaw, scaleFactor=scale,
                effectiveResolutionM=cfg['rho'] * scale)


# ---------------------------------------------------------------------------
# Grid <-> local ENU <-> GPS
# ---------------------------------------------------------------------------

def grid_to_enu(row, col, cfg, cal):
    base_e = (row - cfg['refGridRC'][0]) * cfg['rho']
    base_n = (col - cfg['refGridRC'][1]) * cfg['rho']
    t = math.radians(cal['yawDeg'])
    s = cal['scaleFactor']
    east = s * (base_e * math.cos(t) - base_n * math.sin(t))
    north = s * (base_e * math.sin(t) + base_n * math.cos(t))
    return east, north


def enu_to_grid(east, north, cfg, cal):
    t = math.radians(cal['yawDeg'])
    s = cal['scaleFactor']
    base_e = (east * math.cos(t) + north * math.sin(t)) / s
    base_n = (-east * math.sin(t) + north * math.cos(t)) / s
    return (cfg['refGridRC'][0] + base_e / cfg['rho'],
            cfg['refGridRC'][1] + base_n / cfg['rho'])


def grid_to_gps(path_rc, cfg, cal):
    """daga_grid_to_gps_fixed: returns list of (lat, lon, east, north)."""
    out = []
    for (r, c) in path_rc:
        e, n = grid_to_enu(float(r), float(c), cfg, cal)
        lat, lon = local_enu_to_wgs84(cfg['refGps'][0], cfg['refGps'][1], e, n)
        out.append([lat, lon, e, n])
    if out and (int(round(path_rc[-1][0])), int(round(path_rc[-1][1]))) == tuple(cfg['goalGridRC']):
        out[-1][0] = cfg['goalGps'][0]
        out[-1][1] = cfg['goalGps'][1]
    return [tuple(x) for x in out]


def gps_to_grid(lat, lon, cfg, cal):
    e, n = wgs84_to_local_enu(cfg['refGps'][0], cfg['refGps'][1], lat, lon)
    return enu_to_grid(e, n, cfg, cal)


# ---- Simulator frame (Gazebo x=North, y=West) -----------------------------
#
# How Gazebo metres relate to lat/lon is fixed by ArduRover SITL, not by DAGA:
# SITL takes the Gazebo position (metres north / east of its home = cfg.refGps)
# and reports  lat/lon = home.offset(north, east)  with ArduPilot's own
# conversion (ardupilot Rover-4.4.0, libraries/SITL/SIM_Aircraft.cpp
# update_position(); libraries/AP_Common/Location.cpp offset_latlng();
# LATLON_TO_M in libraries/AP_Math/definitions.h):
#
#     north = dlat_deg * 111318.84502145034
#     east  = dlon_deg * 111318.84502145034 * cos(latitude half way between)
#
# The DAGA calibration (above, = MATLAB) uses the WGS84 radii of curvature. At
# 23.88 N the two differ by 0.51 % north-south and 0.06 % east-west.
#
# SIM_LATLON_MODEL = 'ardupilot'  (since 2026-12-16)
#     A DAGA grid point is placed in Gazebo where SITL REPORTS the lat/lon that
#     the DAGA calibration gives that grid point:
#         grid -> (WGS84, DAGA calibration) -> lat/lon -> (ArduPilot) -> Gazebo
#     So a wall, a DAGA waypoint and the rover's GPS agree, as they do in the
#     real world. The Gazebo world is thereby 0.51 % longer north-south and
#     0.06 % shorter east-west than the DAGA metric map (5 mm per metre).
# SIM_LATLON_MODEL = 'wgs84'      (the simulator up to 2026-12-15)
#     DAGA metric metres are used directly as Gazebo metres. A wall then stands
#     up to 0.25 m (Map 1, north end) away from the lat/lon DAGA has for it.
#     Checked on 257 reroute requests with Gazebo ground truth
#     (results/validation_runs): GPS - ground truth grows 0.6 % per metre north
#     with this model, and does not grow with 'ardupilot' (median 0.04 m).
#
# The worlds/mapN.world files are GENERATED with this setting
# (scripts/build_world_from_daga_map.py --all). After changing it, generate
# them again: the world files and this module must use the same model.

SIM_LATLON_MODEL = 'ardupilot'
AP_M_PER_DEG = 0.011131884502145034 * 1.0e7      # ArduPilot LATLON_TO_M, per degree


def _ap_lon_scale(lat_deg):
    return max(math.cos(math.radians(lat_deg)), 0.01)          # Location::longitude_scale


def ardupilot_ll_to_enu(lat0, lon0, lat, lon):
    """(lat, lon) -> (east, north) metres from (lat0, lon0) as ArduPilot computes
    it (Location::get_distance_NE)."""
    north = (lat - lat0) * AP_M_PER_DEG
    east = (lon - lon0) * AP_M_PER_DEG * _ap_lon_scale(0.5 * (lat + lat0))
    return east, north


def ardupilot_enu_to_ll(lat0, lon0, east, north):
    """(east, north) metres from (lat0, lon0) -> (lat, lon) as ArduPilot computes
    it (Location::offset_latlng): what SITL reports for a Gazebo position."""
    dlat = north / AP_M_PER_DEG
    lat = lat0 + dlat
    lon = lon0 + east / (AP_M_PER_DEG * _ap_lon_scale(lat0 + 0.5 * dlat))
    return lat, lon


def enu_to_gazebo(east, north):
    """Metres east / north of the Gazebo origin (= SITL home) -> Gazebo x, y."""
    return north, -east


def gazebo_to_enu(x, y):
    """Gazebo x, y -> metres east / north of the Gazebo origin. With
    SIM_LATLON_MODEL 'ardupilot' these are NOT DAGA metric metres: use
    gazebo_to_grid() / grid_to_gazebo() to go to and from the DAGA grid."""
    return -y, x


def gazebo_to_gps(x, y, cfg):
    """lat/lon of the Gazebo position (x, y), as SITL reports it."""
    e, n = gazebo_to_enu(x, y)
    if SIM_LATLON_MODEL == 'wgs84':
        return local_enu_to_wgs84(cfg['refGps'][0], cfg['refGps'][1], e, n)
    return ardupilot_enu_to_ll(cfg['refGps'][0], cfg['refGps'][1], e, n)


def gps_to_gazebo(lat, lon, cfg):
    """Gazebo position (x, y) at which SITL reports this lat/lon."""
    if SIM_LATLON_MODEL == 'wgs84':
        e, n = wgs84_to_local_enu(cfg['refGps'][0], cfg['refGps'][1], lat, lon)
    else:
        e, n = ardupilot_ll_to_enu(cfg['refGps'][0], cfg['refGps'][1], lat, lon)
    return enu_to_gazebo(e, n)


def grid_to_gazebo(row, col, cfg, cal):
    """Gazebo position of a DAGA grid point (row, col may be fractional): the
    place where SITL reports the lat/lon the DAGA calibration gives this point."""
    e, n = grid_to_enu(row, col, cfg, cal)
    if SIM_LATLON_MODEL == 'wgs84':
        return enu_to_gazebo(e, n)
    lat, lon = local_enu_to_wgs84(cfg['refGps'][0], cfg['refGps'][1], e, n)
    return gps_to_gazebo(lat, lon, cfg)


def gazebo_to_grid(x, y, cfg, cal):
    """DAGA grid coordinates (fractional row, col) of the Gazebo position (x, y):
    the inverse of grid_to_gazebo()."""
    lat, lon = gazebo_to_gps(x, y, cfg)
    return gps_to_grid(lat, lon, cfg, cal)


def grid_cell_in_gazebo(cfg, cal):
    """(yaw_row, yaw_col, size_row, size_col): Gazebo yaw (rad) of the grid +row
    and +column axes and the size (m) of one cell along each of them in the
    Gazebo world. With 'ardupilot' the two axes are 89.96 to 89.99 deg apart
    and the two sizes differ by 0.6 %; the placement is linear to 0.1 mm over a map."""
    r0, c0 = cfg['refGridRC']
    x0, y0 = grid_to_gazebo(r0, c0, cfg, cal)
    xr, yr = grid_to_gazebo(r0 + 1, c0, cfg, cal)
    xc, yc = grid_to_gazebo(r0, c0 + 1, cfg, cal)
    return (math.atan2(yr - y0, xr - x0), math.atan2(yc - y0, xc - x0),
            math.hypot(xr - x0, yr - y0), math.hypot(xc - x0, yc - y0))


def grid_axes_gazebo_yaw(cal):
    """Gazebo yaw (rad) of the grid +row axis (from the calibration yaw alone;
    within 0.03 deg of grid_cell_in_gazebo()[0], enough for a heading)."""
    t = math.radians(cal['yawDeg'])
    ve, vn = math.cos(t), math.sin(t)          # +row in ENU
    gx, gy = enu_to_gazebo(ve, vn)
    return math.atan2(gy, gx)


def compass_from_gazebo_yaw(yaw_rad):
    """Gazebo yaw (CCW from North toward West) -> compass deg (CW from N)."""
    return (-math.degrees(yaw_rad)) % 360.0


def gazebo_yaw_from_compass(hdg_deg):
    return math.radians(-hdg_deg)


# ---------------------------------------------------------------------------
# Dynamic obstacle insertion (daga_mark_dynamic_obstacle.m)
# ---------------------------------------------------------------------------

def mark_dynamic_obstacle(G, obs_lat, obs_lon, radius_m, cfg, cal, start_rc, goal_rc):
    Gp = [row[:] for row in G]
    rf, cf = gps_to_grid(obs_lat, obs_lon, cfg, cal)
    orc = (_mround(rf), _mround(cf))
    rad = max(1, int(math.ceil(radius_m / cfg['rho'])))
    nr, nc = len(Gp), len(Gp[0])
    for r in range(max(1, orc[0] - rad), min(nr, orc[0] + rad) + 1):
        for c in range(max(1, orc[1] - rad), min(nc, orc[1] + rad) + 1):
            if math.hypot(r - orc[0], c - orc[1]) <= rad:
                Gp[r - 1][c - 1] = 1
    Gp[start_rc[0] - 1][start_rc[1] - 1] = 0
    Gp[goal_rc[0] - 1][goal_rc[1] - 1] = 0
    return Gp, orc


def snap_to_nearest_free(rc0, G, max_r):
    if G[rc0[0] - 1][rc0[1] - 1] == 0:
        return tuple(rc0)
    nr, nc = len(G), len(G[0])
    for rad in range(1, max_r + 1):
        best, best_d = None, float('inf')
        for r in range(max(1, rc0[0] - rad), min(nr, rc0[0] + rad) + 1):
            for c in range(max(1, rc0[1] - rad), min(nc, rc0[1] + rad) + 1):
                if G[r - 1][c - 1] == 0:
                    d = math.hypot(r - rc0[0], c - rc0[1])
                    if d < best_d:
                        best_d, best = d, (r, c)
        if best is not None:
            return best
    raise RuntimeError('No nearby free cell found for the current robot position.')


def _mround(x):
    """MATLAB round(): halves away from zero."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


def gps_distance(lat0, lon0, lat1, lon1):
    e, n = wgs84_to_local_enu(lat0, lon0, lat1, lon1)
    return math.hypot(e, n)


mround = _mround
