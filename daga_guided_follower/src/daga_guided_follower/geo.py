"""geo.py - lat/lon <-> local ENU helpers (no ROS).

The local frame is the Pixhawk EKF frame as MAVROS publishes it on
/mavros/local_position/pose: ENU (x = East, y = North), origin = EKF origin.

Two conversions, chosen with set_model() (the supervisor's parameter latlon_model):

  'ardupilot' (default since v0.3.1): the conversion ArduPilot itself uses between lat/lon and
      its local metres (the EKF turns every GPS fix into metres with it, and turns its position
      back into the lat/lon of GLOBAL_POSITION_INT with it):
          north = dlat_deg * 111318.84502145034
          east  = dlon_deg * 111318.84502145034 * cos(latitude half way between the two points)
      Source: ardupilot Rover-4.4.0, libraries/AP_Math/definitions.h (LATLON_TO_M =
      0.011131884502145034 m per 1e-7 deg) and libraries/AP_Common/Location.cpp
      (get_distance_NE, offset_latlng, longitude_scale). Only with THIS conversion does a DAGA
      waypoint (lat/lon) land in the EKF frame where the Pixhawk itself puts that lat/lon.

  'wgs84' (v0.2 - v0.3.0): the WGS84 radii of curvature, the equations of
      daga_simulation/daga_geo.py (DAGA v2.2 port). At 23.88 N this gives 0.51 % LESS metres
      north-south and 0.06 % more east-west than ArduPilot. Found on 2026-12-16 with real MATLAB
      DAGA in Gazebo + SITL: a goal 43 to 46 m north of the EKF origin was 0.22 to 0.23 m apart
      in the two conventions (goal status 0.33 m, mission recorder 0.56 m).
"""
import math

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

AP_M_PER_DEG = 0.011131884502145034 * 1.0e7      # ArduPilot LATLON_TO_M, per degree
MODELS = ('ardupilot', 'wgs84')
MODEL = 'ardupilot'


def set_model(name):
    """Choose the lat/lon <-> metres conversion of ll_to_enu() / enu_to_ll() / distance_m()."""
    global MODEL
    name = str(name).strip().lower()
    if name not in MODELS:
        raise ValueError('latlon_model must be one of %s, not %r' % (', '.join(MODELS), name))
    MODEL = name
    return MODEL


def wrap(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _radii(lat0_deg):
    lat0 = math.radians(lat0_deg)
    s = math.sin(lat0)
    nphi = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
    mphi = WGS84_A * (1.0 - WGS84_E2) / (1.0 - WGS84_E2 * s * s) ** 1.5
    return nphi, mphi, lat0


def ll_to_enu_wgs84(lat0, lon0, lat, lon):
    """(lat, lon) -> (east, north) metres from (lat0, lon0), WGS84 radii of curvature."""
    nphi, mphi, lat0r = _radii(lat0)
    north = math.radians(lat - lat0) * mphi
    east = math.radians(lon - lon0) * nphi * math.cos(lat0r)
    return east, north


def enu_to_ll_wgs84(lat0, lon0, east, north):
    """(east, north) metres from (lat0, lon0) -> (lat, lon), WGS84 radii of curvature."""
    nphi, mphi, lat0r = _radii(lat0)
    lat = lat0 + math.degrees(north / mphi)
    lon = lon0 + math.degrees(east / (nphi * math.cos(lat0r)))
    return lat, lon


def _ap_lon_scale(lat_deg):
    return max(math.cos(math.radians(lat_deg)), 0.01)          # Location::longitude_scale


def ll_to_enu_ap(lat0, lon0, lat, lon):
    """(lat, lon) -> (east, north) metres from (lat0, lon0), as ArduPilot does it
    (Location::get_distance_NE: the longitude scale is taken half way between the points)."""
    north = (lat - lat0) * AP_M_PER_DEG
    east = (lon - lon0) * AP_M_PER_DEG * _ap_lon_scale(0.5 * (lat + lat0))
    return east, north


def enu_to_ll_ap(lat0, lon0, east, north):
    """(east, north) metres from (lat0, lon0) -> (lat, lon), as ArduPilot does it
    (Location::offset_latlng). Exact inverse of ll_to_enu_ap."""
    dlat = north / AP_M_PER_DEG
    lat = lat0 + dlat
    lon = lon0 + east / (AP_M_PER_DEG * _ap_lon_scale(lat0 + 0.5 * dlat))
    return lat, lon


def ll_to_enu(lat0, lon0, lat, lon):
    """(lat, lon) -> (east, north) metres from (lat0, lon0), with the chosen model."""
    if MODEL == 'wgs84':
        return ll_to_enu_wgs84(lat0, lon0, lat, lon)
    return ll_to_enu_ap(lat0, lon0, lat, lon)


def enu_to_ll(lat0, lon0, east, north):
    """(east, north) metres from (lat0, lon0) -> (lat, lon), with the chosen model."""
    if MODEL == 'wgs84':
        return enu_to_ll_wgs84(lat0, lon0, east, north)
    return enu_to_ll_ap(lat0, lon0, east, north)


def ecef_to_geodetic(x, y, z):
    """ECEF (m) -> (lat_deg, lon_deg, alt_m). Bowring's method, mm accuracy."""
    a = WGS84_A
    e2 = WGS84_E2
    b = a * math.sqrt(1.0 - e2)
    ep2 = (a * a - b * b) / (b * b)
    p = math.hypot(x, y)
    th = math.atan2(z * a, p * b)
    lon = math.atan2(y, x)
    lat = math.atan2(z + ep2 * b * math.sin(th) ** 3, p - e2 * a * math.cos(th) ** 3)
    n = a / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
    alt = p / math.cos(lat) - n if abs(math.cos(lat)) > 1e-9 else abs(z) - b
    return math.degrees(lat), math.degrees(lon), alt


def origin_from_geopoint(lat_or_x, lon_or_y, alt_or_z):
    """MAVROS 1.x publishes /mavros/global_position/gp_origin in ECEF metres inside the
    latitude/longitude/altitude fields (known MAVROS behaviour); newer builds use degrees.
    Accept both and return (lat_deg, lon_deg)."""
    if abs(lat_or_x) <= 90.0 and abs(lon_or_y) <= 180.0:
        return float(lat_or_x), float(lon_or_y)
    lat, lon, _ = ecef_to_geodetic(lat_or_x, lon_or_y, alt_or_z)
    return lat, lon


def yaw_from_quaternion(x, y, z, w):
    """ENU yaw (rad, 0 = East, CCW positive) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def distance_m(lat0, lon0, lat1, lon1):
    e, n = ll_to_enu(lat0, lon0, lat1, lon1)
    return math.hypot(e, n)
