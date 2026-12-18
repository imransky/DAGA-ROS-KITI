"""collision.py - collision monitor logic (no ROS). It is a SAFETY FILTER, not a planner.

It sits after the local planner (DWA) and looks at the raw LiDAR points, not at the
costmap (same idea as Nav2's Collision Monitor). It can only scale the commanded
(v, w) down, by one common ratio, or stop it. It never steers and never invents a motion.

  SLOW      a point is closer to the footprint than slow_margin_m (default 1 ft)
            -> speed x slow_ratio
  APPROACH  following the commanded arc, the footprint grown by stop_margin_m would
            touch a point within ttc_horizon_s -> speed x (time to contact / horizon)
  STOP      contact is one step away, or a point is already inside the stop margin and
            the command would bring it closer
  ESCAPE    a point is inside the stop margin but the command does not bring it closer
            (driving away) -> allowed at slow_ratio
  STALE     no fresh scan -> stop

Rover frame: x forward, y left, origin = base_link. Footprint: convex polygon.
"""
import math

import numpy as np

FREE, SLOW, APPROACH, STOP, ESCAPE, STALE, IDLE = 'FREE', 'SLOW', 'APPROACH', 'STOP', 'ESCAPE', 'STALE', 'IDLE'

DEFAULTS = dict(
    stop_margin_m=0.10,        # footprint + this = stop zone
    slow_margin_m=0.305,       # footprint + this = slow zone (the soft 1 ft rule)
    slow_ratio=0.5,
    ttc_horizon_s=1.5,         # look this far along the commanded arc
    ttc_dt_s=0.1,
    escape_horizon_s=0.5,
    escape_tolerance_m=0.005,
    check_range_m=3.0,         # points farther than this from base_link are ignored
    min_points=3,              # raw LiDAR returns needed to trigger a zone (one stray return is ignored)
    scan_timeout_s=0.5,
    ignore_inside_footprint=True,   # returns inside the rover body are its own parts
)


# Clearpath Jackal J100, stock body with its bumpers: 0.508 m long x 0.430 m wide (Clearpath's
# published external size). base_link is the middle of the robot (between the four wheels), so
# the rectangle is symmetric. Accessories that stick out (a LiDAR bracket, an antenna mast) are
# NOT in it: make the rectangle of config/nav/footprint.yaml larger if the real robot has any.
JACKAL_FRONT_M, JACKAL_REAR_M, JACKAL_HALF_WIDTH_M = 0.254, 0.254, 0.215


def jackal_footprint():
    """The corner list of config/nav/footprint.yaml (the default when no ~footprint is given)."""
    return rectangle_footprint(JACKAL_FRONT_M + JACKAL_REAR_M, 2.0 * JACKAL_HALF_WIDTH_M,
                               0.5 * (JACKAL_FRONT_M - JACKAL_REAR_M))


def rectangle_footprint(length, width, center_x=0.0):
    """Corner list [[x, y], ...] of a length x width rectangle centred center_x ahead of base_link."""
    hl, hw = 0.5 * float(length), 0.5 * float(width)
    return [[center_x + hl, hw], [center_x + hl, -hw], [center_x - hl, -hw], [center_x - hl, hw]]


def as_ccw(poly):
    P = np.asarray(poly, dtype=float).reshape(-1, 2)
    if len(P) < 3:
        raise ValueError('footprint needs at least 3 corners')
    area2 = float(np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]))
    return P if area2 > 0 else P[::-1].copy()


def polygon_distance(P, poly):
    """Distance of each point (M,2) to a convex CCW polygon; 0 for points inside it."""
    P = np.asarray(P, dtype=float).reshape(-1, 2)
    if not len(P):
        return np.zeros(0)
    A = poly
    B = np.roll(poly, -1, axis=0)
    E = B - A                                                   # (K,2) edges
    AP = P[:, None, :] - A[None, :, :]                          # (M,K,2)
    cross = E[None, :, 0] * AP[:, :, 1] - E[None, :, 1] * AP[:, :, 0]
    inside = np.all(cross >= 0.0, axis=1)
    L2 = np.maximum(np.sum(E * E, axis=1), 1e-12)
    t = np.clip(np.sum(AP * E[None, :, :], axis=2) / L2[None, :], 0.0, 1.0)
    Cx = A[None, :, 0] + t * E[None, :, 0] - P[:, None, 0]
    Cy = A[None, :, 1] + t * E[None, :, 1] - P[:, None, 1]
    d = np.sqrt(np.min(Cx * Cx + Cy * Cy, axis=1))
    d[inside] = 0.0
    return d


def polygon_inside(P, poly):
    P = np.asarray(P, dtype=float).reshape(-1, 2)
    if not len(P):
        return np.zeros(0, dtype=bool)
    A = poly
    E = np.roll(poly, -1, axis=0) - A
    AP = P[:, None, :] - A[None, :, :]
    cross = E[None, :, 0] * AP[:, :, 1] - E[None, :, 1] * AP[:, :, 0]
    return np.all(cross > 0.0, axis=1)


def arc_pose(v, w, t):
    """Pose (x, y, yaw) after driving (v, w) for t seconds, in the frame of t = 0."""
    if abs(w) < 1e-4:
        return v * t, 0.0, w * t
    return v / w * math.sin(w * t), v / w * (1.0 - math.cos(w * t)), w * t


class CollisionMonitor(object):
    def __init__(self, footprint, params=None):
        self.p = dict(DEFAULTS)
        self.p.update(params or {})
        self.poly = as_ccw(footprint)
        self.reach = float(np.max(np.hypot(self.poly[:, 0], self.poly[:, 1])))

    def _kth(self, d):
        """Distance of the min_points-th closest point (inf when there are fewer)."""
        k = int(self.p['min_points'])
        if len(d) < k:
            return float('inf')
        return float(np.partition(d, k - 1)[k - 1]) if k > 1 else float(d.min())

    def distance(self, P):
        return self._kth(polygon_distance(P, self.poly)) if len(P) else float('inf')

    def filter(self, v, w, points, scan_age):
        """(v_out, w_out, state, info). points: (N,2) LiDAR points in the base_link frame."""
        p = self.p
        info = dict(d=float('inf'), ttc=float('inf'), ratio=1.0)
        if points is None or scan_age is None or scan_age > p['scan_timeout_s']:
            info['ratio'] = 0.0
            return 0.0, 0.0, STALE, info
        P = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(P):
            P = P[np.hypot(P[:, 0], P[:, 1]) <= p['check_range_m'] + self.reach]
        if len(P) and p['ignore_inside_footprint']:
            P = P[~polygon_inside(P, self.poly)]
        d0 = self.distance(P)
        info['d'] = d0
        if abs(v) < 1e-3 and abs(w) < 1e-3:
            return 0.0, 0.0, IDLE, info
        if not len(P) or not math.isfinite(d0):
            return v, w, FREE, info

        ratio, state = 1.0, FREE
        if d0 < p['slow_margin_m']:
            ratio, state = p['slow_ratio'], SLOW

        # distance of the points to the footprint along the commanded arc
        dt, T = p['ttc_dt_s'], p['ttc_horizon_s']
        steps = max(1, int(round(T / dt)))
        d_future = []
        for k in range(1, steps + 1):
            x, y, th = arc_pose(v, w, k * dt)
            c, s = math.cos(th), math.sin(th)
            dx, dy = P[:, 0] - x, P[:, 1] - y
            Q = np.stack((c * dx + s * dy, -s * dx + c * dy), axis=1)
            d_future.append(self._kth(polygon_distance(Q, self.poly)))
        d_future = np.asarray(d_future)

        if d0 < p['stop_margin_m']:
            k_esc = max(1, int(round(p['escape_horizon_s'] / dt)))
            if np.all(d_future[:k_esc] >= d0 - p['escape_tolerance_m']):
                ratio, state = min(ratio, p['slow_ratio']), ESCAPE
            else:
                info['ratio'], info['ttc'] = 0.0, 0.0
                return 0.0, 0.0, STOP, info
        else:
            hit = np.nonzero(d_future < p['stop_margin_m'])[0]
            if len(hit):
                ttc = hit[0] * dt                  # last step that is still outside the stop margin
                info['ttc'] = float(ttc)
                if ttc <= 0.0:
                    info['ratio'] = 0.0
                    return 0.0, 0.0, STOP, info
                r = ttc / T
                if r < ratio:
                    ratio, state = r, APPROACH
        info['ratio'] = float(ratio)
        return v * ratio, w * ratio, state, info
