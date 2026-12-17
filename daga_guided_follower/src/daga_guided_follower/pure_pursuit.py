"""pure_pursuit.py - reference (v, w) for the DWA (no ROS).

Lookahead L = clip(L0 + k * |v|, L_min, L_max) along the path from the rover's
projection s. With the lookahead point at (x_r, y_r) in the rover frame
(x forward, y left): kappa = 2 * y_r / (x_r^2 + y_r^2), w = v * kappa.

Speed: v_max, reduced
  * in curves:            v <= sqrt(a_lat_max / |kappa_path|) over the next ~L + 1 s of path,
  * off the path:         v *= 1 / (1 + cte_slow_gain * |cte|),
  * misaligned:           v *= max(0.3, cos(alpha)),
  * before the goal:      v <= sqrt(2 * goal_decel * remaining),
and never below v_min while driving. If the lookahead point is more than
rotate_in_place_deg off the nose (or behind), the reference is a turn in place
(skid steer), until it is within half of that angle.
"""
import math
from collections import namedtuple


PPResult = namedtuple('PPResult', 'v w L look_xy look_robot kappa alpha rotating s_look d_goal')


class PurePursuit(object):
    def __init__(self, p):
        self.L0 = float(p.get('lookahead_base_m', 0.8))
        self.kL = float(p.get('lookahead_gain_s', 1.0))
        self.Lmin = float(p.get('lookahead_min_m', 0.6))
        self.Lmax = float(p.get('lookahead_max_m', 2.0))
        self.v_max = float(p.get('v_max', 0.5))
        self.v_min = float(p.get('v_min', 0.10))
        self.v_min_goal = float(p.get('v_min_goal', 0.08))
        self.w_max = float(p.get('w_max', 1.0))
        self.a_lat = float(p.get('a_lat_max', 0.3))
        self.goal_decel = float(p.get('goal_decel', 0.25))
        self.rot_deg = float(p.get('rotate_in_place_deg', 60.0))
        self.rot_gain = float(p.get('rotate_gain', 1.5))
        self.rot_w_min = float(p.get('rotate_w_min', 0.3))
        self.cte_gain = float(p.get('cte_slow_gain', 0.5))
        self.rotating = False

    def reset(self):
        self.rotating = False

    def compute(self, route, s, cte, x, y, yaw, v_now, v_cap=None):
        L = min(self.Lmax, max(self.Lmin, self.L0 + self.kL * abs(v_now)))
        s_look = min(s + L, route.length)
        lx, ly = route.point_at(s_look)
        dx, dy = lx - x, ly - y
        c, sn = math.cos(yaw), math.sin(yaw)
        xr, yr = c * dx + sn * dy, -sn * dx + c * dy
        d2 = xr * xr + yr * yr
        alpha = math.atan2(yr, xr)
        gx, gy = route.point_at(route.length)
        d_goal = math.hypot(gx - x, gy - y)

        # ---- turn in place (lookahead far off the nose or behind) ----
        rot_on = math.radians(self.rot_deg)
        if self.rotating:
            self.rotating = abs(alpha) > 0.5 * rot_on
        else:
            self.rotating = abs(alpha) > rot_on
        if self.rotating and d_goal > 0.05:
            w = max(-self.w_max, min(self.w_max, self.rot_gain * alpha))
            if abs(w) < self.rot_w_min:
                w = math.copysign(self.rot_w_min, alpha)
            return PPResult(0.0, w, L, (lx, ly), (xr, yr), 0.0, alpha, True, s_look, d_goal)

        # ---- speed ----
        v = self.v_max
        k_path = route.max_abs_curvature(s, s + L + self.v_max * 1.0)
        if k_path > 1e-6:
            v = min(v, math.sqrt(self.a_lat / k_path))
        v *= 1.0 / (1.0 + self.cte_gain * abs(cte))
        v *= max(0.3, math.cos(alpha))
        remaining = max(0.0, min(route.length - s, d_goal) if route.length - s > 0.05 else d_goal)
        v_goal = math.sqrt(2.0 * self.goal_decel * remaining)
        if v_goal < v:
            v = max(v_goal, self.v_min_goal)
        else:
            v = max(v, self.v_min)
        if v_cap is not None:
            v = min(v, v_cap)

        # ---- pure pursuit curvature ----
        kappa = 0.0 if d2 < 1e-9 else 2.0 * yr / d2
        w = v * kappa
        if abs(w) > self.w_max:          # keep the arc, slow down instead
            w = math.copysign(self.w_max, w)
            v = self.w_max / abs(kappa)
        return PPResult(v, w, L, (lx, ly), (xr, yr), kappa, alpha, False, s_look, d_goal)
