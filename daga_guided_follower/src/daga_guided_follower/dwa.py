"""dwa.py - path-following Dynamic Window Approach (no ROS).

The trajectory roll-out, the clearance test (with the "escape" rule) and the
gap selection are adapted from daga_simulation/scripts/local_avoidance.py
(validated in SITL); that file is not imported or changed.

Robot frame: x forward, y left, yaw CCW. Obstacles = LiDAR points (M,2) in that frame.

Each cycle the window of reachable (v, w) around the last command is sampled, plus
the pure-pursuit reference itself (clipped into the window). A trajectory is
ADMISSIBLE when, over the whole horizon, its distance to every LiDAR point is
>= robot_radius + safety_margin. Among the admissible ones the cheapest is taken:

  cost = w_ref      * (|v - v_ref| / v_max + |w - w_ref| / (2 w_max))   follow pure pursuit
       + w_path     * distance of the trajectory (mid + end) to the path  stay on the path
       + w_heading  * |heading error to the goal point| / pi             face the goal point
       + w_clear    * (normalised 1 / clearance)                          keep away from obstacles
       + w_speed    * (v_max - v) / v_max                                 keep moving
       + w_progress * remaining distance to the goal point (fraction)    get closer

If the reference trajectory itself is admissible and stays >= passthrough_clear_m
from every point, it is used unchanged (TRACK only): in free space the rover drives
pure pursuit.
"""
import math
from collections import namedtuple

import numpy as np


DWAResult = namedtuple('DWAResult', 'v w ok forward_ok clearance n_ok ref_clearance passthrough')


def free_direction(pts, goal, half_width, lookahead, prefer=0.0, step_deg=5.0, max_deg=180.0, side=0):
    """Gap selection: the heading (robot frame) closest to the goal bearing whose
    straight corridor of +-half_width is free for `lookahead` m.
    side = +1 / -1: search that side of the goal bearing first (keeps the rover on the
    side it already chose around an obstacle); the other side only if it is all blocked.
    Returns (angle, subgoal_xy) or None. Breaks the head-on symmetry of DWA."""
    gx, gy = goal
    gb = math.atan2(gy, gx)
    L = min(lookahead, max(0.5, math.hypot(gx, gy)))
    P = np.asarray(pts, dtype=float).reshape(-1, 2)
    kmax = int(max_deg / step_deg)

    def is_free(a):
        if not len(P):
            return True
        ux, uy = math.cos(a), math.sin(a)
        along = P[:, 0] * ux + P[:, 1] * uy
        lat = -P[:, 0] * uy + P[:, 1] * ux
        return not np.any((along > 0) & (along < L) & (np.abs(lat) < half_width))

    if side:
        for k in range(0, kmax + 1):
            a = gb + side * math.radians(k * step_deg)
            if is_free(a):
                return a, (L * math.cos(a), L * math.sin(a))
    cands = []
    for k in range(0, kmax + 1):
        for sgn in ((1, -1) if k else (1,)):
            a = gb + sgn * math.radians(k * step_deg)
            if is_free(a):
                cands.append((k * step_deg + (0.5 if sgn * prefer < 0 else 0.0), a))
        if cands:
            break
    if not cands:
        return None
    a = min(cands)[1]
    return a, (L * math.cos(a), L * math.sin(a))


class PathDWA(object):
    WEIGHT_KEYS = ('ref', 'path', 'heading', 'clear', 'speed', 'progress')

    def __init__(self, p):
        g = p.get
        self.rate = float(g('rate', 10.0))
        self.v_max = float(g('v_max', 0.5))
        self.w_max = float(g('w_max', 1.0))
        self.acc_v = float(g('acc_v', 0.5))
        self.dec_v = float(g('dec_v', 1.0))
        self.acc_w = float(g('acc_w', 2.0))
        self.nv = int(g('v_samples', 7))
        self.nw = int(g('w_samples', 15))
        self.horizon = float(g('horizon_s', 2.0))
        self.sim_dt = float(g('sim_dt', 0.2))
        self.radius = float(g('robot_radius_m', 0.43))
        self.margin = float(g('safety_margin_m', 0.0))
        self.escape_floor = float(g('escape_floor_m', 0.32))
        self.min_forward_v = float(g('min_forward_v', 0.08))
        self.clear_cap = float(g('clear_cap_m', 1.5))
        self.path_norm = float(g('path_norm_m', 1.0))
        self.passthrough = float(g('passthrough_clear_m', 1.0))
        # the window is evaluated over window_time_s (not one control period): from rest a
        # 0.1 s window holds only 0..0.05 m/s and the clearance term then keeps the rover
        # standing; the core rate-limits the OUTPUT to acc_v / acc_w per control period.
        self.window_time = max(1.0 / self.rate, float(g('window_time_s', 0.5)))

    @property
    def need(self):
        return self.radius + self.margin

    def window(self, v0, w0, v_cap=None):
        dt = self.window_time
        vmax = self.v_max if v_cap is None else min(self.v_max, v_cap)
        v_hi = min(vmax, v0 + self.acc_v * dt)
        v_lo = max(0.0, min(v0 - self.dec_v * dt, v_hi))
        w_lo = max(-self.w_max, w0 - self.acc_w * dt)
        w_hi = min(self.w_max, w0 + self.acc_w * dt)
        return v_lo, v_hi, w_lo, w_hi

    def rollout(self, V, W):
        steps = max(1, int(round(self.horizon / self.sim_dt)))
        t = np.arange(1, steps + 1) * self.sim_dt
        TH = W[:, None] * t[None, :]
        small = np.abs(W) < 1e-6
        Ws = np.where(small, 1.0, W)
        X = np.where(small[:, None], V[:, None] * t[None, :], (V / Ws)[:, None] * np.sin(TH))
        Y = np.where(small[:, None], 0.0, (V / Ws)[:, None] * (1.0 - np.cos(TH)))
        return X, Y, TH

    def clearance(self, X, Y, P):
        if len(P) == 0:
            return np.full(X.shape[0], np.inf)
        d = np.hypot(X[:, :, None] - P[None, None, :, 0], Y[:, :, None] - P[None, None, :, 1])
        return d.min(axis=(1, 2))

    def required_clearance(self, P):
        """robot_radius (+margin); if the rover is ALREADY closer than that (e.g. after a
        recovery), trajectories that get no closer than now are allowed (escape)."""
        need = self.need
        if len(P):
            d0 = float(np.hypot(P[:, 0], P[:, 1]).min())
            if d0 < need:
                need = max(self.escape_floor, d0 - 0.02)
        return need

    def plan(self, v0, w0, pts, goal, path_pts, ref, weights, v_cap=None, allow_passthrough=True):
        P = np.asarray(pts, dtype=float).reshape(-1, 2)
        v_lo, v_hi, w_lo, w_hi = self.window(v0, w0, v_cap)
        vs = np.linspace(v_lo, v_hi, self.nv)
        ws = np.linspace(w_lo, w_hi, self.nw)
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]
        v_ref = min(max(ref[0], v_lo), v_hi)
        w_ref = min(max(ref[1], w_lo), w_hi)
        V = np.concatenate(([v_ref], V))
        W = np.concatenate(([w_ref], W))
        X, Y, TH = self.rollout(V, W)
        clear = self.clearance(X, Y, P)
        need = self.required_clearance(P)
        ok = clear >= need
        ref_clear = float(clear[0])
        if not ok.any():
            return DWAResult(0.0, 0.0, False, False, float(np.max(clear)), 0, ref_clear, False)
        forward_ok = bool((ok & (V >= self.min_forward_v)).any())
        if allow_passthrough and ok[0] and ref_clear >= self.passthrough:
            return DWAResult(float(V[0]), float(W[0]), True, forward_ok, ref_clear,
                             int(ok.sum()), ref_clear, True)

        wt = dict((k, float(weights.get(k, 0.0))) for k in self.WEIGHT_KEYS)
        gx, gy = goal
        xe, ye, the = X[:, -1], Y[:, -1], TH[:, -1]
        cost = np.zeros(V.shape)
        if wt['ref']:
            cost += wt['ref'] * (np.abs(V - ref[0]) / self.v_max + np.abs(W - ref[1]) / (2.0 * self.w_max))
        if wt['path'] and path_pts is not None and len(path_pts):
            Q = np.asarray(path_pts, dtype=float).reshape(-1, 2)
            mid = X.shape[1] // 2
            de = np.hypot(xe[:, None] - Q[None, :, 0], ye[:, None] - Q[None, :, 1]).min(axis=1)
            dm = np.hypot(X[:, mid][:, None] - Q[None, :, 0], Y[:, mid][:, None] - Q[None, :, 1]).min(axis=1)
            cost += wt['path'] * np.clip(0.5 * (de + dm) / self.path_norm, 0.0, 1.5)
        dist_after = np.hypot(gx - xe, gy - ye)
        if wt['heading']:
            herr = np.abs((np.arctan2(gy - ye, gx - xe) - the + np.pi) % (2 * np.pi) - np.pi) / np.pi
            herr = np.where(dist_after < 0.2, 0.0, herr)
            cost += wt['heading'] * herr
        if wt['clear']:
            c = np.clip(clear, need, self.clear_cap)
            span = (1.0 / need - 1.0 / self.clear_cap) if self.clear_cap > need else 1.0
            cost += wt['clear'] * (1.0 / c - 1.0 / self.clear_cap) / span
        if wt['speed']:
            cost += wt['speed'] * (self.v_max - V) / self.v_max
        if wt['progress']:
            d0 = max(1e-3, math.hypot(gx, gy))
            cost += wt['progress'] * np.clip(dist_after / d0, 0.0, 2.0)
        cost = np.where(ok, cost, np.inf)
        i = int(np.argmin(cost))
        return DWAResult(float(V[i]), float(W[i]), True, forward_ok, float(clear[i]),
                         int(ok.sum()), ref_clear, False)

