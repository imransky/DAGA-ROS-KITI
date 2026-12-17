"""simworld.py - tiny kinematic test world (no ROS): boxes / circles, a ray-cast LiDAR, the
static DAGA map as boxes and a unicycle rover with first-order speed / turn-rate lag.
Used by the offline tests and by sim_fake_fcu.py (kinematic test without Gazebo / SITL).
It is a TEST tool: nothing here runs on the Jetson.
"""
import math
import os
import sys

import numpy as np

from . import geo
from .collision import KITI_FRONT_M, KITI_HALF_WIDTH_M, KITI_REAR_M

HERE = os.path.dirname(os.path.abspath(__file__))
# KITI as built (config/nav/footprint.yaml): front and rear measured from base_link
ROVER_FRONT, ROVER_REAR, ROVER_HALF_WID = KITI_FRONT_M, KITI_REAR_M, KITI_HALF_WIDTH_M


class World(object):
    """Oriented boxes (cx, cy, hx, hy, theta) and circles (cx, cy, r) in local ENU."""

    def __init__(self):
        self.boxes = np.zeros((0, 5))
        self.circles = np.zeros((0, 3))

    def add_box(self, cx, cy, hx, hy, th):
        self.boxes = np.vstack((self.boxes, [cx, cy, hx, hy, th]))

    def add_circle(self, cx, cy, r):
        self.circles = np.vstack((self.circles, [cx, cy, r]))

    def near(self, x, y, R):
        b = self.boxes[np.hypot(self.boxes[:, 0] - x, self.boxes[:, 1] - y) < R + 1.0] if len(self.boxes) else self.boxes
        c = self.circles[np.hypot(self.circles[:, 0] - x, self.circles[:, 1] - y) < R + 1.0] if len(self.circles) else self.circles
        return b, c

    def raycast(self, ox, oy, angles, rmax):
        b, c = self.near(ox, oy, rmax)
        dx, dy = np.cos(angles), np.sin(angles)
        best = np.full(len(angles), np.inf)
        if len(b):                               # all boxes at once: (boxes, beams) arrays
            ct, st = np.cos(b[:, 4]), np.sin(b[:, 4])
            px = ct * (ox - b[:, 0]) + st * (oy - b[:, 1])
            py = -st * (ox - b[:, 0]) + ct * (oy - b[:, 1])
            ux = ct[:, None] * dx[None, :] + st[:, None] * dy[None, :]
            uy = -st[:, None] * dx[None, :] + ct[:, None] * dy[None, :]
            ux = np.where(np.abs(ux) < 1e-12, 1e-12, ux)
            uy = np.where(np.abs(uy) < 1e-12, 1e-12, uy)
            hx, hy = b[:, 2], b[:, 3]
            t1, t2 = ((-hx - px)[:, None]) / ux, ((hx - px)[:, None]) / ux
            t3, t4 = ((-hy - py)[:, None]) / uy, ((hy - py)[:, None]) / uy
            tmin = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
            tmax = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
            hit = tmax >= np.maximum(tmin, 0.0)
            t = np.where(hit, np.where(tmin > 0, tmin, 0.0), np.inf)
            best = t.min(axis=0)
        for cx, cy, r in c:
            fx, fy = ox - cx, oy - cy
            bq = fx * dx + fy * dy
            cq = fx * fx + fy * fy - r * r
            disc = bq * bq - cq
            t = -bq - np.sqrt(np.maximum(disc, 0.0))
            hit = (disc >= 0) & (t > 0)
            best = np.where(hit & (t < best), t, best)
        best[best > rmax] = np.inf
        return best

    def min_body_distance(self, x, y, yaw):
        """Distance from the rover footprint (rectangle) to the nearest obstacle; <0 = contact."""
        n = 12
        c, s = math.cos(yaw), math.sin(yaw)
        perim = []
        for i in range(n + 1):
            f = -ROVER_REAR + (ROVER_FRONT + ROVER_REAR) * i / n
            perim += [(f, ROVER_HALF_WID), (f, -ROVER_HALF_WID)]
            g = -ROVER_HALF_WID + 2 * ROVER_HALF_WID * i / n
            perim += [(ROVER_FRONT, g), (-ROVER_REAR, g)]
        P = np.array(perim)
        W = np.stack((x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]), axis=1)
        b, cc = self.near(x, y, 2.0)
        best = np.inf
        for cx, cy, hx, hy, th in b:
            ct, st = math.cos(th), math.sin(th)
            qx = ct * (W[:, 0] - cx) + st * (W[:, 1] - cy)
            qy = -st * (W[:, 0] - cx) + ct * (W[:, 1] - cy)
            ox, oy = np.abs(qx) - hx, np.abs(qy) - hy
            outside = np.hypot(np.maximum(ox, 0), np.maximum(oy, 0))
            inside = np.minimum(np.maximum(ox, oy), 0.0)
            best = min(best, float((outside + inside).min()))
        for cx, cy, r in cc:
            best = min(best, float((np.hypot(W[:, 0] - cx, W[:, 1] - cy) - r).min()))
        return best

    def min_center_distance(self, x, y):
        b, cc = self.near(x, y, 3.0)
        best = np.inf
        for cx, cy, hx, hy, th in b:
            ct, st = math.cos(th), math.sin(th)
            qx, qy = ct * (x - cx) + st * (y - cy), -st * (x - cx) + ct * (y - cy)
            ox, oy = abs(qx) - hx, abs(qy) - hy
            best = min(best, math.hypot(max(ox, 0), max(oy, 0)) + min(max(ox, oy), 0.0))
        for cx, cy, r in cc:
            best = min(best, math.hypot(x - cx, y - cy) - r)
        return best


def add_daga_map(world, map_id):
    """Static DAGA map cells as boxes, if daga_simulation is importable.

    Each cell stands where the Gazebo world of daga_simulation has it
    (daga_geo.grid_to_gazebo), in metres east / north of the map's reference cell. Since
    2026-12-16 that is the place of the cell's DAGA lat/lon as the Pixhawk turns lat/lon into
    metres (ArduPilot's conversion), so the walls agree with the DAGA route that the supervisor
    turns into metres the same way. With an older daga_simulation this is exactly the former
    placement (WGS-84 metres).
    """
    try:
        from daga_simulation import daga_geo as g
    except ImportError:
        cand = os.path.join(HERE, '..', '..', '..', 'daga_simulation', 'src')
        sys.path.insert(0, os.path.normpath(cand))
        try:
            from daga_simulation import daga_geo as g
        except ImportError:
            return False
    cfg = g.map_config(map_id)
    cal = g.compute_calibration(cfg)
    G = g.load_binary_map(cfg)

    def cell(row, col):
        return np.array(g.gazebo_to_enu(*g.grid_to_gazebo(row, col, cfg, cal)))

    rr, rc = cfg['refGridRC']
    e0 = cell(rr, rc)
    er = cell(rr + 1, rc) - e0                      # one cell along +row
    ec = cell(rr, rc + 1) - e0                      # one cell along +column
    th = math.atan2(er[1], er[0])
    half_r, half_c = 0.5 * float(np.hypot(er[0], er[1])), 0.5 * float(np.hypot(ec[0], ec[1]))
    for r in range(len(G)):
        for c in range(len(G[r])):
            if G[r][c]:
                e, n = cell(r + 1, c + 1)
                world.add_box(float(e), float(n), half_r, half_c, th)
    return True


class Rover(object):
    def __init__(self, x, y, yaw, tau_v=0.3, tau_w=0.15, acc=1.0, wacc=3.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.v = self.w = 0.0
        self.tau_v, self.tau_w, self.acc, self.wacc = tau_v, tau_w, acc, wacc

    def step(self, v_cmd, w_cmd, dt):
        dv = (v_cmd - self.v) * min(1.0, dt / self.tau_v)
        dw = (w_cmd - self.w) * min(1.0, dt / self.tau_w)
        self.v += max(-self.acc * dt, min(self.acc * dt, dv))
        self.w += max(-self.wacc * dt, min(self.wacc * dt, dw))
        if abs(self.w) < 1e-6:
            self.x += self.v * dt * math.cos(self.yaw)
            self.y += self.v * dt * math.sin(self.yaw)
        else:
            r = self.v / self.w
            self.x += r * (math.sin(self.yaw + self.w * dt) - math.sin(self.yaw))
            self.y -= r * (math.cos(self.yaw + self.w * dt) - math.cos(self.yaw))
        self.yaw = geo.wrap(self.yaw + self.w * dt)
