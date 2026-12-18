"""costgrid.py - read-only view of the costmap that costmap_2d publishes (no ROS).

costmap_2d publishes nav_msgs/OccupancyGrid with: 0 free, 1..98 inflated cost,
99 inscribed (253), 100 lethal (254 = a cell that holds a LiDAR obstacle), -1 unknown.
The supervisor only LOOKS at it (is the DAGA route blocked? where is the blocker? which
cells can DWA stand on and reach?); nothing is planned on it.

dwa_local_planner (ROS navigation 1.17, base_local_planner/map_grid.cpp) treats LETHAL,
INSCRIBED and unknown cells as walls of its own distance grids, which spread through the
4 neighbours of a cell. A DWA target that lies deeper than one cell in such cells, or that
is not connected to the rover through free cells, makes DWA reject EVERY trajectory
("DWA planner failed to produce path"). reachable() / nearest_true() answer exactly that
question, so that the supervisor can hand DWA a target it accepts.
"""
import math

import numpy as np

LETHAL = 100
INSCRIBED = 99


class CostGrid(object):
    def __init__(self, data, width, height, resolution, origin_x, origin_y, frame_id='odom'):
        self.w, self.h = int(width), int(height)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)
        self.frame_id = frame_id
        self.a = np.asarray(data, dtype=np.int16).reshape(self.h, self.w)

    @classmethod
    def from_msg(cls, m):
        return cls(m.data, m.info.width, m.info.height, m.info.resolution,
                   m.info.origin.position.x, m.info.origin.position.y, m.header.frame_id)

    def contains(self, x, y):
        return self.ox <= x < self.ox + self.w * self.res and self.oy <= y < self.oy + self.h * self.res

    def cost_at(self, pts):
        """Cost of each world point (M,2); -2 for points outside the grid."""
        P = np.asarray(pts, dtype=float).reshape(-1, 2)
        ix = np.floor((P[:, 0] - self.ox) / self.res).astype(int)
        iy = np.floor((P[:, 1] - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        out = np.full(len(P), -2, dtype=np.int16)
        out[ok] = self.a[iy[ok], ix[ok]]
        return out

    def cell_of(self, x, y):
        """(ix, iy) of the cell that holds the world point, or None outside the grid."""
        ix = int(math.floor((x - self.ox) / self.res))
        iy = int(math.floor((y - self.oy) / self.res))
        if 0 <= ix < self.w and 0 <= iy < self.h:
            return ix, iy
        return None

    def standable(self, max_cost=INSCRIBED - 1):
        """Bool (h, w): cells where the centre of the rover may be (0 <= cost <= max_cost)."""
        return (self.a >= 0) & (self.a <= max_cost)

    def reachable(self, x, y, max_cost=INSCRIBED - 1, start_radius=0.0):
        """Bool (h, w): cells connected to the cell of (x, y) through 4-neighbour cells with
        0 <= cost <= max_cost: the flood fill of dwa_local_planner's own grid, nothing more
        (no path is built). If the start cell itself is not standable, the closest standable
        cell within start_radius is the start. Second value: False when there is no start."""
        ok = self.standable(max_cost)
        out = np.zeros((self.h, self.w), dtype=bool)
        c = self.cell_of(x, y)
        if c is None:
            return out, False
        ix, iy = c
        if not ok[iy, ix]:
            q = self.nearest_true(ok, x, y, start_radius) if start_radius > 0.0 else None
            if q is None:
                return out, False
            ix, iy = self.cell_of(q[0], q[1])
        W = self.w + 2
        pad = np.zeros((self.h + 2, W), dtype=bool)
        pad[1:-1, 1:-1] = ok
        free = pad.ravel().tolist()
        seen = bytearray(len(free))
        i0 = (iy + 1) * W + ix + 1
        seen[i0] = 1
        stack = [i0]
        pop, push = stack.pop, stack.append
        while stack:
            i = pop()
            for j in (i - 1, i + 1, i - W, i + W):
                if free[j] and not seen[j]:
                    seen[j] = 1
                    push(j)
        out[:, :] = np.frombuffer(seen, dtype=np.uint8).reshape(self.h + 2, W)[1:-1, 1:-1] > 0
        return out, True

    def mask_at(self, mask, pts):
        """mask value at each world point (M,2); False outside the grid."""
        P = np.asarray(pts, dtype=float).reshape(-1, 2)
        ix = np.floor((P[:, 0] - self.ox) / self.res).astype(int)
        iy = np.floor((P[:, 1] - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        out = np.zeros(len(P), dtype=bool)
        out[ok] = mask[iy[ok], ix[ok]]
        return out

    def nearest_true(self, mask, x, y, radius, prefer=None, prefer_w=0.0):
        """Centre (x, y) of the True cell of mask closest to the world point, within radius;
        None if there is none. prefer=(px, py) with prefer_w adds prefer_w * distance to that
        point to the ranking (used to take the rover's side of an obstacle)."""
        r = int(math.ceil(radius / self.res)) + 1
        cx = int(math.floor((x - self.ox) / self.res))
        cy = int(math.floor((y - self.oy) / self.res))
        x0, x1 = max(0, cx - r), min(self.w, cx + r + 1)
        y0, y1 = max(0, cy - r), min(self.h, cy + r + 1)
        if x0 >= x1 or y0 >= y1:
            return None
        iy, ix = np.nonzero(mask[y0:y1, x0:x1])
        if not len(ix):
            return None
        px = self.ox + (ix + x0 + 0.5) * self.res
        py = self.oy + (iy + y0 + 0.5) * self.res
        d = np.hypot(px - x, py - y)
        m = d <= radius
        if not m.any():
            return None
        px, py, d = px[m], py[m], d[m]
        rank = d if prefer is None else d + prefer_w * np.hypot(px - prefer[0], py - prefer[1])
        k = int(np.argmin(rank))
        return float(px[k]), float(py[k])

    def lethal_points(self, x=None, y=None, radius=None):
        """World coordinates (K,2) of the centres of the lethal cells (within radius of x, y)."""
        iy, ix = np.nonzero(self.a >= LETHAL)
        P = np.stack((self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res), axis=1)
        if radius is not None and len(P):
            P = P[np.hypot(P[:, 0] - x, P[:, 1] - y) <= radius]
        return P


def grid_from_points(points, cx, cy, size=8.0, res=0.05, frame_id='odom'):
    """Test helper: an empty grid centred on (cx, cy) with the given world points lethal."""
    n = int(round(size / res))
    g = CostGrid(np.zeros(n * n, dtype=np.int16), n, n, res, cx - size / 2.0, cy - size / 2.0, frame_id)
    P = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(P):
        ix = np.floor((P[:, 0] - g.ox) / res).astype(int)
        iy = np.floor((P[:, 1] - g.oy) / res).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        g.a[iy[ok], ix[ok]] = LETHAL
    return g


def inflate(grid, inscribed_radius, inflation_radius=None, scaling=4.0):
    """Test helper: what costmap_2d's inflation layer does to the lethal cells of grid:
    99 within inscribed_radius of a lethal cell, then a cost that decays to inflation_radius."""
    L = grid.lethal_points()
    if not len(L):
        return grid
    iy, ix = np.mgrid[0:grid.h, 0:grid.w]
    cx = grid.ox + (ix + 0.5) * grid.res
    cy = grid.oy + (iy + 0.5) * grid.res
    d = np.full((grid.h, grid.w), np.inf)
    for k in range(0, len(L), 256):
        part = L[k:k + 256]
        d = np.minimum(d, np.hypot(cx[..., None] - part[:, 0], cy[..., None] - part[:, 1]).min(axis=2))
    a = grid.a
    lethal = a >= LETHAL
    a[(d <= inscribed_radius) & ~lethal] = INSCRIBED
    if inflation_radius is not None:
        m = (d > inscribed_radius) & (d <= inflation_radius)
        c = 252.0 * np.exp(-scaling * (d[m] - inscribed_radius))
        a[m] = np.maximum(a[m], np.clip(1 + np.round((c - 1.0) * 97.0 / 251.0), 1, 98).astype(np.int16))
    return grid
