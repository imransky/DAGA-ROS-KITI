"""route.py - dense path built from the DAGA waypoints (local ENU metres, no ROS).

* consecutive duplicate waypoints are merged,
* the polyline is densified to one point every ~step m (vertices are kept),
* every dense point carries its arc length s, the heading of its segment and a
  windowed curvature (heading change over ~curv_window m; a sharp DAGA corner of
  90 deg gives (pi/2)/window instead of infinity),
* every ORIGINAL waypoint keeps its arc length (wp_s) for waypoint progress.
"""
import math

import numpy as np

from .geo import wrap


class Route(object):
    def __init__(self, waypoints, step=0.10, curv_window=1.0, min_seg=0.02):
        pts = [(float(p[0]), float(p[1])) for p in waypoints]
        if len(pts) < 1:
            raise ValueError('empty route')
        verts = [pts[0]]
        vert_of_input = [0]
        for p in pts[1:]:
            if math.hypot(p[0] - verts[-1][0], p[1] - verts[-1][1]) >= min_seg:
                verts.append(p)
            vert_of_input.append(len(verts) - 1)
        if len(verts) < 2:
            raise ValueError('route needs at least 2 distinct points')
        self.step = float(step)
        self.curv_window = float(curv_window)
        self.vertices = np.asarray(verts, dtype=float)
        self.n_input = len(pts)

        # segments
        seg_vec = np.diff(self.vertices, axis=0)
        seg_len = np.hypot(seg_vec[:, 0], seg_vec[:, 1])
        seg_head = np.arctan2(seg_vec[:, 1], seg_vec[:, 0])
        # unwrapped heading so that a corner gives the real turn angle (<= 180 deg)
        unwrapped = [seg_head[0]]
        for h in seg_head[1:]:
            unwrapped.append(unwrapped[-1] + wrap(h - unwrapped[-1]))
        self.seg_s0 = np.concatenate(([0.0], np.cumsum(seg_len)[:-1]))
        self.seg_len = seg_len
        self.seg_head = seg_head
        self.seg_head_u = np.asarray(unwrapped)
        self.vertex_s = np.concatenate(([0.0], np.cumsum(seg_len)))
        self.length = float(self.vertex_s[-1])

        # densify
        xy, ss, seg_idx = [], [], []
        for k in range(len(seg_len)):
            a, b, L = self.vertices[k], self.vertices[k + 1], seg_len[k]
            n = max(1, int(math.ceil(L / self.step)))
            for j in range(n):
                t = j / float(n)
                xy.append(a + t * (b - a))
                ss.append(self.seg_s0[k] + t * L)
                seg_idx.append(k)
        xy.append(self.vertices[-1])
        ss.append(self.length)
        seg_idx.append(len(seg_len) - 1)
        self.xy = np.asarray(xy, dtype=float)
        self.s = np.asarray(ss, dtype=float)
        self.seg_of_point = np.asarray(seg_idx, dtype=int)
        self.heading = self.seg_head[self.seg_of_point]
        self.curv = np.array([self.curvature_at(s) for s in self.s])

        # original waypoints -> arc length of their vertex
        self.wp_s = np.asarray([self.vertex_s[v] for v in vert_of_input], dtype=float)
        self.wp_xy = np.asarray(pts, dtype=float)

    # ------------------------------------------------------------------ geometry
    def _heading_u_at(self, s):
        s = min(max(s, 0.0), self.length)
        k = int(np.searchsorted(self.seg_s0, s, side='right')) - 1
        k = min(max(k, 0), len(self.seg_head_u) - 1)
        return self.seg_head_u[k]

    def heading_at(self, s):
        return wrap(self._heading_u_at(s))

    def curvature_at(self, s):
        """Signed windowed curvature (1/m), + = turning left."""
        h = 0.5 * self.curv_window
        a, b = max(0.0, s - h), min(self.length, s + h)
        if b - a < 1e-6:
            return 0.0
        return (self._heading_u_at(b) - self._heading_u_at(a)) / self.curv_window

    def max_abs_curvature(self, s0, s1):
        lo = int(np.searchsorted(self.s, max(0.0, s0), side='left'))
        hi = int(np.searchsorted(self.s, min(self.length, s1), side='right'))
        if hi <= lo:
            return abs(self.curvature_at(s0))
        return float(np.max(np.abs(self.curv[lo:hi])))

    def point_at(self, s):
        s = min(max(s, 0.0), self.length)
        i = int(np.searchsorted(self.s, s, side='left'))
        if i <= 0:
            return float(self.xy[0, 0]), float(self.xy[0, 1])
        if i >= len(self.s):
            return float(self.xy[-1, 0]), float(self.xy[-1, 1])
        s0, s1 = self.s[i - 1], self.s[i]
        t = 0.0 if s1 - s0 < 1e-9 else (s - s0) / (s1 - s0)
        p = self.xy[i - 1] + t * (self.xy[i] - self.xy[i - 1])
        return float(p[0]), float(p[1])

    def points_between(self, s0, s1):
        lo = int(np.searchsorted(self.s, max(0.0, s0), side='left'))
        hi = int(np.searchsorted(self.s, min(self.length, s1), side='right'))
        return self.xy[lo:max(hi, lo + 1)]

    def project(self, x, y, s_hint=None, back=0.5, fwd=3.0):
        """Closest point of the path to (x, y).

        s_hint None: whole path, preferring the EARLIEST part of the path that is
        within 0.5 m of the best distance (a path that comes back near itself does
        not make the rover skip ahead). Otherwise only [s_hint-back, s_hint+fwd],
        so the projection can only move forward along the path.
        Returns (s, distance, signed cross-track (+ = rover left of path), index)."""
        if s_hint is None:
            lo, hi = 0, len(self.s)
        else:
            lo = int(np.searchsorted(self.s, max(0.0, s_hint - back), side='left'))
            hi = int(np.searchsorted(self.s, min(self.length, s_hint + fwd), side='right'))
            hi = max(hi, lo + 1)
        d2 = (self.xy[lo:hi, 0] - x) ** 2 + (self.xy[lo:hi, 1] - y) ** 2
        j = int(np.argmin(d2))
        if s_hint is None:
            tol = (math.sqrt(d2[j]) + 0.5) ** 2
            j = int(np.argmax(d2 <= tol))           # first point inside the tolerance
            while j + 1 < len(d2) and d2[j + 1] <= d2[j]:
                j += 1                              # slide down to the local minimum
        i = lo + j
        best = None
        for a in (i - 1, i):
            if a < 0 or a + 1 >= len(self.s):
                continue
            p0, p1 = self.xy[a], self.xy[a + 1]
            v = p1 - p0
            L2 = float(v[0] * v[0] + v[1] * v[1])
            t = 0.0 if L2 < 1e-12 else min(1.0, max(0.0, ((x - p0[0]) * v[0] + (y - p0[1]) * v[1]) / L2))
            px, py = p0[0] + t * v[0], p0[1] + t * v[1]
            d = math.hypot(x - px, y - py)
            if best is None or d < best[1]:
                s_p = self.s[a] + t * (self.s[a + 1] - self.s[a])
                h = self.heading[a]
                cte = -(x - px) * math.sin(h) + (y - py) * math.cos(h)
                best = (float(s_p), d, cte, a)
        if best is None:      # single-point window at the very end
            px, py = self.xy[i]
            d = math.hypot(x - px, y - py)
            h = self.heading[min(i, len(self.heading) - 1)]
            best = (float(self.s[i]), d, -(x - px) * math.sin(h) + (y - py) * math.cos(h), i)
        return best

    def distance_to_path(self, pts, s0, s1):
        """Distance of each point (M,2) to the dense path between s0 and s1, and the s
        of the closest dense point (resolution ~step)."""
        lo = int(np.searchsorted(self.s, max(0.0, s0), side='left'))
        hi = int(np.searchsorted(self.s, min(self.length, s1), side='right'))
        hi = max(hi, lo + 1)
        P = np.asarray(pts, dtype=float).reshape(-1, 2)
        if len(P) == 0:
            return np.zeros(0), np.zeros(0)
        seg = self.xy[lo:hi]
        d = np.hypot(P[:, None, 0] - seg[None, :, 0], P[:, None, 1] - seg[None, :, 1])
        k = np.argmin(d, axis=1)
        return d[np.arange(len(P)), k], self.s[lo:hi][k]
