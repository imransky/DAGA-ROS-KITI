#!/usr/bin/env python3
"""
offline_follow_test.py - test the follower logic WITHOUT ROS, roslaunch, Gazebo or SITL.

The SAME FollowerCore and scan preprocessing that guided_follower_node.py uses are driven
by a simple rover model (unicycle, first-order speed / turn-rate lag like ArduRover's
loops) and a simulated 2-D LiDAR (ray casting). The DAGA route is a real recorded one
(default: Map 1 mission 20261214_234513 initial route, 5 waypoints, ~55 m), and the
static DAGA map cells are added as obstacles when daga_simulation is available.

  python3 offline_follow_test.py                  # all scenarios
  python3 offline_follow_test.py --only S1 S4     # some
  python3 offline_follow_test.py --route <planned_path_initial.csv> --no-map

Scenarios
  S0 free path                      expect GOAL_REACHED, 0 reroutes
  S1 0.6 m box on the path          expect GOAL_REACHED, 0 reroutes, no contact
  S2 0.6 m box 0.3 m left of path   expect GOAL_REACHED, 0 reroutes, no contact
  S3 wall across the path           expect a DAGA REROUTE request with an obstacle, no contact
  S4 box on the goal                expect GOAL_BLOCKED (stop ~1.8 m clear), no reroute
  S5 pose dropout 2 s               expect STOP + RESUME, then GOAL_REACHED
  S6 start facing backwards         expect turn in place, GOAL_REACHED
Results: <out>/RESULTS.md, results.json and one PNG per scenario.
This is a kinematic check of the logic, not a replacement for the Gazebo/SITL test.
"""
import argparse
import csv
import datetime
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
try:
    from daga_guided_follower.follower_core import FollowerCore
except ImportError:
    sys.path.insert(0, os.path.join(HERE, '..', 'src'))
    from daga_guided_follower.follower_core import FollowerCore
from daga_guided_follower import geo
from daga_guided_follower.scan import scan_to_points

MAP1_REF = (23.876776053, 90.320386733)       # map 1 reference cell (49,11) since 2026-12-16 21:17
DEFAULT_ROUTE = [  # Map 1, mission 20261214_234513 (real MATLAB DAGA), initial route
    (23.876769444, 90.320416667), (23.876884938, 90.320454519), (23.876947494, 90.320468863),
    (23.876975241, 90.320608803), (23.877164695, 90.320622404)]

ROVER_HALF_LEN, ROVER_HALF_WID = 0.30, 0.28      # sim model footprint (0.60 x 0.56 m)


# ----------------------------------------------------------------------------- world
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
        for cx, cy, hx, hy, th in b:
            ct, st = math.cos(th), math.sin(th)
            px, py = ct * (ox - cx) + st * (oy - cy), -st * (ox - cx) + ct * (oy - cy)
            ux, uy = ct * dx + st * dy, -st * dx + ct * dy
            with np.errstate(divide='ignore', invalid='ignore'):
                ux = np.where(np.abs(ux) < 1e-12, 1e-12, ux)
                uy = np.where(np.abs(uy) < 1e-12, 1e-12, uy)
                t1, t2 = (-hx - px) / ux, (hx - px) / ux
                t3, t4 = (-hy - py) / uy, (hy - py) / uy
            tmin = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
            tmax = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
            hit = (tmax >= np.maximum(tmin, 0.0))
            t = np.where(tmin > 0, tmin, 0.0)
            best = np.where(hit & (t < best), t, best)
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
            f = -ROVER_HALF_LEN + 2 * ROVER_HALF_LEN * i / n
            perim += [(f, ROVER_HALF_WID), (f, -ROVER_HALF_WID)]
            g = -ROVER_HALF_WID + 2 * ROVER_HALF_WID * i / n
            perim += [(ROVER_HALF_LEN, g), (-ROVER_HALF_LEN, g)]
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
        cand = os.path.join(HERE, '..', '..', 'daga_simulation', 'src')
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


# ----------------------------------------------------------------------------- rover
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


# ----------------------------------------------------------------------------- run
def run(name, route_xy, world, setup, params, max_t=300.0, dt=0.02, rate=10.0, beams=800, rmax=25.0):
    core = FollowerCore(params)
    from daga_guided_follower.route import Route
    R0 = Route(route_xy, params.get('densify_step_m', 0.1))
    setup(R0, world)
    x0, y0 = route_xy[0]
    yaw0 = R0.heading_at(0.0) + setup.yaw_offset
    rover = Rover(x0, y0, yaw0)
    core.load_route(route_xy, 'initial', 1, 0.0, pose=(x0, y0, yaw0))
    angles_rel = -math.pi + 2 * math.pi * np.arange(beams) / beams
    cast_max = float(params.get('scan_use_max_m', 4.0)) + 1.0   # farther returns are dropped anyway
    t, next_ctl = 0.0, 0.0
    cmd = (0.0, 0.0)
    traj, events, reroutes = [], [], []
    min_body, min_center = np.inf, np.inf
    min_at = None
    contact = False
    end = None
    while t < max_t:
        if t >= next_ctl - 1e-9:
            next_ctl += 1.0 / rate
            lx = rover.x + 0.10 * math.cos(rover.yaw)
            ly = rover.y + 0.10 * math.sin(rover.yaw)
            rng = world.raycast(lx, ly, angles_rel + rover.yaw, cast_max)
            P = scan_to_points(rng, -math.pi, 2 * math.pi / beams, 0.2, rmax,
                               use_max=params.get('scan_use_max_m', 4.0), laser_x=0.10)
            dropout = setup.dropout and setup.dropout[0] <= t < setup.dropout[1]
            pose_age = (t - setup.dropout[0]) if dropout else 0.05
            out = core.step(t, (rover.x, rover.y, rover.yaw), pose_age, P, 0.05, True, rover.v)
            for e in out.events:
                events.append('%7.1f %s' % (t, e))
            if out.reroute:
                b = out.reroute['blocker']
                reroutes.append(dict(t=round(t, 1), reason=out.reroute['reason'],
                                     blocker_robot=None if b is None else [round(b[0], 2), round(b[1], 2)]))
            cmd = (out.v, out.w)
            if core.state == 'DONE' or core.state == 'REROUTE_WAIT':
                end = core.result or 'REROUTE_REQUESTED'
                if core.state == 'REROUTE_WAIT':
                    break
                if core.state == 'DONE':
                    # let the rover coast to a stop, then finish
                    for _ in range(int(1.0 / dt)):
                        rover.step(0.0, 0.0, dt)
                    traj.append((t, rover.x, rover.y, rover.yaw, 0.0, 0.0, core.state))
                    break
        rover.step(cmd[0], cmd[1], dt)
        t += dt
        mb = world.min_body_distance(rover.x, rover.y, rover.yaw)
        if mb < min_body:
            min_body, min_at = mb, (round(t, 1), round(rover.x, 2), round(rover.y, 2), core.state)
        min_center = min(min_center, world.min_center_distance(rover.x, rover.y))
        contact = contact or mb < 0.0
        traj.append((t, rover.x, rover.y, rover.yaw, cmd[0], cmd[1], core.state))
    gx, gy = route_xy[-1]
    st = core.status()
    tr = np.array([(a[1], a[2]) for a in traj])
    cte = np.array([abs(R0.project(px, py)[2]) for px, py in tr[::5]]) if len(tr) else np.zeros(1)
    res = dict(scenario=name, result=end or 'TIMEOUT', time_s=round(t, 1),
               final_goal_dist_m=round(math.hypot(rover.x - gx, rover.y - gy), 2),
               reroutes=len(reroutes), reroute_requests=reroutes, contact=bool(contact),
               min_body_clearance_m=None if not np.isfinite(min_body) else round(min_body, 2),
               min_center_clearance_m=None if not np.isfinite(min_center) else round(min_center, 2),
               min_body_at=min_at,
               cte_max_m=round(float(cte.max()), 2), cte_mean_m=round(float(cte.mean()), 2),
               avoid_episodes=sum(1 for e in events if 'AVOID_START' in e),
               recoveries=sum(1 for e in events if 'RECOVER #' in e),
               stale_stops=sum(1 for e in events if ' STOP stale' in e),
               final_state=st['state'])
    return res, traj, events, R0


class Setup(object):
    def __init__(self, fn=None, yaw_offset=0.0, dropout=None):
        self.fn, self.yaw_offset, self.dropout = fn, yaw_offset, dropout

    def __call__(self, route, world):
        if self.fn:
            self.fn(route, world)


def box_on_path(s, lateral=0.0, size=0.6, width=None):
    def f(route, world):
        x, y = route.point_at(s)
        h = route.heading_at(s)
        x -= lateral * math.sin(h)
        y += lateral * math.cos(h)
        world.add_box(x, y, size / 2, (width or size) / 2, h)
    return f


def box_on_goal(size=0.6):
    def f(route, world):
        x, y = route.point_at(route.length)
        world.add_box(x, y, size / 2, size / 2, route.heading_at(route.length))
    return f


SCENARIOS = {
    'S0': ('free path', Setup(), lambda r: r['result'] == 'GOAL_REACHED' and r['reroutes'] == 0 and not r['contact']),
    'S1': ('0.6 m box on the path at s=6 m', Setup(box_on_path(6.0)),
           lambda r: r['result'] == 'GOAL_REACHED' and r['reroutes'] == 0 and not r['contact']),
    'S2': ('0.6 m box 0.3 m left of the path at s=6 m', Setup(box_on_path(6.0, 0.3)),
           lambda r: r['result'] == 'GOAL_REACHED' and r['reroutes'] == 0 and not r['contact']),
    'S3': ('wall 8 m x 0.3 m across the path at s=6 m', Setup(box_on_path(6.0, 0.0, 0.3, 8.0)),
           lambda r: r['result'] == 'REROUTE_REQUESTED' and r['reroute_requests'] and
           r['reroute_requests'][0]['blocker_robot'] is not None and not r['contact']),
    'S4': ('0.6 m box on the goal', Setup(box_on_goal()),
           lambda r: r['result'] == 'GOAL_BLOCKED' and r['reroutes'] == 0 and not r['contact']),
    'S5': ('pose dropout 2 s at t=8 s', Setup(dropout=(8.0, 10.0)),
           lambda r: r['result'] == 'GOAL_REACHED' and r['stale_stops'] >= 1 and not r['contact']),
    'S6': ('start facing backwards', Setup(yaw_offset=math.pi),
           lambda r: r['result'] == 'GOAL_REACHED' and r['reroutes'] == 0 and not r['contact']),
}


def run_scenario(job):
    sid, route_xy, params, map_id, no_map, out = job
    desc, setup, check = SCENARIOS[sid]
    world = World()
    has_map = False if no_map else add_daga_map(world, map_id)
    res, traj, events, route = run(sid, route_xy, world, setup, params)
    res['scenario'] = sid
    res['description'] = desc
    res['static_map'] = has_map
    res['pass'] = bool(check(res))
    plot(os.path.join(out, '%s.png' % sid), sid, desc, route, traj, world, res)
    with open(os.path.join(out, '%s_events.txt' % sid), 'w') as f:
        f.write('\n'.join(events) + '\n')
    return res


def load_route_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return [(float(r['lat']), float(r['lon'])) for r in rows]


def plot(path, name, desc, route, traj, world, res):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Polygon, Circle
    except ImportError:
        return
    fig, (ax, az) = plt.subplots(1, 2, figsize=(12, 6.5))
    xs = [a[1] for a in traj]
    ys = [a[2] for a in traj]
    lo = np.array([min(min(xs), route.xy[:, 0].min()), min(min(ys), route.xy[:, 1].min())]) - 3
    hi = np.array([max(max(xs), route.xy[:, 0].max()), max(max(ys), route.xy[:, 1].max())]) + 3
    for cx, cy, hx, hy, th in world.boxes:
        if lo[0] - 2 < cx < hi[0] + 2 and lo[1] - 2 < cy < hi[1] + 2:
            c, s = math.cos(th), math.sin(th)
            pts = [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
            ax.add_patch(Polygon(pts, closed=True, color='0.55' if hx > 0.45 and abs(hx - hy) < 1e-6 else 'tab:red'))
    for cx, cy, r in world.circles:
        ax.add_patch(Circle((cx, cy), r, color='tab:red'))
    ax.plot(route.xy[:, 0], route.xy[:, 1], '--', color='tab:blue', lw=1, label='DAGA route (dense)')
    ax.plot(route.vertices[:, 0], route.vertices[:, 1], 'o', color='tab:blue', ms=4)
    ax.plot(xs, ys, color='tab:orange', lw=1.5, label='rover (offline model)')
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect('equal')
    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.set_title('%s %s\n%s  t=%.0f s  goal err %.2f m  min body clr %s m' % (
        name, desc, res['result'], res['time_s'], res['final_goal_dist_m'], res['min_body_clearance_m']), fontsize=9)
    ax.legend(loc='best', fontsize=8)
    ax.grid(alpha=0.3)
    # zoom on the closest approach (or the start)
    zc = res.get('min_body_at') or (0, xs[0], ys[0], '')
    for coll in list(ax.patches):
        pass
    for cx, cy, hx, hy, th in world.boxes:
        if abs(cx - zc[1]) < 5 and abs(cy - zc[2]) < 5:
            c, s = math.cos(th), math.sin(th)
            pts = [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
            az.add_patch(Polygon(pts, closed=True, color='0.55' if hx > 0.45 and abs(hx - hy) < 1e-6 else 'tab:red'))
    az.plot(route.xy[:, 0], route.xy[:, 1], '--', color='tab:blue', lw=1)
    az.plot(xs, ys, color='tab:orange', lw=1.5)
    for a in traj[::25]:
        c, s = math.cos(a[3]), math.sin(a[3])
        fp = [(a[1] + c * u - s * v, a[2] + s * u + c * v) for u, v in
              ((ROVER_HALF_LEN, ROVER_HALF_WID), (-ROVER_HALF_LEN, ROVER_HALF_WID),
               (-ROVER_HALF_LEN, -ROVER_HALF_WID), (ROVER_HALF_LEN, -ROVER_HALF_WID))]
        if abs(a[1] - zc[1]) < 3.5 and abs(a[2] - zc[2]) < 3.5:
            az.add_patch(Polygon(fp, closed=True, fill=False, ec='tab:green', lw=0.6))
    az.plot([zc[1]], [zc[2]], 'kx')
    az.set_xlim(zc[1] - 3, zc[1] + 3)
    az.set_ylim(zc[2] - 3, zc[2] + 3)
    az.set_aspect('equal')
    az.grid(alpha=0.3)
    az.set_title('zoom: closest approach t=%s s (%s), footprint every 0.5 s' % (zc[0], zc[3]), fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--route', help='planned_path_*.csv (wp,lat,lon) of a recorded mission')
    ap.add_argument('--map', type=int, default=1, help='DAGA map id for static obstacles (default 1)')
    ap.add_argument('--no-map', action='store_true', help='no static DAGA map obstacles')
    ap.add_argument('--only', nargs='*', help='scenario ids, e.g. S1 S4')
    ap.add_argument('--params', help='YAML file with follower parameters (e.g. config/follower.yaml)')
    ap.add_argument('--out', help='output folder (default <package>/results/offline/<time>)')
    ap.add_argument('--jobs', type=int, default=3, help='scenarios run in parallel (default 3)')
    a = ap.parse_args()

    params = {}
    if a.params:
        import yaml
        with open(a.params) as f:
            params = yaml.safe_load(f) or {}
        params = params.get('guided_follower', params)
    ll = load_route_csv(a.route) if a.route else DEFAULT_ROUTE
    ref = MAP1_REF
    if not a.no_map:
        try:
            from daga_simulation import daga_geo as g
            ref = g.map_config(a.map)['refGps']
        except ImportError:
            pass
    route_xy = [geo.ll_to_enu(ref[0], ref[1], la, lo) for la, lo in ll]
    out = a.out or os.path.join(HERE, '..', 'results', 'offline',
                                datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    out = os.path.normpath(out)
    os.makedirs(out, exist_ok=True)

    ids = [sid for sid in SCENARIOS if not a.only or sid in a.only]
    jobs = [(sid, route_xy, params, a.map, a.no_map, out) for sid in ids]
    if a.jobs > 1 and len(jobs) > 1:
        import multiprocessing
        with multiprocessing.Pool(min(a.jobs, len(jobs))) as pool:
            rows = pool.map(run_scenario, jobs)
    else:
        rows = [run_scenario(j) for j in jobs]
    for res in rows:
        print('%s %-45s %-4s %-18s t=%6.1fs goal=%5.2fm reroutes=%d avoid=%d rec=%d body_clr=%s cte_max=%.2f' % (
            res['scenario'], res['description'], 'PASS' if res['pass'] else 'FAIL', res['result'], res['time_s'],
            res['final_goal_dist_m'], res['reroutes'], res['avoid_episodes'], res['recoveries'],
            res['min_body_clearance_m'], res['cte_max_m']))
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(rows, f, indent=1)
    with open(os.path.join(out, 'RESULTS.md'), 'w') as f:
        f.write('# Offline follower test (no ROS / Gazebo / SITL)\n\n')
        f.write('Route: %s (%d waypoints). Static DAGA map: %s. Kinematic rover model, simulated 2-D LiDAR.\n\n'
                % (a.route or 'Map 1 mission 20261214_234513 initial route', len(ll),
                   'yes (map %d)' % a.map if rows and rows[0]['static_map'] else 'no'))
        f.write('| id | scenario | check | result | time s | goal err m | reroutes | AVOID | recover | min body clr m | cte max m |\n')
        f.write('|---|---|---|---|---|---|---|---|---|---|---|\n')
        for r in rows:
            f.write('| %s | %s | %s | %s | %.1f | %.2f | %d | %d | %d | %s | %.2f |\n' % (
                r['scenario'], r['description'], 'PASS' if r['pass'] else 'FAIL', r['result'], r['time_s'],
                r['final_goal_dist_m'], r['reroutes'], r['avoid_episodes'], r['recoveries'],
                r['min_body_clearance_m'], r['cte_max_m']))
    print('results: %s' % out)
    return 0 if all(r['pass'] for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
