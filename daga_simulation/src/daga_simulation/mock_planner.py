"""
mock_planner.py - Ubuntu-only STAND-IN planner for the mock MATLAB bridge.

*** THIS IS NOT DAGA. ***

It exists only so the ROS / MAVROS / ArduRover SITL / Gazebo plumbing can be
exercised without the Windows MATLAB host. It uses 8-connected A* (with a small
mock-only penalty for cells touching walls) on the same occupancy grid (with the same diagonal corner rule as DAGA_plan.m's
takeAction) followed by the same rectangle-free waypoint thinning that
DAGA_plan.m applies in GenerateSmoothPath. Results obtained with this
planner must never be reported as DAGA planning results.
"""

import heapq
import math

MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


def _free(G, r, c):
    n = len(G)
    return 1 <= r <= n and 1 <= c <= len(G[0]) and G[r - 1][c - 1] == 0


def _wall_penalty(G, r, c):
    """Mock-only: prefer cells not touching walls (the rover is 0.6 m wide)."""
    k = 0
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            if (dr or dc) and not _free(G, r + dr, c + dc):
                k += 1
    return 0.5 * k


def astar(G, start, goal):
    start, goal = tuple(start), tuple(goal)
    if not _free(G, *start) or not _free(G, *goal):
        raise ValueError('start/goal on obstacle')
    openq = [(0.0, start)]
    g = {start: 0.0}
    parent = {start: None}
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == goal:
            break
        r, c = cur
        for dr, dc in MOVES:
            nr, nc = r + dr, c + dc
            if not _free(G, nr, nc):
                continue
            if dr and dc and not (_free(G, r + dr, c) and _free(G, r, c + dc)):
                continue
            ng = g[cur] + math.hypot(dr, dc) + _wall_penalty(G, nr, nc)
            if ng < g.get((nr, nc), float('inf')):
                g[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                h = math.hypot(nr - goal[0], nc - goal[1])
                heapq.heappush(openq, (ng + h, (nr, nc)))
    if goal not in parent:
        raise RuntimeError('mock A*: no path')
    path = []
    p = goal
    while p is not None:
        path.append(p)
        p = parent[p]
    return path[::-1]


def rectangle_free(G, r1, c1, r2, c2):
    for r in range(min(r1, r2), max(r1, r2) + 1):
        for c in range(min(c1, c2), max(c1, c2) + 1):
            if G[r - 1][c - 1] != 0:
                return False
    return True


def thin(G, path):
    """Same rule as DAGA_plan.m GenerateSmoothPath (rectangle between j and j+2 free)."""
    p = list(path)
    j = 0
    while j <= len(p) - 3:
        (r1, c1), (r3, c3) = p[j], p[j + 2]
        if rectangle_free(G, r1, c1, r3, c3):
            del p[j + 1]
        else:
            j += 1
    return p


def plan(G, start, goal):
    return thin(G, astar(G, start, goal))
