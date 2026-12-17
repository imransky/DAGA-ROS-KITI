"""
kiti_wheel.py - the wheels of the KITI picture as honeycomb tyres. DISPLAY ONLY (numpy only).

The real KITI runs on airless "honeycomb" tyres: a solid tyre with a round crown and two rows of
round holes in each side wall, the holes of one row standing between those of the other
(kiti_description/One.3.24.jpg and Figure 1.jpg show them). Until v0.3.5 the picture had plain
cylinders. This file draws the tyre and its hub as two meshes, in the frame of one wheel:
origin in the middle of the wheel, the axle along Y, metres.

The SIZE is that of the cylinders they replace (the user's word of 2026-12-16: the size stays
what the 3D model has): outer radius 0.0768 m (kiti.xacro) and width 0.045 m. The tyre touches
exactly that radius on its centre line and exactly that width at its side walls, so the outline
of the robot, and with it config/nav/footprint.yaml, does not change.
The holes are drawn as pockets (not through the tyre), the tread is smooth: a likeness for the
picture, not a drawing of the tyre maker.

Three files, because an STL file has one colour and neither Gazebo (as the world is set up) nor
RViz draws shadows: seen straight from the side, the bottom of a hole is lit exactly like the
side wall round it and the holes would not be seen at all. So the inside of the holes is its
own part, drawn black, and the rubber round them is a dark grey.
"""
import numpy as np

WHEEL_RADIUS_M = 0.0768        # outer radius, from kiti_description/urdf/kiti.xacro
WHEEL_WIDTH_M = 0.045          # width over the side walls (the cylinders of v0.3.3 .. v0.3.5)
HOLES = 24                     # holes in one row, on one side
ROW_RADII = (0.046, 0.056, 0.066)   # inner edge of the inner row, between the rows, outer edge of the outer row
HOLE_RADII = (0.0028, 0.0036)  # hole radius of the inner and of the outer row
HOLE_DEPTH_M = 0.008
ALONG, ACROSS = 4, 2           # corner points of one hole cell along the row and across it
CROWN_STEPS = 12
HUB_STEPS = 48
TIRE_FILE, HOLES_FILE, HUB_FILE = 'kiti_wheel_tire.stl', 'kiti_wheel_holes.stl', 'kiti_wheel_hub.stl'
TIRE_NOTE = 'KITI honeycomb tyre, wheel frame (axle along Y), metres. kiti_wheel_make.py'
HOLES_NOTE = 'KITI honeycomb tyre, inside of the holes, wheel frame, metres. kiti_wheel_make'
HUB_NOTE = 'KITI wheel hub, wheel frame (axle along Y), metres. kiti_wheel_make.py'


def point(y, r, angle):
    """Point(s) of the wheel: `y` along the axle, `r` from it, `angle` [rad] round it (0 = forward, +x)."""
    y, r, angle = np.broadcast_arrays(np.asarray(y, dtype=float), r, angle)
    return np.stack([r * np.cos(angle), y, r * np.sin(angle)], axis=-1)


def strip(a, b, closed=True):
    """Triangles between two rows of points a, b (n, 3) that run side by side (a ring if closed)."""
    if closed:
        a, b = np.vstack([a, a[:1]]), np.vstack([b, b[:1]])
    return np.concatenate([np.stack([a[:-1], a[1:], b[1:]], axis=1), np.stack([a[:-1], b[1:], b[:-1]], axis=1)])


def turned_to(tri, hint):
    """The triangles (n, 3, 3), each turned round where its normal looks against `hint` (n, 3) or (3,)."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    wrong = np.einsum('ij,ij->i', n, np.broadcast_to(hint, n.shape)) < 0.0
    out = tri.copy()
    out[wrong] = tri[wrong][:, ::-1]
    return out


def tire(radius=WHEEL_RADIUS_M, width=WHEEL_WIDTH_M, holes=HOLES, rows=ROW_RADII, hole_radii=HOLE_RADII,
         depth=HOLE_DEPTH_M):
    """The whole tyre as triangles (n, 3, 3): rubber and holes together, a closed surface looking outwards."""
    return np.concatenate(tire_parts(radius, width, holes, rows, hole_radii, depth))


def tire_parts(radius=WHEEL_RADIUS_M, width=WHEEL_WIDTH_M, holes=HOLES, rows=ROW_RADII, hole_radii=HOLE_RADII,
               depth=HOLE_DEPTH_M):
    """
    The tyre in two sets of triangles: (rubber, inside of the holes). Together a closed surface.

    Side walls: flat rings at y = +-width/2 between rows[0] and rows[2], made of `holes` cells per
    row; every cell has a round pocket in its middle. The cells of the outer row are shifted by
    half a cell. Crown: half an ellipse from side wall to side wall, `radius` on the centre line.
    Bore: a tube at rows[0], hidden by the hub.
    """
    if not (0 < rows[0] < rows[1] < rows[2] < radius) or depth >= width / 2:
        raise ValueError('the hole rows do not fit this wheel')
    total = holes * ALONG                                   # corner points round the wheel
    ring = 2 * np.pi * np.arange(total) / total
    cell = 2 * np.pi / holes
    half = width / 2.0
    parts, inside = [], []
    for side in (1.0, -1.0):
        for row, (r_in, r_out, rho) in enumerate(zip(rows[:-1], rows[1:], hole_radii)):
            r_mid = 0.5 * (r_in + r_out)
            if rho >= 0.5 * (r_out - r_in) or rho >= 0.5 * cell * r_mid:
                raise ValueError('a hole of %.4f m does not fit its cell' % rho)
            # the rim of one cell, as steps along the row (in cells) and across it (0 .. 1), once round
            u = np.concatenate([np.linspace(0, 1, ALONG + 1)[:-1], np.ones(ACROSS),
                                np.linspace(1, 0, ALONG + 1)[:-1], np.zeros(ACROSS)])
            v = np.concatenate([np.zeros(ALONG), np.linspace(0, 1, ACROSS + 1)[:-1],
                                np.ones(ALONG), np.linspace(1, 0, ACROSS + 1)[:-1]])
            turn = np.arctan2((v - 0.5) * (r_out - r_in), (u - 0.5) * cell * r_mid)
            for k in range(holes):
                start = (k + 0.5 * row) * cell
                rim = point(side * half, r_in + v * (r_out - r_in), start + u * cell)
                centre = start + 0.5 * cell
                hole_r, hole_a = r_mid + rho * np.sin(turn), centre + rho * np.cos(turn) / r_mid
                top, low = point(side * half, hole_r, hole_a), point(side * (half - depth), hole_r, hole_a)
                middle = point(side * (half - depth), r_mid, centre)
                face = turned_to(strip(rim, top), [0.0, side, 0.0])
                wall = strip(top, low)
                wall = turned_to(wall, middle - wall.mean(axis=1))          # looks into the pocket
                floor = np.stack([np.broadcast_to(middle, low.shape), low, np.roll(low, -1, axis=0)], axis=1)
                parts.append(face)
                inside += [wall, turned_to(floor, [0.0, side, 0.0])]
    # crown: from the left side wall over the centre line to the right one
    t = np.linspace(0.0, np.pi, CROWN_STEPS + 1)
    ys, rs = half * np.cos(t), rows[2] + (radius - rows[2]) * np.sin(t)
    for i in range(CROWN_STEPS):
        s = strip(point(ys[i], rs[i], ring), point(ys[i + 1], rs[i + 1], ring))
        c = s.mean(axis=1)
        axis_circle = np.stack([c[:, 0], np.zeros(len(c)), c[:, 2]], axis=1)
        axis_circle *= (rows[2] / np.maximum(np.hypot(c[:, 0], c[:, 2]), 1e-12))[:, None]
        parts.append(turned_to(s, c - axis_circle * 0.9))
    bore = strip(point(half, rows[0], ring), point(-half, rows[0], ring))
    c = bore.mean(axis=1)
    parts.append(turned_to(bore, -np.stack([c[:, 0], np.zeros(len(c)), c[:, 2]], axis=1)))
    return np.concatenate(parts), np.concatenate(inside)


def hub(width=WHEEL_WIDTH_M, rim=ROW_RADII[0] + 0.0005, steps=HUB_STEPS):
    """
    The hub as triangles (n, 3, 3), a closed surface looking outwards: a dished disc with a boss
    round the axle, the same on both sides. Its rim sits half a millimetre inside the tyre.
    """
    h_rim, h_dish, h_boss = width / 2 - 0.003, 0.007, 0.016
    side = [(h_boss, 0.0), (h_boss, 0.012), (h_dish, 0.017), (h_dish, 0.037), (h_rim, 0.041), (h_rim, rim)]
    profile = np.array(side + [(-y, r) for y, r in reversed(side)])
    ring = 2 * np.pi * np.arange(steps) / steps
    parts = []
    for (y0, r0), (y1, r1) in zip(profile[:-1], profile[1:]):
        if r0 == 0.0:                                       # a cap on the axle: a fan
            edge = point(y1, r1, ring)
            parts.append(np.stack([np.broadcast_to(point(y0, 0.0, 0.0), edge.shape), np.roll(edge, -1, axis=0), edge], axis=1))
        elif r1 == 0.0:
            edge = point(y0, r0, ring)
            parts.append(np.stack([np.broadcast_to(point(y1, 0.0, 0.0), edge.shape), edge, np.roll(edge, -1, axis=0)], axis=1))
        else:
            parts.append(strip(point(y0, r0, ring), point(y1, r1, ring)))
    tri = np.concatenate(parts)
    if volume(tri) < 0.0:
        tri = tri[:, ::-1]
    return tri


def volume(tri):
    """Volume inside a closed surface that looks outwards (minus that, if it looks inwards)."""
    return float(np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6.0)


def open_edges(tri, grain=1e-7):
    """
    How many edges of the triangles are not shared by exactly two triangles that run along them
    in opposite directions. 0 = a closed surface that looks one way everywhere.
    """
    _, idx = np.unique(np.round(tri.reshape(-1, 3) / grain).astype(np.int64), axis=0, return_inverse=True)
    idx = idx.reshape(-1, 3)
    edges = np.concatenate([idx[:, [0, 1]], idx[:, [1, 2]], idx[:, [2, 0]]])
    edges = edges[edges[:, 0] != edges[:, 1]]
    forward = {}
    for a, b in map(tuple, edges):
        forward[(a, b)] = forward.get((a, b), 0) + 1
    return sum(1 for (a, b), n in forward.items() if n != 1 or forward.get((b, a), 0) != 1)
