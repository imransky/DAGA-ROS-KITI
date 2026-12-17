"""
kiti_paint.py - the blue band round the lower part of the KITI body, as a thin layer of paint.

DISPLAY ONLY, like the rest of the KITI look. No ROS in this file (numpy only).

The printed body shell of the KITI look is two STL files (Front_part_01, Body_rear_02) and an
STL file has no colours, so a part can only be drawn in one colour. On the robot, and in the
pictures of it (kiti_description/Figure 1.jpg and One.3.24.jpg), the lower part of that shell
is blue like the top cover: a band that goes round the body. On the side walls and at the rear
the upper edge of the band is not even a border between triangles of the STL files.

So the band is its own part of the picture: a copy of those pieces of the shell's outer skin
that are blue, lifted PAINT_GAP_M off the skin, written into one STL file in base_link (metres).
The shell files themselves are not changed and are still drawn whole, in the body colour.

Where the band is. base_link: +x forward, +y left, +z up. "Angle" is the direction seen from
the vertical line through the origin: 0 = straight ahead, 90 degrees = left, 180 = rear.

  * At the front, between and under the two lower front lights (the "eyes", two slanted
    openings in the shell): everything below the dividing line that the drawing of the shell
    already has there. In the STL file the triangles end at that line, so whole triangles are
    taken, none is cut.
  * Everywhere else (the front corners outside the eyes, both sides, the rear): the outer skin
    below the height of the outer tip of the eye openings. Triangles are cut at that height.
  * Only the skin itself. Above the wheels the wall is set back by about a centimetre (the
    wheel recess, with the speaker holes near the front): that wall keeps the body colour, as in
    the pictures. So on the sides the band is a stripe between the top of the recess and the
    band's upper edge, and at the front and the rear, where there is no recess, it reaches down
    to the lower edge of the shell.

The rear of the robot is on neither picture. That the band goes round the rear in the same way
as round the front is an assumption (see the README).
"""
import struct

import numpy as np

PAINT_GAP_M = 0.001            # how far the paint lies off the skin
SKIN_REF_Z = 0.24              # a height where the shell is nothing but its upright outer skin
SKIN_TOL_M = 0.0005            # "on the skin": not more than this far inside its outline
SKIN_AGREE = 0.7               # ... and looking the way the outline looks (cosine: within 45 degrees)
EYE_Z = (0.19, 0.23)           # the eye openings are looked for between these heights ...
EYE_ANGLE_DEG = (15.0, 45.0)   # ... and between these angles, on both sides
FRONT_SLACK_M = 0.0003         # a triangle of the front band may end this far above the tip
BAND_FILE = 'kiti_paint_lower_band.stl'
BAND_NOTE = 'KITI lower band paint, base_link, metres. Made by kiti_paint_make.py'   # the 80 bytes at its start
SHELL_PARTS = ('Front_part_01', 'Body_rear_02')    # the printed body shell in urdf/kiti_look.urdf


def unit_normals(tri):
    """Unit normals (n, 3) and areas (n,) of triangles (n, 3, 3)."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    length = np.linalg.norm(n, axis=1)
    return n / np.maximum(length, 1e-300)[:, None], 0.5 * length


def angle_deg(points):
    """Direction of points (..., 3) seen from the vertical axis, degrees: 0 ahead, 90 left."""
    return np.degrees(np.arctan2(points[..., 1], points[..., 0]))


def facing_out(tri, least=0.3, steepest=0.5):
    """
    Which triangles look away from the vertical axis and are not floors or ceilings.
    The inner side of the shell looks towards the axis and is left out by this.
    """
    n, area = unit_normals(tri)
    c = tri.mean(axis=1)
    r = np.hypot(c[:, 0], c[:, 1])
    radial = (n[:, 0] * c[:, 0] + n[:, 1] * c[:, 1]) / np.maximum(r, 1e-12)
    return (radial > least) & (np.abs(n[:, 2]) < steepest) & (area > 0.0)


def section(tri, z):
    """The line pieces (m, 2, 2) in which triangles cross the height z: x, y of both ends."""
    d = tri[:, :, 2] - (z + 1.3e-9)                     # never exactly through a corner point
    side = d > 0.0
    crossing = side.any(axis=1) & ~side.all(axis=1)
    t, d = tri[crossing], d[crossing]
    ends = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        cut = (d[:, i] > 0.0) != (d[:, j] > 0.0)
        with np.errstate(divide='ignore', invalid='ignore'):       # a level edge is not cut: its value is not used
            s = d[:, i] / (d[:, i] - d[:, j])
            p = t[:, i, :2] + s[:, None] * (t[:, j, :2] - t[:, i, :2])
        ends.append(np.where(cut[:, None], p, np.nan))
    ends = np.stack(ends, axis=1)                       # (m, 3, 2), one of the three is nan
    order = np.argsort(np.isnan(ends[:, :, 0]), axis=1, kind='stable')
    return np.take_along_axis(ends, order[:, :, None], axis=1)[:, :2]


def skin_radius(tri, z, angles_deg):
    """
    Distance of the outermost outward looking surface from the vertical axis at the height z,
    for each angle. NaN where there is none.
    """
    seg = section(tri[facing_out(tri)], z)
    if not len(seg):
        return np.full(len(angles_deg), np.nan)
    p0, e = seg[:, 0], seg[:, 1] - seg[:, 0]
    a = np.radians(np.asarray(angles_deg, dtype=float))
    out = np.full(len(a), np.nan)
    for k in range(0, len(a), 256):                     # in pieces, to keep the arrays small
        d = np.stack([np.cos(a[k:k + 256]), np.sin(a[k:k + 256])], axis=1)
        den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            r = (p0[None, :, 0] * e[None, :, 1] - p0[None, :, 1] * e[None, :, 0]) / den
            s = (p0[None, :, 0] * d[:, None, 1] - p0[None, :, 1] * d[:, None, 0]) / den
        ok = (np.abs(den) > 1e-15) & (s >= -1e-9) & (s <= 1.0 + 1e-9) & (r > 0.0)
        best = np.where(ok, r, -np.inf).max(axis=1)
        out[k:k + 256] = np.where(np.isfinite(best), best, np.nan)
    return out


def below(tri, z):
    """The pieces of triangles (n, 3, 3) that lie at or below the height z, as triangles."""
    d = tri[:, :, 2] - z
    inside = d <= 0.0
    count = inside.sum(axis=1)
    out = [tri[count == 3]]

    def turned(t, dd, first):
        """Corner number `first` of each triangle becomes its first corner; the sense is kept."""
        idx = (first[:, None] + np.arange(3)[None, :]) % 3
        return np.take_along_axis(t, idx[:, :, None], axis=1), np.take_along_axis(dd, idx, axis=1)

    one = count == 1                                    # one corner below: a smaller triangle
    if one.any():
        t, dd = turned(tri[one], d[one], np.argmax(inside[one], axis=1))
        p = t[:, 0] + (dd[:, 0] / (dd[:, 0] - dd[:, 1]))[:, None] * (t[:, 1] - t[:, 0])
        q = t[:, 0] + (dd[:, 0] / (dd[:, 0] - dd[:, 2]))[:, None] * (t[:, 2] - t[:, 0])
        out.append(np.stack([t[:, 0], p, q], axis=1))
    two = count == 2                                    # two corners below: four sides = two triangles
    if two.any():
        t, dd = turned(tri[two], d[two], np.argmin(inside[two], axis=1))
        p = t[:, 0] + (dd[:, 0] / (dd[:, 0] - dd[:, 1]))[:, None] * (t[:, 1] - t[:, 0])
        q = t[:, 0] + (dd[:, 0] / (dd[:, 0] - dd[:, 2]))[:, None] * (t[:, 2] - t[:, 0])
        out.append(np.stack([p, t[:, 1], t[:, 2]], axis=1))
        out.append(np.stack([p, t[:, 2], q], axis=1))
    return np.concatenate(out)


def eye_openings(tri, z=EYE_Z, angles_deg=EYE_ANGLE_DEG):
    """
    The two lower front light openings ("eyes") of the shell, found as holes in its outer skin.
    Returns {+1 (left): d, -1 (right): d} with d = dict(inner_deg, outer_deg, low, high):
    the angles of the inner and the outer end and the lowest and highest point of the rim.
    Raises ValueError if an opening is not found.
    """
    skin = tri[facing_out(tri)]
    c = skin.mean(axis=1)
    near = (c[:, 0] > 0.0) & (skin[:, :, 2].min(axis=1) < z[1] + 0.05)
    key = np.round(skin[near] * 1e5).astype(np.int64)
    count = {}
    for t in key:
        pts = [tuple(p) for p in t]
        for i, j in ((0, 1), (1, 2), (2, 0)):
            e = (pts[i], pts[j]) if pts[i] <= pts[j] else (pts[j], pts[i])
            count[e] = count.get(e, 0) + 1
    rim = [e for e, k in count.items() if k == 1]
    if not rim:
        raise ValueError('the outer skin has no open edge: no light opening found')
    # open edges that hang together form one rim: an opening is a rim that lies wholly in the window
    root = {}

    def find(x):
        while root.setdefault(x, x) != x:
            root[x] = root[root[x]]
            x = root[x]
        return x

    for p, q in rim:
        root[find(p)] = find(q)
    rims = {}
    for p, q in rim:
        rims.setdefault(find(p), []).append((p, q))
    out = {}
    for group in rims.values():
        pts = np.array(group, dtype=float).reshape(-1, 3) / 1e5
        if len(group) < 6 or pts[:, 2].min() <= z[0] or pts[:, 2].max() >= z[1]:
            continue
        ang = angle_deg(pts)
        for side in (1, -1):
            a = side * ang
            if a.min() > angles_deg[0] and a.max() < angles_deg[1]:
                d = dict(inner_deg=float(a.min()), outer_deg=float(a.max()),
                         low=float(pts[:, 2].min()), high=float(pts[:, 2].max()), edges=len(group))
                if side not in out or d['outer_deg'] - d['inner_deg'] > out[side]['outer_deg'] - out[side]['inner_deg']:
                    out[side] = d
    for side in (1, -1):
        if side not in out:
            raise ValueError('no light opening found on the %s side of the front' % ('left' if side > 0 else 'right'))
    return out


def outline_normals(angles_deg, radius, reach=2):
    """
    Unit normals (n, 2), pointing outwards, of a closed outline that is given by its distance
    `radius` from the vertical axis at the evenly spaced angles `angles_deg` all round. Taken over
    `reach` steps to both sides, so the flat pieces of a drawn curve run into each other.
    """
    a = np.radians(np.asarray(angles_deg, dtype=float))
    p = np.stack([radius * np.cos(a), radius * np.sin(a)], axis=1)
    along = np.roll(p, -reach, axis=0) - np.roll(p, reach, axis=0)
    n = np.stack([along[:, 1], -along[:, 0]], axis=1)
    return n / np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]


def all_round(angles_deg, grid, values):
    """Values (n,) or (n, k) known at the angles `grid` (even steps all round, from -180), read at other angles."""
    values = np.asarray(values, dtype=float)
    g = np.append(grid, grid[0] + 360.0)
    if values.ndim == 1:
        return np.interp(angles_deg, g, np.append(values, values[0]))
    return np.stack([np.interp(angles_deg, g, np.append(v, v[0])) for v in values.T], axis=-1)


def lower_band(tri, gap=PAINT_GAP_M, ref_z=SKIN_REF_Z, tol=SKIN_TOL_M, eyes=None):
    """
    The paint of the lower band for the body shell `tri` (n, 3, 3), base_link, metres.

    Returns dict(tri, top, front_deg, eyes, area):
      tri        the triangles of the paint, `gap` off the skin, same sense as the skin
      top        the height of the band's upper edge outside the front [m]
      front_deg  half the width of the front zone, where the shell's own dividing line is used
      area       painted area [m^2]

    The skin below the band's upper edge is the upright wall over the outline that the shell has
    at the height `ref_z`. The paint is that wall moved outwards: every corner point moves `gap`
    along the normal of the OUTLINE at its angle, not along the normal of its own triangle. So a
    corner that several triangles share moves once and the seams stay closed (moved along their own
    normals, the triangles would open a hair crack at every bend, and the body colour would shine
    through as specks).
    """
    eyes = eyes or eye_openings(tri)
    top = max(eyes[1]['high'], eyes[-1]['high'])
    front = min(eyes[1]['outer_deg'], eyes[-1]['outer_deg'])

    skin = tri[facing_out(tri)]
    skin = skin[skin[:, :, 2].min(axis=1) < top]
    a = angle_deg(skin.mean(axis=1))
    in_front = np.abs(a) < front
    whole = skin[in_front & (skin[:, :, 2].max(axis=1) <= top + FRONT_SLACK_M)]
    cut = below(skin[~in_front], top)
    band = np.concatenate([whole, cut])
    n, area = unit_normals(band)
    band, n, area = band[area > 1e-10], n[area > 1e-10], area[area > 1e-10]

    grid = np.arange(-180.0, 180.0, 0.25)
    radius = skin_radius(tri, ref_z, grid)
    if np.isnan(radius).any():
        raise ValueError('the shell is not closed all round at the height %.3f m' % ref_z)
    normal = outline_normals(grid, radius)

    # only the skin itself: leave out what is set back behind it (the wheel recess), and what does
    # not look the way the outline looks (the end faces where the two halves of the shell meet)
    c = band.mean(axis=1)
    r = np.hypot(c[:, 0], c[:, 1])
    out = all_round(angle_deg(c), grid, normal)
    behind = (all_round(angle_deg(c), grid, radius) - r) * (out[:, 0] * c[:, 0] + out[:, 1] * c[:, 1]) / np.maximum(r, 1e-12)
    on_skin = (behind < tol) & (n[:, 0] * out[:, 0] + n[:, 1] * out[:, 1] > SKIN_AGREE)
    band, area = band[on_skin], area[on_skin]
    if not len(band):
        raise ValueError('nothing of the shell lies in the band')

    move = all_round(angle_deg(band.reshape(-1, 3)), grid, normal)
    move /= np.maximum(np.linalg.norm(move, axis=1), 1e-300)[:, None]
    paint = band.copy()
    paint[:, :, :2] += gap * move.reshape(-1, 3, 2)
    return dict(tri=paint, top=top, front_deg=front, eyes=eyes, area=float(area.sum()))


def stl_bytes(tri, name='kiti_paint'):
    """Binary STL of triangles (n, 3, 3)."""
    n, _ = unit_normals(tri)
    rec = np.zeros(len(tri), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'], rec['v'] = n, tri
    head = (name.encode('ascii', 'replace') + b' ' * 80)[:80]
    return head + struct.pack('<I', len(tri)) + rec.tobytes()
