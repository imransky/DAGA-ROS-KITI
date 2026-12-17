#!/usr/bin/env python3
"""
kiti_model_check.py - look at the KITI picture WITHOUT starting Gazebo, RViz or a ROS master.

    rosrun daga_guided_follower kiti_model_check.py
    rosrun daga_guided_follower kiti_model_check.py --png ~/to_windows/kiti_look.png
    rosrun daga_guided_follower kiti_model_check.py --urdf <other file.urdf or .xacro>

Prints every visual part of the URDF (file, triangles, where it ends up), says which mesh files
are missing, compares the size of the picture with the simulated vehicle and with the KITI body
of config/nav/footprint.yaml, and checks that the simulator model with the KITI picture is the
same vehicle as the plain one (same physics, LiDAR and ArduPilot plugin).
--png draws the robot in its colours from above, from both sides, from the front and from two
corners, with the simulated collision shapes and the simulated LiDAR drawn over the flat views.
Parts with a picture on them (the KITI logo plates) are drawn with that picture, laid on exactly
as their mesh file says, so a mirrored or upside-down logo would show here.
--sdf-out writes the model text that sim_spawn_kiti_rover.py would give to Gazebo.

Reads files only. Display tool: it plans nothing and drives nothing.
"""
import argparse
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rospkg
import yaml

from daga_guided_follower import kiti_model as km


def sim_shapes(sdf_text):
    """Collision boxes / cylinders and ray sensors of the simulator model, in its model frame."""
    root = ET.fromstring(sdf_text)
    shapes, sensors = [], []
    for link in root.iter('link'):
        Tl = km._link_pose(link)
        for c in link.findall('collision'):
            Tc = Tl.dot(km._link_pose(c))
            box, cyl = c.find('geometry/box/size'), c.find('geometry/cylinder')
            if box is not None:
                h = 0.5 * np.array([float(x) for x in box.text.split()])
            elif cyl is not None:
                r, ln = float(cyl.find('radius').text), float(cyl.find('length').text)
                h = np.array([r, r, 0.5 * ln])
            else:
                continue
            corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h
            shapes.append((link.get('name'), corners.dot(Tc[:3, :3].T) + Tc[:3, 3]))
        for s in link.findall('sensor'):
            if s.get('type') == 'ray':
                sensors.append((s.get('name'), Tl.dot(km._link_pose(s))[:3, 3]))
    return shapes, sensors


def view_axes(az_deg, el_deg):
    """Camera standing at azimuth / elevation looking at the robot: (right, up, away) unit vectors."""
    az, el = math.radians(az_deg), math.radians(el_deg)
    c = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    d = -c
    if abs(c[2]) > 0.999:                                   # straight down: x to the right, y up
        return np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), d
    u = np.cross(d, [0, 0, 1.0])
    u /= np.linalg.norm(u)
    return u, np.cross(u, d), d


def raster(parts, u, v, d, lim, px):
    """
    Picture (h, w, 3) of coloured triangle sets [(rgb or one rgb per triangle, (n,3,3))] seen along d
    from far away (no perspective), `px` pixels per metre, of the window lim = (u0, u1, v0, v1) [m].

    Every pixel shows the nearest surface under its middle (a depth buffer), so a thin layer that
    lies a millimetre on a wall (the logo, the paint of the lower band) is drawn where it is: on
    the wall, and behind whatever stands in front of it. Faces turned away from the camera are not
    drawn, as in Gazebo and RViz. Rows run from the bottom (v0) to the top.
    """
    u0, u1, v0, v1 = lim
    w, h = max(int(round((u1 - u0) * px)), 1), max(int(round((v1 - v0) * px)), 1)
    light = -d + np.array([0.25, -0.35, 0.6])
    light /= np.linalg.norm(light)
    pts, cols = [], []
    for rgb, tri in parts:
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(n, axis=1)
        rgb = np.asarray(rgb, dtype=float)
        each = rgb.ndim == 2                                # a colour per triangle (a part with a picture)
        front = (ln > 1e-12) & (n.dot(d) < 0.05 * ln)       # faces turned to the camera
        n, tri = n[front] / ln[front, None], tri[front]
        shade = 0.30 + 0.70 * np.clip(n.dot(light), 0.0, 1.0)
        pts.append(np.stack([(tri.dot(u) - u0) * px, (tri.dot(v) - v0) * px, tri.dot(d)], axis=2))
        cols.append(np.clip(rgb[front] * shade[:, None] if each else np.outer(shade, rgb), 0, 1))
    pts, cols = np.vstack(pts), np.vstack(cols)

    img, zbuf = np.ones((h, w, 3)), np.full(h * w, np.inf)
    lo = np.floor(pts[:, :, :2].min(axis=1)).astype(int)
    hi = np.floor(pts[:, :, :2].max(axis=1)).astype(int)
    seen = (hi[:, 0] >= 0) & (hi[:, 1] >= 0) & (lo[:, 0] < w) & (lo[:, 1] < h)
    pts, cols, lo, hi = pts[seen], cols[seen], np.maximum(lo[seen], 0), np.minimum(hi[seen], [w - 1, h - 1])
    # triangles are worked on in groups whose boxes of pixels have the same size (1, 2, 4, 8 ... each way)
    step = 1 << np.ceil(np.log2(np.maximum(hi - lo + 1, 1))).astype(int)
    flat = img.reshape(-1, 3)
    for sx, sy in np.unique(step, axis=0):
        idx = np.flatnonzero((step[:, 0] == sx) & (step[:, 1] == sy))
        oy, ox = np.mgrid[0:sy, 0:sx]
        chunk = max(int(1.5e6 // (sx * sy)), 1)
        for k in range(0, len(idx), chunk):
            i = idx[k:k + chunk]
            X = lo[i, 0, None, None] + ox[None]             # pixel column and row, (n, sy, sx)
            Y = lo[i, 1, None, None] + oy[None]
            x, y = X + 0.5, Y + 0.5
            a, b, c = pts[i, 0], pts[i, 1], pts[i, 2]
            area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
            ok = np.abs(area) > 1e-12
            area = np.where(ok, area, 1.0)[:, None, None]

            def edge(p, q):
                return ((q[:, 0, None, None] - p[:, 0, None, None]) * (y - p[:, 1, None, None])
                        - (q[:, 1, None, None] - p[:, 1, None, None]) * (x - p[:, 0, None, None])) / area
            wa, wb, wc = edge(b, c), edge(c, a), edge(a, b)
            inside = ((wa >= -1e-9) & (wb >= -1e-9) & (wc >= -1e-9) & ok[:, None, None]
                      & (X < w) & (Y < h))
            z = wa * a[:, 2, None, None] + wb * b[:, 2, None, None] + wc * c[:, 2, None, None]
            pix, z = (Y * w + X)[inside], z[inside]
            who = np.broadcast_to(i[:, None, None], inside.shape)[inside]
            order = np.lexsort((z, pix))                    # the nearest one first in every pixel
            pix, z, who = pix[order], z[order], who[order]
            first = np.ones(len(pix), dtype=bool)
            first[1:] = pix[1:] != pix[:-1]
            pix, z, who = pix[first], z[first], who[first]
            nearer = z < zbuf[pix]
            zbuf[pix[nearer]] = z[nearer]
            flat[pix[nearer]] = cols[who[nearer]]
    return img


def render(ax, parts, u, v, d, lim=None, px=1200.0, smooth=2):
    """
    Draw the triangle sets seen along d into the axes, to scale in metres. `lim` = (u0, u1, v0, v1)
    is the window; without it the window is the parts plus a margin. Drawn `smooth` times finer
    and averaged, so that edges are not jagged.
    """
    if lim is None:
        every = np.vstack([t.reshape(-1, 3) for _, t in parts])
        pu, pv = every.dot(u), every.dot(v)
        m = 0.04 * max(np.ptp(pu), np.ptp(pv))
        lim = (pu.min() - m, pu.max() + m, pv.min() - m, pv.max() + m)
    img = raster(parts, u, v, d, lim, px * smooth)
    h, w = (img.shape[0] // smooth) * smooth, (img.shape[1] // smooth) * smooth
    img = img[:h, :w].reshape(h // smooth, smooth, w // smooth, smooth, 3).mean(axis=(1, 3))
    ax.imshow(img, extent=lim, origin='lower', interpolation='bilinear', zorder=0)
    ax.set_xlim(lim[0], lim[1])
    ax.set_ylim(lim[2], lim[3])
    ax.set_aspect('equal')


def draw(path, parts, shapes, sensors, footprint, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 3, figsize=(25, 16))
    # name, camera azimuth and elevation [deg], horizontal and vertical axis of a flat view (None = no axes)
    views = [('From above (front is to the right)', 0, 90, 'x', 'y'),
             ('From the right side (front is to the right)', -90, 0, 'x', 'z'),
             ('From the left side (front is to the left)', 90, 0, '-x', 'z'),
             ('From the front', 0, 0, 'y', 'z'),
             ('From the front right corner', -38, 18, None, None),
             ('From the rear left corner', 142, 18, None, None)]
    # the window of every view holds the picture and the simulated shapes drawn over it
    every = [t.reshape(-1, 3) for _, t in parts] + [pts for _, pts in shapes] + [np.array([p]) for _, p in sensors]
    if footprint is not None:
        every.append(np.hstack([footprint, np.zeros((len(footprint), 1))]))
    every = np.vstack(every)
    for ax, (name, az, el, ha, va) in zip(axes.ravel(), views):
        u, v, d = view_axes(az, el)
        pu, pv = every.dot(u), every.dot(v)
        m = 0.08 * max(np.ptp(pu), np.ptp(pv))
        render(ax, parts, u, v, d, lim=(pu.min() - m, pu.max() + m, pv.min() - m, pv.max() + m))
        if ha is not None:
            for k, (link, pts) in enumerate(shapes):
                pu, pv = pts.dot(u), pts.dot(v)
                ax.add_patch(plt.Rectangle((pu.min(), pv.min()), np.ptp(pu), np.ptp(pv), fill=False, ec='red', lw=1.3,
                                           label='simulated vehicle: what Gazebo collides with' if k == 0 else None))
            for k, (sname, p) in enumerate(sensors):
                ax.plot([p.dot(u)], [p.dot(v)], 'o', color='magenta', ms=8, mec='white',
                        label='simulated LiDAR (x %.2f, z %.2f m)' % (p[0], p[2]) if k == 0 else None)
            if footprint is not None and (ha, va) == ('x', 'y'):
                fp = np.vstack([footprint, footprint[:1]])
                ax.plot(fp[:, 0], fp[:, 1], '--', color='darkorange', lw=1.6, label='KITI body in footprint.yaml (%.3f x %.3f m)' % tuple(np.ptp(footprint, axis=0)))
            ax.set_xlabel(ha + ' [m]')
            ax.set_ylabel(va + ' [m]')
            ax.grid(True, lw=0.3)
        else:
            ax.set_xticks([])
            ax.set_yticks([])
        ax.set_title(name)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', fontsize=10, ncol=3, frameon=True)
    fig.suptitle(title, fontsize=13)
    fig.tight_layout(rect=(0, 0.035, 1, 0.96))
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--urdf', default='', help='URDF or xacro file (default: daga_guided_follower/urdf/kiti_look.urdf)')
    ap.add_argument('--physics-sdf', default='', help='simulator rover model (default: daga_simulation)')
    ap.add_argument('--xyz', type=float, nargs=3, default=[0.0, 0.0, 0.0], help='picture offset in the model frame')
    ap.add_argument('--yaw-deg', type=float, default=0.0, help='picture yaw in the model frame')
    ap.add_argument('--png', default='', help='write six views to this file')
    ap.add_argument('--sdf-out', default='', help='write the simulator model with the KITI picture')
    a = ap.parse_args()

    rp = rospkg.RosPack()
    src = os.path.expanduser(a.urdf) or os.path.join(rp.get_path('daga_guided_follower'), 'urdf', 'kiti_look.urdf')
    urdf = subprocess.check_output(['xacro', src]).decode()
    sdf_path = os.path.expanduser(a.physics_sdf) or os.path.join(
        rp.get_path('daga_simulation'), 'models', 'kiti_rover_sim', 'model.sdf')
    with open(sdf_path) as f:
        plain = f.read()

    model = km.load_urdf(urdf)
    place = km.pose_matrix(a.xyz, (0.0, 0.0, math.radians(a.yaw_deg)))
    print('URDF        : %s' % src)
    print('Robot       : "%s", root link %s, %d links, %d visual parts' % (
        model['name'], model['root'], len(model['links']), len(model['visuals'])))
    print('Picture pose: x %.3f y %.3f z %.3f yaw %.1f deg in the simulator model frame' % (*a.xyz, a.yaw_deg))
    print('\nAll positions below: simulator model frame (x forward, y left, z up), metres.\n')

    parts, size_bytes, n_tri, seen, pictures = [], 0, 0, set(), {}
    print('%-28s %-9s %-32s %8s  %-23s %-23s' % ('visual part', 'shape', 'file', 'triangles', 'from x y z', 'to x y z'))
    for v in model['visuals']:
        p = km.resolve_uri(v['uri'], rp.get_path) if v['kind'] == 'mesh' else None
        have = v['kind'] != 'mesh' or (bool(p) and os.path.isfile(p))
        tri = km.visual_triangles(v, rp.get_path)
        lo = hi = None
        if tri is not None and len(tri):
            tri = tri.dot(place[:3, :3].T) + place[:3, 3]
            parts.append((np.array((v['rgba'] or (0.7, 0.7, 0.7, 1.0))[:3]), tri, v))
            tex = km.visual_texture(v, rp.get_path)
            if tex is not None and os.path.isfile(tex[1]):
                pictures[v['name']] = tex
            lo, hi = tri.reshape(-1, 3).min(axis=0), tri.reshape(-1, 3).max(axis=0)
            n_tri += len(tri)
            if p and p not in seen:
                seen.add(p)
                size_bytes += os.path.getsize(p)
        print('%-28s %-9s %-32s %8s  %-23s %-23s' % (
            v['name'][:28], v['kind'], (os.path.basename(p) if p else '-')[:32] if have else 'MISSING ' + str(v['uri'])[-24:],
            len(tri) if tri is not None else '-', '%.3f %.3f %.3f' % tuple(lo) if lo is not None else '-',
            '%.3f %.3f %.3f' % tuple(hi) if hi is not None else '-'))
    mass = sum(l['mass'] for l in model['links'].values())
    if mass > 0:
        print('\nMass written in the URDF: %.1f kg in total (not used by the simulation).' % mass)

    miss = km.missing_meshes(model, rp.get_path)
    n_mesh = sum(1 for v in model['visuals'] if v['kind'] == 'mesh')
    print('\nMesh files  : %d of %d found, %.1f MB; %d triangles in the whole picture' % (
        n_mesh - len(miss), n_mesh, size_bytes / 1e6, n_tri))
    for link, uri, p in miss:
        print('   MISSING for %-22s %s' % (link, p or uri))
    for name in sorted(pictures):
        print('Picture on  : %-12s %s' % (name, pictures[name][1]))

    shapes, sensors = sim_shapes(plain)
    allpts = np.vstack([p for _, p in shapes])
    slo, shi = allpts.min(axis=0), allpts.max(axis=0)
    print('\nSimulated vehicle (collision shapes of %s):' % os.path.basename(os.path.dirname(sdf_path)))
    print('   x %.3f .. %.3f   y %.3f .. %.3f   z %.3f .. %.3f' % (slo[0], shi[0], slo[1], shi[1], slo[2], shi[2]))
    for sname, p in sensors:
        print('   LiDAR "%s" at x %.3f y %.3f z %.3f' % (sname, *p))
    footprint = None
    try:
        with open(os.path.join(rp.get_path('daga_guided_follower'), 'config', 'nav', 'footprint.yaml')) as f:
            footprint = np.array(yaml.safe_load(f)['footprint'], dtype=float)
        print('KITI body in footprint.yaml: x %.3f .. %.3f   y %.3f .. %.3f' % (
            footprint[:, 0].min(), footprint[:, 0].max(), footprint[:, 1].min(), footprint[:, 1].max()))
    except Exception as e:
        print('footprint.yaml not read: %s' % e)

    if parts:
        pts = np.vstack([t.reshape(-1, 3) for _, t, _ in parts])
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        print('\nKITI picture (all parts):')
        print('   x %.3f .. %.3f (%.3f m)   y %.3f .. %.3f (%.3f m)   z %.3f .. %.3f (%.3f m)' % (
            lo[0], hi[0], hi[0] - lo[0], lo[1], hi[1], hi[1] - lo[1], lo[2], hi[2], hi[2] - lo[2]))
        print('   beyond the simulated collision shapes: front %+.3f  rear %+.3f  left %+.3f  right %+.3f  top %+.3f m'
              % (hi[0] - shi[0], slo[0] - lo[0], hi[1] - shi[1], slo[1] - lo[1], hi[2] - shi[2]))
        print('   (a plus value = that much of the picture can pass through things without a contact)')
        if footprint is not None:
            print('   beyond the body of footprint.yaml:     front %+.3f  rear %+.3f  left %+.3f  right %+.3f m' % (
                hi[0] - footprint[:, 0].max(), footprint[:, 0].min() - lo[0],
                hi[1] - footprint[:, 1].max(), footprint[:, 1].min() - lo[1]))
        if abs(lo[2]) > 0.01:
            print('   NOTE: the lowest point is at z %.3f m, not on the ground (z 0): try --xyz 0 0 %.3f' % (lo[2], -lo[2]))

    sdf, rep = km.sim_model_with_visuals(plain, model, rp.get_path, offset_xyz=tuple(a.xyz),
                                         offset_yaw=math.radians(a.yaw_deg))
    same = km.physics_signature(sdf) == km.physics_signature(plain)
    print('\nSimulator model with the KITI picture: %d plain visuals removed, %d KITI parts added.' % (
        len(rep['removed']), len(rep['added'])))
    print('Physics, LiDAR, IMU and ArduPilot plugin identical to the plain model: %s' % ('YES' if same else 'NO'))
    if a.sdf_out:
        with open(os.path.expanduser(a.sdf_out), 'w') as f:
            f.write(sdf)
        print('Model text written to %s' % a.sdf_out)
    if a.png:
        if not parts:
            print('No picture written: nothing could be drawn.')
        else:
            import matplotlib.image as mpimg
            shown = []
            for c, t, v in parts:
                if v['name'] in pictures:                   # the picture, as many small coloured triangles
                    uv, img = pictures[v['name']]
                    shown.append(tuple(reversed(km.textured_triangles(t, uv, mpimg.imread(img), cell=0.001))))
                else:
                    shown.append((c, t))
            draw(os.path.expanduser(a.png), shown, shapes, sensors, footprint,
                 'KITI picture "%s" (%d parts, %d triangles) on the simulated vehicle' % (model['name'], len(parts), n_tri))
            print('Picture written to %s' % a.png)
    return 0 if same and not miss else 1


if __name__ == '__main__':
    sys.exit(main())
