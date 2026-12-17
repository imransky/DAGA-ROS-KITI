#!/usr/bin/env python3
"""
kiti_web_model_make.py - the KITI look as ONE small file for a web browser (live map).

Reads urdf/kiti_look.urdf (the same look Gazebo and RViz show: STL parts, colours, honeycomb
wheels, blue paint band, logo plates) and writes meshes/kiti_web.bin: one triangle mesh in
base_link (metres, +X forward, +Y left, +Z up) with a colour for every corner point.
DISPLAY ONLY. Nothing here is used for driving.

To keep the file small the points of each part are snapped to a grid (--grid-mm, default 2.5;
paint band and logo are kept as they are) and stored as 16 bit numbers.

File layout (little endian):
  8 bytes   b'KITI3D1\\0'
  uint32    number of points nv
  uint32    number of indices ni (3 per triangle)
  float32x3 smallest x, y, z
  float32x3 step in x, y, z        position = smallest + step * stored number
  uint16    nv*3 positions         (padded to a multiple of 4 bytes)
  uint8     nv*3 colours r, g, b   (padded to a multiple of 4 bytes)
  uint32    ni indices

Use:  rosrun daga_guided_follower kiti_web_model_make.py     (or python3 scripts/...)
"""
import argparse
import math
import os
import re
import struct
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
KEEP_EXACT = ('paint_', 'logo_')


def pkg_path(name):
    if name == 'daga_guided_follower':
        return PKG
    try:
        import rospkg
        return rospkg.RosPack().get_path(name)
    except Exception:
        return os.path.join(os.path.dirname(PKG), name)


def resolve(uri):
    m = re.match(r'package://([^/]+)/(.*)$', uri)
    return os.path.join(pkg_path(m.group(1)), m.group(2)) if m else uri


def read_stl(path):
    """(n,3,3) triangles of a binary or ASCII STL file."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack_from('<I', data, 80)[0]
        if 84 + 50 * n == len(data):
            a = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]),
                              count=n, offset=84)
            return a['v'].astype(np.float64)
    nums = re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)', data)
    return np.array(nums, dtype=np.float64).reshape(-1, 3, 3)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def cylinder(radius, length, seg=20):
    a = np.linspace(0, 2 * math.pi, seg, endpoint=False)
    ring = np.stack((radius * np.cos(a), radius * np.sin(a)), axis=1)
    tris = []
    for i in range(seg):
        p, q = ring[i], ring[(i + 1) % seg]
        b0, b1 = [p[0], p[1], -length / 2], [q[0], q[1], -length / 2]
        t0, t1 = [p[0], p[1], length / 2], [q[0], q[1], length / 2]
        tris += [[b0, b1, t1], [b0, t1, t0], [[0, 0, length / 2], t0, t1], [[0, 0, -length / 2], b1, b0]]
    return np.array(tris, dtype=np.float64)


def read_dae(path):
    """Logo plate: (points (n,3), colours (n,3) 0..255 from its picture, triangles (m,3))."""
    from PIL import Image
    text = open(path, encoding='utf-8').read()
    text = re.sub(r'\sxmlns="[^"]+"', '', text, count=1)
    root = ET.fromstring(text)
    arr = {fa.get('id'): np.array(fa.text.split(), dtype=np.float64) for fa in root.iter('float_array')}
    pos = next(v for k, v in arr.items() if 'positions' in k).reshape(-1, 3)
    uv = next(v for k, v in arr.items() if 'uv' in k).reshape(-1, 2)
    tri = root.find('.//triangles')
    stride = max(int(i.get('offset')) for i in tri.findall('input')) + 1
    off = {i.get('semantic'): int(i.get('offset')) for i in tri.findall('input')}
    p = np.array(tri.find('p').text.split(), dtype=np.int64).reshape(-1, stride)
    vi, ti = p[:, off['VERTEX']], p[:, off.get('TEXCOORD', off['VERTEX'])]
    img = np.asarray(Image.open(os.path.join(os.path.dirname(path), root.find('.//init_from').text)).convert('RGBA'))
    h, w = img.shape[:2]
    # one output point per (position, uv) pair
    pairs, inv = np.unique(np.stack((vi, ti), axis=1), axis=0, return_inverse=True)
    P, T = pos[pairs[:, 0]], uv[pairs[:, 1]]
    px = np.clip((T[:, 0] * (w - 1)).round().astype(int), 0, w - 1)
    py = np.clip(((1.0 - T[:, 1]) * (h - 1)).round().astype(int), 0, h - 1)
    rgba = img[py, px].astype(np.float64)
    return P, rgba, inv.reshape(-1, 3)


def cluster(tris, grid):
    """Snap the corners of (n,3,3) triangles to a grid; returns points and index triangles."""
    flat = tris.reshape(-1, 3)
    if grid > 0:
        keys = np.round(flat / grid).astype(np.int64)
        uniq, inv = np.unique(keys, axis=0, return_inverse=True)
        # the point of a grid cell = mean of the corners that fell into it
        pts = np.zeros((len(uniq), 3))
        np.add.at(pts, inv, flat)
        pts /= np.bincount(inv, minlength=len(uniq))[:, None]
    else:
        pts, inv = np.unique(flat.round(6), axis=0, return_inverse=True)
    idx = inv.reshape(-1, 3)
    ok = (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
    idx = idx[ok]
    # drop triangles that became the same triangle twice
    _, first = np.unique(np.sort(idx, axis=1), axis=0, return_index=True)
    return pts, idx[np.sort(first)]


def build(urdf, grid_m):
    root = ET.parse(urdf).getroot()
    colours = {m.get('name'): [float(v) for v in m.find('color').get('rgba').split()[:3]]
               for m in root.findall('material') if m.find('color') is not None}
    P_all, C_all, I_all, report, base = [], [], [], [], 0
    for vis in root.iter('visual'):
        name = vis.get('name')
        o = vis.find('origin')
        xyz = np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()])
        R = rpy_matrix(*[float(v) for v in (o.get('rpy') if o is not None else '0 0 0').split()])
        g = vis.find('geometry')
        mat = vis.find('material')
        rgb = np.array(colours.get(mat.get('name') if mat is not None else '', [0.7, 0.7, 0.7])) * 255.0
        mesh, cyl = g.find('mesh'), g.find('cylinder')
        if mesh is not None and mesh.get('filename').lower().endswith('.dae'):
            pts, rgba, idx = read_dae(resolve(mesh.get('filename')))
            keep = rgba[idx][:, :, 3].max(axis=1) > 127        # only the squares that carry the logo
            idx = idx[keep]
            used, inv = np.unique(idx, return_inverse=True)
            pts, col, idx = pts[used], rgba[used, :3], inv.reshape(-1, 3)
            n_in = len(keep)
        else:
            if mesh is not None:
                tris = read_stl(resolve(mesh.get('filename')))
                tris = tris * np.array([float(v) for v in (mesh.get('scale') or '1 1 1').split()])
            else:
                tris = cylinder(float(cyl.get('radius')), float(cyl.get('length')))
            n_in = len(tris)
            pts, idx = cluster(tris, 0.0 if name.startswith(KEEP_EXACT) else grid_m)
            col = np.tile(rgb, (len(pts), 1))
        pts = pts.dot(R.T) + xyz
        P_all.append(pts); C_all.append(col); I_all.append(idx + base)
        base += len(pts)
        report.append((name, n_in, len(idx)))
    return np.vstack(P_all), np.vstack(C_all), np.vstack(I_all), report


def pad4(b):
    return b + b'\0' * (-len(b) % 4)


def write(path, P, C, I):
    lo, hi = P.min(axis=0), P.max(axis=0)
    step = (hi - lo) / 65535.0
    q = np.clip(np.round((P - lo) / step), 0, 65535).astype('<u2')
    with open(path, 'wb') as f:
        f.write(b'KITI3D1\0')
        f.write(struct.pack('<II', len(P), I.size))
        f.write(lo.astype('<f4').tobytes() + step.astype('<f4').tobytes())
        f.write(pad4(q.tobytes()))
        f.write(pad4(np.clip(np.round(C), 0, 255).astype('u1').tobytes()))
        f.write(I.astype('<u4').tobytes())
    return lo, hi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--urdf', default=os.path.join(PKG, 'urdf', 'kiti_look.urdf'))
    ap.add_argument('--out', default=os.path.join(PKG, 'meshes', 'kiti_web.bin'))
    ap.add_argument('--grid-mm', type=float, default=2.5)
    a = ap.parse_args()
    P, C, I, report = build(a.urdf, a.grid_mm / 1000.0)
    lo, hi = write(a.out, P, C, I)
    for name, n_in, n_out in report:
        print('%-28s %7d -> %6d triangles' % (name, n_in, n_out))
    print('total %d -> %d triangles, %d points, %d bytes' % (
        sum(r[1] for r in report), len(I), len(P), os.path.getsize(a.out)))
    print('size x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f m' % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    print('written', a.out)


if __name__ == '__main__':
    main()
