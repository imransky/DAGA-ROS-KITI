"""
kiti_model.py - show the real KITI (the kiti_description URDF) on the simulated rover.

DISPLAY ONLY. Nothing here plans, steers, or changes how the simulated rover drives.

What it does
    * reads a URDF (xacro already expanded) and works out where every visual part sits in the
      robot's root frame with all joints at zero,
    * takes the simulator's rover model (SDF) and swaps only its <visual> elements for those
      parts. Mass, wheels, friction, collision shapes, IMU, LiDAR and the ArduPilot plugin are
      left exactly as they are; physics_signature() proves it.
    * reads the mesh files of those parts for size checks and pictures: STL, and the simple
      Collada (.dae) files this package writes for parts with a picture on them (the KITI logo
      plates of kiti_logo.py).

Why the parts are welded to the body instead of spawning the URDF itself
    The description is a raw Fusion 360 export: 99 kg, mesh collisions, six wheels of which three
    have their joint in the wrong place, joint names with spaces, no IMU, no LiDAR. Driving that
    in Gazebo would be a different vehicle from the one every validation run used. The look of the
    robot does not need any of that, so the look is all that is taken. The wheels therefore do
    not turn on screen.

Frames
    URDF root link (base_link): origin on the ground under the middle of the robot, +Z up.
    Simulator model frame: origin on the ground under the middle of the rover, +X forward.
    By default the two are laid on top of each other; offset_xyz / offset_yaw move the picture.

No ROS import here, so the unit tests run without a ROS master.
"""
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np


# --------------------------------------------------------------------------- small maths
def rpy_matrix(roll, pitch, yaw):
    """URDF / SDF fixed-axis roll, pitch, yaw -> 3x3 rotation (R = Rz Ry Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def pose_matrix(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def matrix_pose(T):
    """4x4 -> (x, y, z, roll, pitch, yaw)."""
    R = T[:3, :3]
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(abs(pitch) - 0.5 * math.pi) < 1e-9:            # looking straight up or down
        roll, yaw = 0.0, math.atan2(-R[0, 1], R[1, 1])
    else:
        roll, yaw = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    return (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), roll, pitch, yaw)


def _floats(text, n, default):
    if text is None:
        return tuple(default)
    v = [float(x) for x in text.split()]
    if len(v) != n:
        raise ValueError('expected %d numbers, got "%s"' % (n, text))
    return tuple(v)


def _origin(el):
    o = el.find('origin') if el is not None else None
    if o is None:
        return np.eye(4)
    return pose_matrix(_floats(o.get('xyz'), 3, (0, 0, 0)), _floats(o.get('rpy'), 3, (0, 0, 0)))


# --------------------------------------------------------------------------- URDF
def load_urdf(urdf_xml):
    """
    Read a URDF string. Returns a dict:
        name        robot name
        root        name of the root link
        links       {link: dict(parent, joint, joint_type, T (4x4 in the root frame, joints at 0),
                                mass, com (xyz in the root frame))}
        visuals     [dict(link, name, kind, uri, scale, size, radius, length, rgba, T)]
                    T = pose of the visual in the root frame, joints at 0
    """
    robot = ET.fromstring(urdf_xml)
    if robot.tag != 'robot':
        raise ValueError('not a URDF: the top element is <%s>' % robot.tag)
    materials = {}
    for m in robot.findall('material'):
        c = m.find('color')
        if c is not None and c.get('rgba'):
            materials[m.get('name')] = _floats(c.get('rgba'), 4, (0.7, 0.7, 0.7, 1.0))

    names = [l.get('name') for l in robot.findall('link')]
    up = {}
    for j in robot.findall('joint'):
        child, parent = j.find('child').get('link'), j.find('parent').get('link')
        if child in up:
            raise ValueError('link %s has two parent joints' % child)
        up[child] = (parent, _origin(j), j.get('name'), j.get('type'))
    roots = [n for n in names if n not in up]
    if len(roots) != 1:
        raise ValueError('a URDF needs exactly one root link, found %s' % roots)

    cache = {}

    def to_root(name, depth=0):
        if name in cache:
            return cache[name]
        if depth > len(names):
            raise ValueError('the joints form a loop at link %s' % name)
        if name not in up:
            T = np.eye(4)
        else:
            parent, Tj = up[name][0], up[name][1]
            if parent not in names:
                raise ValueError('joint %s: unknown parent link %s' % (up[name][2], parent))
            T = to_root(parent, depth + 1).dot(Tj)
        cache[name] = T
        return T

    links, visuals = {}, []
    for l in robot.findall('link'):
        n = l.get('name')
        T = to_root(n)
        mass, com = 0.0, None
        inert = l.find('inertial')
        if inert is not None and inert.find('mass') is not None:
            mass = float(inert.find('mass').get('value'))
            com = T.dot(_origin(inert))[:3, 3]
        parent, _, joint, jtype = up.get(n, (None, None, None, None))
        links[n] = dict(parent=parent, joint=joint, joint_type=jtype, T=T, mass=mass, com=com)
        for i, v in enumerate(l.findall('visual')):
            g = v.find('geometry')
            if g is None or len(g) == 0:
                continue
            shape = g[0]
            item = dict(link=n, name=v.get('name') or '%s_%d' % (n, i), kind=shape.tag, uri=None,
                        scale=(1.0, 1.0, 1.0), size=None, radius=None, length=None, rgba=None,
                        T=T.dot(_origin(v)))
            if shape.tag == 'mesh':
                item['uri'] = shape.get('filename')
                item['scale'] = _floats(shape.get('scale'), 3, (1, 1, 1))
            elif shape.tag == 'box':
                item['size'] = _floats(shape.get('size'), 3, (0, 0, 0))
            elif shape.tag == 'cylinder':
                item['radius'], item['length'] = float(shape.get('radius')), float(shape.get('length'))
            elif shape.tag == 'sphere':
                item['radius'] = float(shape.get('radius'))
            else:
                continue
            mat = v.find('material')
            if mat is not None:
                c = mat.find('color')
                if c is not None and c.get('rgba'):
                    item['rgba'] = _floats(c.get('rgba'), 4, (0.7, 0.7, 0.7, 1.0))
                else:
                    item['rgba'] = materials.get(mat.get('name'))
            visuals.append(item)
    return dict(name=robot.get('name'), root=roots[0], links=links, visuals=visuals)


def freeze_joints(urdf_xml):
    """
    The same URDF as a standing-still picture: every joint made 'fixed' (axis, limits, mimic
    dropped) and everything that is not needed to draw it removed (<inertial>, <collision>,
    <transmission>, <gazebo>). Links, visuals, materials and joint origins are untouched.

    For RViz. With fixed joints robot_state_publisher sends every part once on /tf_static, so the
    parts can never lag behind the body, and no joint_state_publisher is needed. Nothing is lost:
    the wheels of this description cannot be turned correctly anyway (see the module text).
    """
    robot = ET.fromstring(urdf_xml)
    if robot.tag != 'robot':
        raise ValueError('not a URDF: the top element is <%s>' % robot.tag)
    for j in robot.findall('joint'):
        j.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics', 'mimic', 'calibration', 'safety_controller'):
            for el in j.findall(tag):
                j.remove(el)
    for l in robot.findall('link'):
        for tag in ('inertial', 'collision'):
            for el in l.findall(tag):
                l.remove(el)
    for tag in ('transmission', 'gazebo'):
        for el in robot.findall(tag):
            robot.remove(el)
    return '<?xml version="1.0"?>\n' + ET.tostring(robot, encoding='unicode')


def resolve_uri(uri, find_package):
    """package://pkg/path, file:///abs/path or a plain path -> file path (None if unknown)."""
    if not uri:
        return None
    if uri.startswith('package://'):
        pkg, _, rest = uri[len('package://'):].partition('/')
        try:
            base = find_package(pkg)
        except Exception:
            return None
        return os.path.join(base, rest) if base else None
    if uri.startswith('file://'):
        return uri[len('file://'):]
    if uri.startswith('model://'):
        return None
    return uri


def mesh_texture(path):
    """
    The picture file a mesh file lays on its surface (full path), or None: none for STL, the
    first <image> for a Collada file. None also if the file cannot be read.
    """
    if not path or not path.lower().endswith('.dae') or not os.path.isfile(path):
        return None
    try:
        return read_dae(path, geometry=False)['image']
    except (ValueError, ET.ParseError, OSError):
        return None


def missing_meshes(model, find_package):
    """
    [(link, uri, path or None)] for every mesh visual whose file is not on disk. A mesh whose
    picture file (texture) is missing is listed too, with that picture's path.
    """
    out = []
    for v in model['visuals']:
        if v['kind'] != 'mesh':
            continue
        p = resolve_uri(v['uri'], find_package)
        if not p or not os.path.isfile(p):
            out.append((v['link'], v['uri'], p))
            continue
        tex = mesh_texture(p)
        if tex and not os.path.isfile(tex):
            out.append((v['link'], v['uri'], tex))
    return out


# --------------------------------------------------------------------------- simulator model
def _strip_ws(el):
    """Canonical text of an element tree: whitespace-only text dropped, the rest trimmed."""
    c = ET.Element(el.tag, dict(sorted(el.attrib.items())))
    c.text = (el.text or '').strip() or None
    for ch in el:
        c.append(_strip_ws(ch))
    return c


def physics_signature(sdf_xml):
    """
    Everything in an SDF model except its <visual> elements, as one canonical string.
    Two models with the same signature drive, collide and sense identically: only their looks
    can differ.
    """
    root = ET.fromstring(sdf_xml)

    def drop(el):
        for ch in list(el):
            if ch.tag == 'visual':
                el.remove(ch)
            else:
                drop(ch)
    drop(root)
    return ET.tostring(_strip_ws(root), encoding='unicode')


def move_link(sdf_xml, link_name, xyz):
    """
    SDF text with the <pose> of one link set to xyz (metres, model frame; its turn is kept).
    Used for the LiDAR: with the look of the real KITI the simulated sensor sits where the real
    one is mounted, on top at the front, not where the plain box rover has it. Raises ValueError
    when the link does not exist.
    """
    root = ET.fromstring(sdf_xml)
    for link in root.iter('link'):
        if link.get('name') == link_name:
            p = link.find('pose')
            if p is None:
                p = ET.Element('pose')
                link.insert(0, p)
            old = _floats(p.text or '', 6, (0,) * 6)
            p.text = _fmt(list(xyz) + list(old[3:]))
            return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode')
    raise ValueError('the model has no link "%s"' % link_name)


def _fmt(v):
    return ' '.join('%.9g' % (0.0 if abs(x) < 5e-10 else x) for x in v)


def _link_pose(link):
    p = link.find('pose')
    if p is None or not (p.text or '').strip():
        return np.eye(4)
    v = _floats(p.text, 6, (0,) * 6)
    return pose_matrix(v[:3], v[3:])


def sim_model_with_visuals(physics_sdf, model, find_package, mount_link='base_link',
                           offset_xyz=(0.0, 0.0, 0.0), offset_yaw=0.0, strip_links=None,
                           prefix='kiti_'):
    """
    physics_sdf : the simulator's rover model (SDF text). It is not modified on disk.
    model       : load_urdf() result
    Returns (sdf_text, report). The <visual> elements of `strip_links` (None = every link) are
    removed and one visual per URDF part is added to `mount_link`, so the picture rides on the
    rover body. report = dict(removed=[...], added=[...], missing=[(link, uri, path)],
    textured=[...]).
    A part whose mesh file brings its own picture (a Collada file with a texture) gets no
    <material>: Gazebo would put a plain colour in place of the picture (Visual::SetDiffuse makes
    a new material for a visual that has none of its own). Its names are in report['textured'].
    Raises ValueError if the SDF has no such link.
    """
    root = ET.fromstring(physics_sdf)
    sdf_model = root.find('model') if root.tag == 'sdf' else root
    if sdf_model is None or sdf_model.tag != 'model':
        raise ValueError('the SDF has no <model>')
    mount = None
    for l in sdf_model.findall('link'):
        if l.get('name') == mount_link:
            mount = l
    if mount is None:
        raise ValueError('the SDF model has no link "%s"' % mount_link)

    removed = []
    for l in sdf_model.findall('link'):
        if strip_links is not None and l.get('name') not in strip_links:
            continue
        for v in l.findall('visual'):
            l.remove(v)
            removed.append('%s/%s' % (l.get('name'), v.get('name')))

    place = np.linalg.inv(_link_pose(mount)).dot(pose_matrix(offset_xyz, (0.0, 0.0, offset_yaw)))
    added, missing, textured = [], [], []
    for v in model['visuals']:
        el = ET.SubElement(mount, 'visual', {'name': prefix + v['name']})
        ET.SubElement(el, 'pose').text = _fmt(matrix_pose(place.dot(v['T'])))
        geo = ET.SubElement(el, 'geometry')
        own_picture = False
        if v['kind'] == 'mesh':
            path = resolve_uri(v['uri'], find_package)
            if not path or not os.path.isfile(path):
                missing.append((v['link'], v['uri'], path))
            else:
                tex = mesh_texture(path)
                own_picture = bool(tex)
                if tex and not os.path.isfile(tex):
                    missing.append((v['link'], v['uri'], tex))
            mesh = ET.SubElement(geo, 'mesh')
            ET.SubElement(mesh, 'uri').text = 'file://' + os.path.abspath(path) if path else v['uri']
            ET.SubElement(mesh, 'scale').text = _fmt(v['scale'])
        elif v['kind'] == 'box':
            ET.SubElement(ET.SubElement(geo, 'box'), 'size').text = _fmt(v['size'])
        elif v['kind'] == 'cylinder':
            cyl = ET.SubElement(geo, 'cylinder')
            ET.SubElement(cyl, 'radius').text = _fmt([v['radius']])
            ET.SubElement(cyl, 'length').text = _fmt([v['length']])
        else:
            ET.SubElement(ET.SubElement(geo, 'sphere'), 'radius').text = _fmt([v['radius']])
        if own_picture:
            textured.append(prefix + v['name'])
        else:
            rgba = v['rgba'] or (0.7, 0.7, 0.7, 1.0)
            mat = ET.SubElement(el, 'material')
            ET.SubElement(mat, 'ambient').text = _fmt(rgba)
            ET.SubElement(mat, 'diffuse').text = _fmt(rgba)
            ET.SubElement(mat, 'specular').text = '0.1 0.1 0.1 1'
        added.append(prefix + v['name'])
    text = '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode')
    return text, dict(removed=removed, added=added, missing=missing, textured=textured)


# --------------------------------------------------------------------------- mesh files (size check, pictures)
def read_stl(path):
    """Triangles of an STL file (binary or ASCII) as an (n, 3, 3) float array, in file units."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if len(data) == 84 + 50 * n:
            rec = np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')])
            return np.frombuffer(data, dtype=rec, count=n, offset=84)['v'].astype(float)
    pts = []
    for line in data.decode('ascii', 'ignore').splitlines():
        s = line.split()
        if len(s) == 4 and s[0] == 'vertex':
            pts.append([float(s[1]), float(s[2]), float(s[3])])
    if not pts or len(pts) % 3:
        raise ValueError('%s is not a readable STL file' % path)
    return np.array(pts, dtype=float).reshape(-1, 3, 3)


def _local(tag):
    return tag.rsplit('}', 1)[-1]


def read_dae(path, geometry=True):
    """
    A simple Collada file: dict(tri (n, 3, 3) in metres, uv (n, 3, 2) or None, image).
    uv = where each corner sits on the picture (u from its left edge, v from its BOTTOM edge,
    both 0..1); image = full path of the picture file, None if the file names none.
    geometry=False reads the picture name only (tri and uv are None).

    Reads what this package writes (kiti_logo.dae_text) and what a plain export looks like:
    <triangles>, or <polylist> made of triangles only, with one POSITION source and at most one
    TEXCOORD source. Anything it would draw wrongly raises ValueError: moved or turned <node>s,
    polygons with more than three corners, an up axis other than Z.
    """
    root = ET.parse(path).getroot()
    if _local(root.tag) != 'COLLADA':
        raise ValueError('%s is not a Collada file' % path)
    for el in root.iter():
        el.tag = _local(el.tag)
    image = None
    init = root.find('library_images/image/init_from')
    if init is not None and (init.text or '').strip():
        name = init.text.strip()
        name = name[len('file://'):] if name.startswith('file://') else name
        image = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(path)), name))
    if not geometry:
        return dict(tri=None, uv=None, image=image)

    up = root.find('asset/up_axis')
    if up is not None and (up.text or '').strip() not in ('', 'Z_UP'):
        raise ValueError('%s: up axis %s is not supported (Gazebo ignores it, RViz does not)' % (path, up.text.strip()))
    unit = root.find('asset/unit')
    metre = float(unit.get('meter', 1.0)) if unit is not None else 1.0
    for node in root.iter('node'):
        for t in node:
            if t.tag in ('matrix', 'translate', 'rotate', 'scale', 'lookat', 'skew'):
                raise ValueError('%s: a <node> with <%s> is not supported' % (path, t.tag))

    def source(mesh, ref, width):
        for s in mesh.findall('source'):
            if s.get('id') == ref.lstrip('#'):
                acc = s.find('technique_common/accessor')
                stride = int(acc.get('stride', width)) if acc is not None else width
                a = np.array(s.find('float_array').text.split(), dtype=float).reshape(-1, stride)
                return a[:, :width]
        raise ValueError('%s: source %s not found' % (path, ref))

    tris, uvs = [], []
    for mesh in root.iter('mesh'):
        for prim in list(mesh.findall('triangles')) + list(mesh.findall('polylist')):
            if prim.tag == 'polylist' and set((prim.findtext('vcount') or '').split()) - {'3'}:
                raise ValueError('%s: polygons with more than three corners are not supported' % path)
            inputs = {i.get('semantic'): (i.get('source'), int(i.get('offset', 0))) for i in prim.findall('input')}
            if 'VERTEX' not in inputs:
                raise ValueError('%s: a primitive without VERTEX input' % path)
            step = 1 + max(o for _, o in inputs.values())
            idx = np.array((prim.findtext('p') or '').split(), dtype=int).reshape(-1, 3, step)
            pos_ref = None
            for vs in mesh.findall('vertices'):
                if vs.get('id') == inputs['VERTEX'][0].lstrip('#'):
                    for i in vs.findall('input'):
                        if i.get('semantic') == 'POSITION':
                            pos_ref = i.get('source')
            if pos_ref is None:
                raise ValueError('%s: no POSITION source' % path)
            tris.append(source(mesh, pos_ref, 3)[idx[:, :, inputs['VERTEX'][1]]] * metre)
            if 'TEXCOORD' in inputs:
                uvs.append(source(mesh, inputs['TEXCOORD'][0], 2)[idx[:, :, inputs['TEXCOORD'][1]]])
            else:
                uvs.append(None)
    if not tris:
        raise ValueError('%s has no triangles' % path)
    uv = None if any(u is None for u in uvs) else np.vstack(uvs)
    return dict(tri=np.vstack(tris), uv=uv, image=image)


def mesh_triangles(path):
    """Triangles of a mesh file ((n, 3, 3), file units for STL, metres for Collada), by its ending."""
    if path.lower().endswith('.dae'):
        return read_dae(path)['tri']
    return read_stl(path)


def textured_triangles(tri, uv, image, cell=0.001):
    """
    A triangle set with a picture on it, as many small plain-coloured triangles (for drawing
    without a 3D viewer): tri (n, 3, 3), uv (n, 3, 2) with v from the BOTTOM edge of the picture,
    image (rows, columns, 3 or 4) with row 0 at the TOP. cell = wanted size of a small triangle.
    Returns (small (m, 3, 3), rgb (m, 3)), wound like their parent triangle.
    """
    edge = max(np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1).max(), np.linalg.norm(tri[:, 2] - tri[:, 0], axis=1).max(),
               np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1).max())
    k = int(min(64, max(1, math.ceil(edge / cell))))
    w = []
    for i in range(k):
        for j in range(k - i):
            w.append([(k - i - j, i, j), (k - i - j - 1, i + 1, j), (k - i - j - 1, i, j + 1)])
            if i + j <= k - 2:
                w.append([(k - i - j - 1, i + 1, j), (k - i - j - 2, i + 1, j + 1), (k - i - j - 1, i, j + 1)])
    w = np.array(w, dtype=float) / k                                 # (k*k, 3 corners, 3 weights)
    small = np.einsum('scw,twx->tscx', w, tri).reshape(-1, 3, 3)
    c = np.einsum('scw,twx->tscx', w, uv).reshape(-1, 3, 2).mean(axis=1)
    h, wd = image.shape[:2]
    col = np.clip(np.rint(c[:, 0] * (wd - 1)).astype(int), 0, wd - 1)
    row = np.clip(np.rint((1.0 - c[:, 1]) * (h - 1)).astype(int), 0, h - 1)
    return small, np.asarray(image, dtype=float)[row, col, :3]


def mesh_volume_centroid(tri):
    """
    Volume and centroid of a closed triangle mesh ((n, 3, 3), any unit): (volume, xyz).
    Used to tell which mesh file is which part: the URDF gives each part's mass and centre of mass.
    The volume is negative if the triangles are wound inwards; 0 volume gives the vertex mean.
    """
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0            # signed tetrahedra to the origin
    vol = float(v.sum())
    if abs(vol) < 1e-18:
        return 0.0, tri.reshape(-1, 3).mean(axis=0)
    return vol, ((a + b + c) / 4.0 * v[:, None]).sum(axis=0) / vol


def _unit_cylinder(n=40):
    """Triangles of a cylinder of radius 1 and length 1 along Z, centred on the origin."""
    t = []
    for i in range(n):
        a0, a1 = 2.0 * math.pi * i / n, 2.0 * math.pi * (i + 1) / n
        p0, p1 = (math.cos(a0), math.sin(a0)), (math.cos(a1), math.sin(a1))
        t += [[(p0[0], p0[1], -0.5), (p1[0], p1[1], -0.5), (p1[0], p1[1], 0.5)],
              [(p0[0], p0[1], -0.5), (p1[0], p1[1], 0.5), (p0[0], p0[1], 0.5)],
              [(0.0, 0.0, 0.5), (p0[0], p0[1], 0.5), (p1[0], p1[1], 0.5)],
              [(0.0, 0.0, -0.5), (p1[0], p1[1], -0.5), (p0[0], p0[1], -0.5)]]
    return np.array(t, dtype=float)


def _unit_box():
    c = [(-.5, -.5, -.5), (.5, -.5, -.5), (.5, .5, -.5), (-.5, .5, -.5),
         (-.5, -.5, .5), (.5, -.5, .5), (.5, .5, .5), (-.5, .5, .5)]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (0, 4, 7, 3)]
    return np.array([[c[q[i]] for i in k] for q in quads for k in ((0, 1, 2), (0, 2, 3))], dtype=float)


def visual_triangles(v, find_package):
    """
    Triangles of one visual in the URDF root frame, in metres ((n, 3, 3)), outward facing.
    Mesh: read from its STL or Collada file (None if the file is not there, or is a Collada
    file this module cannot read). Box and cylinder: built here.
    """
    if v['kind'] == 'mesh':
        path = resolve_uri(v['uri'], find_package)
        if not path or not os.path.isfile(path):
            return None
        if path.lower().endswith('.dae'):
            try:
                tri = read_dae(path)['tri'] * np.array(v['scale'])
            except (ValueError, ET.ParseError):
                return None
        else:
            tri = read_stl(path) * np.array(v['scale'])
    elif v['kind'] == 'cylinder':
        tri = _unit_cylinder() * np.array([v['radius'], v['radius'], v['length']])
    elif v['kind'] == 'box':
        tri = _unit_box() * np.array(v['size'])
    else:
        return None
    return tri.dot(v['T'][:3, :3].T) + v['T'][:3, 3]


def visual_texture(v, find_package):
    """
    (uv (n, 3, 2), picture path) for a mesh visual that has a picture on it, in the triangle
    order of visual_triangles(); None for every other visual.
    """
    if v['kind'] != 'mesh':
        return None
    path = resolve_uri(v['uri'], find_package)
    if not path or not path.lower().endswith('.dae') or not os.path.isfile(path):
        return None
    try:
        d = read_dae(path)
    except (ValueError, ET.ParseError):
        return None
    if d['uv'] is None or not d['image']:
        return None
    return d['uv'], d['image']


def bounds(model, find_package):
    """
    {visual name: (min xyz, max xyz, triangles)} for every visual that can be drawn, in the URDF
    root frame, plus the key None for the whole robot. Empty dict if nothing could be read.
    """
    out, lo, hi, total = {}, None, None, 0
    for v in model['visuals']:
        tri = visual_triangles(v, find_package)
        if tri is None or not len(tri):
            continue
        a, b = tri.reshape(-1, 3).min(axis=0), tri.reshape(-1, 3).max(axis=0)
        out[v['name']] = (a, b, len(tri))
        lo = a if lo is None else np.minimum(lo, a)
        hi = b if hi is None else np.maximum(hi, b)
        total += len(tri)
    if lo is not None:
        out[None] = (lo, hi, total)
    return out
