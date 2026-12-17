"""
kiti_logo.py - the KITI logo on the two side walls of the KITI picture (v0.3.5).

DISPLAY ONLY, like everything in kiti_model.py: the logo is drawn on the robot in Gazebo and
RViz. It is no collision shape, has no mass, and no sensor sees it.

How it is made
    A logo is a thin plate that lies on the side wall like a sticker: a strip of the wall, pushed
    out by a small gap, with the logo picture laid on it. The wall of the printed body is upright
    but not straight (it turns in towards the front), so the plate follows it column by column.
    The picture is laid on so that it reads correctly from outside on BOTH sides: on the right
    wall its left edge is towards the rear of the robot, on the left wall towards the front.

No background (asked for by the user on 2026-12-16: "only the logo, no background, the body
colour shows")
    Neither viewer blends a see-through picture by itself, so the plate is CUT OUT instead: it is
    made of small squares, and only the squares that hold a drawn piece of the logo exist. Where
    the logo file is see-through there is no plate at all and the body itself is seen.
    Inside a kept square, the pixels that are not part of the logo have the colour of the body
    part behind them, so the soft edge of a letter fades into the body colour. The plate is lit
    like that part (white ambient and diffuse colour under the picture, the same shine), so this
    rim of at most one square does not show.
    The picture file is a PNG with its see-through channel kept (alpha as in the user's file):
    it says which squares are kept, and a viewer that does blend shows the same thing.

Files, written by scripts/kiti_logo_make.py into meshes/
    kiti_logo.png         the user's logo, see-through where the user's file is, body colour
                          under the see-through parts (the picture on the plates)
    kiti_logo_left.dae    plate on the left wall (+Y)   } Collada, metres, in the frame of
    kiti_logo_right.dae   plate on the right wall (-Y)  } urdf/kiti_look.urdf (base_link)

The Collada text is written the way both viewers read it (checked in their source code):
    * Gazebo classic splits number lists at every single blank, so there is exactly one blank
      between numbers and no line break inside a list; every <input> has its own offset.
    * Gazebo ignores <up_axis>; RViz drops the turn that goes with it. Z_UP with the plate under
      a plain <node> gives the same, unturned coordinates in both.
    * Both look for the picture file next to the .dae file, and both flip v (v = 0 is the bottom
      edge of the picture in the file, as Collada defines it).
    * Both draw the picture without blending (no <transparent> in the file), so the see-through
      channel of the picture changes nothing on screen.

No ROS import here, so the unit tests run without a ROS master. PIL is only needed to make the
picture file (logo_texture) and to read it back (texture_alpha).
"""
import numpy as np

LEFT, RIGHT = 1, -1

# Where the logo sits on urdf/kiti_look.urdf, in base_link (metres). Along the robot the centre
# is the middle of the printed body shell (Front_part_01 + Body_rear_02: x -0.289 .. 0.311).
# In height it is the middle of the GREY part of the side wall, as in the two pictures of the
# robot: between the upper edge of the blue lower band (z 0.222, see kiti_paint.py) and the lower
# edge of the blue rim of the top cover (z 0.567). Until v0.3.5 it was the middle of the whole
# shell, 0.344: put that number back, and run scripts/kiti_logo_make.py, to have it there again.
LOGO_CENTRE_X = 0.011
LOGO_CENTRE_Z = 0.395
LOGO_WIDTH_M = 0.16            # length of the DRAWN logo along the wall, first to last coloured pixel
                               # (0.32 m in the first version; the user asked for at least 50 % smaller)
LOGO_GAP_M = 0.002             # how far the plate stands off the wall
LOGO_CELL_M = 0.002            # size of one square of the plate (squares without logo are left out)

TEXTURE_SIZE = (1024, 512)     # pixels, width x height (powers of two)
TEXTURE_MARGIN = 0.02          # free rim above and below the logo, as a share of its height
ALPHA_INK = 16                 # of 255: a pixel more opaque than this is a drawn piece of the logo
# colour the SDF of kiti_model.sim_model_with_visuals gives every plain-coloured part as shine
PART_SPECULAR = 0.1

TEXTURE_FILE = 'kiti_logo.png'
PLATE_FILES = {LEFT: 'kiti_logo_left.dae', RIGHT: 'kiti_logo_right.dae'}


def side_surface(tri, side, xs, zs):
    """
    What a viewer standing beside the robot sees first: |y| of the outermost surface at every
    (z, x) of the grid, as a (len(zs), len(xs)) array; NaN where nothing is hit.
    tri: (n, 3, 3) triangles in base_link; side: LEFT (+Y) or RIGHT (-Y).
    """
    tri = np.asarray(tri, dtype=float)
    xs, zs = np.asarray(xs, dtype=float), np.asarray(zs, dtype=float)
    lo, hi = tri.min(axis=1), tri.max(axis=1)
    keep = ((hi[:, 0] >= xs.min()) & (lo[:, 0] <= xs.max()) & (hi[:, 2] >= zs.min()) & (lo[:, 2] <= zs.max())
            & ((side * tri[:, :, 1]).max(axis=1) > 0.0))
    a, b, c = tri[keep, 0], tri[keep, 1], tri[keep, 2]
    gx, gz = np.meshgrid(xs, zs)
    px, pz = gx.ravel(), gz.ravel()
    best = np.full(len(px), -np.inf)
    for i in range(0, len(a), 2000):
        A, B, C = a[i:i + 2000], b[i:i + 2000], c[i:i + 2000]
        e0x, e0z = (B - A)[:, 0, None], (B - A)[:, 2, None]
        e1x, e1z = (C - A)[:, 0, None], (C - A)[:, 2, None]
        den = e0x * e1z - e0z * e1x
        ok = np.abs(den) > 1e-14                              # triangles seen edge-on hide nothing
        den = np.where(ok, den, 1.0)
        dx, dz = px[None, :] - A[:, 0, None], pz[None, :] - A[:, 2, None]
        s = (dx * e1z - dz * e1x) / den
        t = (e0x * dz - e0z * dx) / den
        hit = ok & (s >= -1e-9) & (t >= -1e-9) & (s + t <= 1.0 + 1e-9)
        y = side * (A[:, 1, None] + s * (B - A)[:, 1, None] + t * (C - A)[:, 1, None])
        best = np.maximum(best, np.where(hit, y, -np.inf).max(axis=0))
    best[~np.isfinite(best)] = np.nan
    return best.reshape(len(zs), len(xs))


def plate(tri, side, centre_x=LOGO_CENTRE_X, centre_z=LOGO_CENTRE_Z, width=LOGO_WIDTH_M, aspect=2.0,
          gap=LOGO_GAP_M, cell=LOGO_CELL_M, alpha=None, ink=ALPHA_INK):
    """
    The logo plate for one side wall of the body `tri` ((n, 3, 3) triangles in base_link).
    The whole picture covers a sheet `width` long (measured along x) and width / aspect high,
    centred on (centre_x, centre_z), `gap` outside the outermost surface. The sheet is made of
    squares of about `cell`.
    alpha: None = the whole sheet is the plate. Otherwise the see-through channel of the picture
           ((rows, columns), 0..255, row 0 at the TOP): only squares that hold a pixel more
           opaque than `ink` become part of the plate; the rest of the sheet does not exist.
    Returns dict(vertices (m, 3), normals (m, 3), uv (m, 2), faces (k, 3) corner numbers,
                 size (length of the sheet along the wall, height), x (from, to), z (from, to)
                 of the sheet, drawn (x from, x to, z from, z to) of the squares that exist,
                 clear (smallest, largest distance from the sheet to the wall)).
    Faces are wound anticlockwise seen from outside (outward facing), like the STL parts.
    Raises ValueError if there is no wall behind some part of the sheet, or if no square is kept.
    """
    height = width / aspect
    cols, rows = max(2, int(round(width / cell))), max(1, int(round(height / cell)))
    xs = np.linspace(centre_x - 0.5 * width, centre_x + 0.5 * width, cols + 1)
    zs = np.linspace(centre_z - 0.5 * height, centre_z + 0.5 * height, rows + 1)
    # the wall behind the sheet, looked at twice as finely as the plate is made
    fx = np.linspace(xs[0], xs[-1], 2 * cols + 1)
    fz = np.linspace(zs[0], zs[-1], 2 * rows + 1)
    wall = side_surface(tri, side, fx, fz)
    if np.isnan(wall).any():
        raise ValueError('no wall behind the whole plate: x %.3f .. %.3f, z %.3f .. %.3f' % (xs[0], xs[-1], zs[0], zs[-1]))
    y = wall.max(axis=0)[0::2] + gap                          # one upright line per column
    clear = np.interp(fx, xs, y)[None, :] - wall              # sheet to wall, everywhere
    if clear.min() < 0.25 * gap:
        raise ValueError('the wall has a bump the plate would cut (%.1f mm left of the %.1f mm gap): '
                         'use a smaller cell or a larger gap' % (1000 * clear.min(), 1000 * gap))
    slope = np.gradient(y, xs)                                # d|y| / dx along the wall
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(xs), np.diff(y)))]
    along = s / s[-1]                                         # 0 at the rear end, 1 at the front end
    u = along if side == RIGHT else 1.0 - along               # the viewer's right is the front on the right wall
    V, N, UV = [], [], []
    for j in range(rows + 1):
        for i in range(cols + 1):
            V.append((xs[i], side * y[i], zs[j]))
            n = np.array([-slope[i], float(side), 0.0])
            N.append(n / np.linalg.norm(n))
            UV.append((u[i], float(j) / rows))
    V, N, UV = np.array(V), np.array(N), np.array(UV)
    keep = np.ones((rows, cols), dtype=bool)
    if alpha is not None:
        a = np.asarray(alpha)
        ph, pw = a.shape[:2]
        for j in range(rows):
            # picture rows of this square (row 0 is the top), one pixel more on each side
            r0 = max(0, int(np.floor((1.0 - float(j + 1) / rows) * ph)) - 1)
            r1 = min(ph, int(np.ceil((1.0 - float(j) / rows) * ph)) + 1)
            for i in range(cols):
                c0 = max(0, int(np.floor(min(u[i], u[i + 1]) * pw)) - 1)
                c1 = min(pw, int(np.ceil(max(u[i], u[i + 1]) * pw)) + 1)
                keep[j, i] = a[r0:r1, c0:c1].max() > ink
        if not keep.any():
            raise ValueError('nothing of the picture is more opaque than %d of 255: there is no logo to show' % ink)
    F = []
    for j in range(rows):
        for i in range(cols):
            if not keep[j, i]:
                continue
            a, b = j * (cols + 1) + i, j * (cols + 1) + i + 1
            c, d = b + cols + 1, a + cols + 1                # a rear-low, b front-low, c front-high, d rear-high
            F += [(a, b, c), (a, c, d)] if side == RIGHT else [(b, a, d), (b, d, c)]
    F = np.array(F, dtype=int)
    used = np.unique(F)                                       # corner points of squares that are left out are dropped
    number = np.full(len(V), -1, dtype=int)
    number[used] = np.arange(len(used))
    V, N, UV, F = V[used], N[used], UV[used], number[F]
    return dict(vertices=V, normals=N, uv=UV, faces=F,
                size=(float(s[-1]), height), x=(float(xs[0]), float(xs[-1])), z=(float(zs[0]), float(zs[-1])),
                drawn=(float(V[:, 0].min()), float(V[:, 0].max()), float(V[:, 2].min()), float(V[:, 2].max())),
                clear=(float(clear.min()), float(clear.max())))


def ink_box(alpha, ink=ALPHA_INK):
    """(left, top, right, bottom) pixel box of the drawn logo in a see-through channel; right and bottom are one past."""
    a = np.asarray(alpha) > ink
    cols, rows = np.nonzero(a.any(axis=0))[0], np.nonzero(a.any(axis=1))[0]
    if not len(cols):
        raise ValueError('nothing of the picture is more opaque than %d of 255' % ink)
    return int(cols[0]), int(rows[0]), int(cols[-1]) + 1, int(rows[-1]) + 1


def logo_plate(tri, side, alpha, centre_x=LOGO_CENTRE_X, centre_z=LOGO_CENTRE_Z, logo_width=LOGO_WIDTH_M,
               gap=LOGO_GAP_M, cell=LOGO_CELL_M):
    """
    plate() for the picture whose see-through channel is `alpha`, sized so that the DRAWN logo
    (first to last coloured pixel) is `logo_width` long. The picture as a whole is a little
    larger by its free rim.
    """
    ph, pw = np.asarray(alpha).shape[:2]
    left, _, right, _ = ink_box(alpha)
    return plate(tri, side, centre_x=centre_x, centre_z=centre_z, width=logo_width * float(pw) / (right - left),
                 aspect=float(pw) / ph, gap=gap, cell=cell, alpha=alpha)


def plate_shine(background):
    """
    The <specular> colour that lets a plate be lit exactly like a plain part of the colour
    `background` (r, g, b, 0..255): that part has the shine PART_SPECULAR, and the picture is
    multiplied onto the plate's own shine.
    """
    return tuple(PART_SPECULAR / max(c / 255.0, 0.05) for c in background)


def _numbers(a, fmt):
    return ' '.join(fmt % (0.0 if abs(x) < 5e-7 else x) for x in np.asarray(a, dtype=float).ravel())


def dae_text(p, image_name, name='kiti_logo', note='', specular=(0.0, 0.0, 0.0)):
    """
    Collada text of a plate() result with the picture `image_name` (a file next to the .dae).
    specular: the shine of the plate. To be lit exactly like a plain part of colour c that has
    the shine PART_SPECULAR, give PART_SPECULAR / c (the picture is multiplied onto it).
    """
    n = len(p['vertices'])
    idx = ' '.join('%d %d %d' % (i, i, i) for i in np.asarray(p['faces']).ravel())
    return """<?xml version="1.0" encoding="utf-8"?>
<!-- %(note)s -->
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_images>
    <image id="%(name)s_image" name="%(name)s_image"><init_from>%(image)s</init_from></image>
  </library_images>
  <library_effects>
    <effect id="%(name)s_effect">
      <profile_COMMON>
        <newparam sid="%(name)s_surface"><surface type="2D"><init_from>%(name)s_image</init_from></surface></newparam>
        <newparam sid="%(name)s_sampler"><sampler2D><source>%(name)s_surface</source></sampler2D></newparam>
        <technique sid="common">
          <phong>
            <emission><color>0 0 0 1</color></emission>
            <ambient><color>1 1 1 1</color></ambient>
            <diffuse><texture texture="%(name)s_sampler" texcoord="UVMap"/></diffuse>
            <specular><color>%(spec)s 1</color></specular>
            <shininess><float>0</float></shininess>
          </phong>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="%(name)s_material" name="%(name)s_material"><instance_effect url="#%(name)s_effect"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="%(name)s_mesh" name="%(name)s">
      <mesh>
        <source id="%(name)s_positions">
          <float_array id="%(name)s_positions_array" count="%(n3)d">%(pos)s</float_array>
          <technique_common><accessor source="#%(name)s_positions_array" count="%(n)d" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>
        </source>
        <source id="%(name)s_normals">
          <float_array id="%(name)s_normals_array" count="%(n3)d">%(nrm)s</float_array>
          <technique_common><accessor source="#%(name)s_normals_array" count="%(n)d" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>
        </source>
        <source id="%(name)s_uv">
          <float_array id="%(name)s_uv_array" count="%(n2)d">%(uv)s</float_array>
          <technique_common><accessor source="#%(name)s_uv_array" count="%(n)d" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common>
        </source>
        <vertices id="%(name)s_vertices"><input semantic="POSITION" source="#%(name)s_positions"/></vertices>
        <triangles material="%(name)s_material_symbol" count="%(nf)d">
          <input semantic="VERTEX" source="#%(name)s_vertices" offset="0"/>
          <input semantic="NORMAL" source="#%(name)s_normals" offset="1"/>
          <input semantic="TEXCOORD" source="#%(name)s_uv" offset="2" set="0"/>
          <p>%(idx)s</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="%(name)s_node" name="%(name)s" type="NODE">
        <instance_geometry url="#%(name)s_mesh">
          <bind_material>
            <technique_common>
              <instance_material symbol="%(name)s_material_symbol" target="#%(name)s_material">
                <bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/>
              </instance_material>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
""" % dict(note=note.replace('--', '- -'), name=name, image=image_name, n=n, n3=3 * n, n2=2 * n, nf=len(p['faces']),
           spec=' '.join('%.4g' % x for x in specular),
           pos=_numbers(p['vertices'], '%.6f'), nrm=_numbers(p['normals'], '%.5f'), uv=_numbers(p['uv'], '%.6f'), idx=idx)


def logo_texture(src, dst, background, size=TEXTURE_SIZE, margin=TEXTURE_MARGIN):
    """
    The picture for the plates: the drawn part of the logo file `src` (its see-through rim cut
    off), centred with a small free rim, as a size[0] x size[1] PNG that is see-through where the
    logo file is. `background` (r, g, b, 0..255) is the colour of the body part behind the logo:
    the colour channels hold the logo laid on that colour, so a soft edge fades into the body
    colour also in a viewer that does not blend (Gazebo and RViz do not).
    Returns dict(box, source_size, size, aspect).
    """
    from PIL import Image
    im = Image.open(src).convert('RGBA')
    box = im.getchannel('A').point(lambda a: 255 if a > 8 else 0).getbbox()
    if box is None:
        raise ValueError('%s is fully see-through' % src)
    logo = im.crop(box)
    aspect = float(size[0]) / size[1]
    rim = margin * logo.size[1]
    h = logo.size[1] + 2.0 * rim
    w = aspect * h
    if w < logo.size[0] + 2.0 * rim:                          # a logo wider than the sheet: the width decides
        w = logo.size[0] + 2.0 * rim
        h = w / aspect
    w, h = int(round(w)), int(round(h))
    at = ((w - logo.size[0]) // 2, (h - logo.size[1]) // 2)
    flat = Image.new('RGBA', (w, h), tuple(int(c) for c in background) + (255,))
    flat.alpha_composite(logo, at)
    see = Image.new('L', (w, h), 0)
    see.paste(logo.getchannel('A'), at)
    # Colour and see-through channel are made smaller separately: together, the colour under
    # the see-through parts would be lost. The Hamming filter has no negative weights, so no
    # pixel overshoots: away from the logo the colour stays exactly the background.
    r, g, b = flat.convert('RGB').resize(size, Image.HAMMING).split()
    Image.merge('RGBA', (r, g, b, see.resize(size, Image.HAMMING))).save(dst, optimize=True)
    return dict(box=box, source_size=im.size, size=tuple(size), aspect=aspect)


def texture_alpha(path):
    """The see-through channel of a picture file as a (rows, columns) array, 0..255 (255 everywhere if it has none)."""
    from PIL import Image
    return np.asarray(Image.open(path).convert('RGBA').getchannel('A'))
