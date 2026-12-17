#!/usr/bin/env python3
"""
kiti_logo_make.py - make the KITI logo plates for the two side walls of the KITI picture.

    rosrun daga_guided_follower kiti_logo_make.py              (writes into this package's meshes/)
    rosrun daga_guided_follower kiti_logo_make.py --width 0.12 --z 0.40
    rosrun daga_guided_follower kiti_logo_make.py --logo ~/other_logo.png

Reads the logo picture (default: kiti_description/Kiti-Logo.png, a PNG with a see-through
background) and the parts of urdf/kiti_look.urdf, finds the side walls of the body, and writes
    meshes/kiti_logo.png         the logo, see-through where the logo file is
    meshes/kiti_logo_left.dae    plate on the left wall, lying on it like a sticker
    meshes/kiti_logo_right.dae   plate on the right wall
Only the drawn pieces of the logo become plate: where the logo file is see-through there is no
plate and the body is seen (see daga_guided_follower/kiti_logo.py).
urdf/kiti_look.urdf already shows the two plates (visuals logo_left and logo_right), so after a
new run of this tool nothing else has to be edited. Run it again whenever the logo picture, its
place or its size should change, or when the body parts of the URDF were moved or recoloured.

Needs python3-pil. Reads and writes files only: no ROS master, no Gazebo, no RViz.
DISPLAY ONLY: the plates are no collision shape and no sensor sees them.
"""
import argparse
import os
import sys

import numpy as np
import rospkg

from daga_guided_follower import kiti_logo as kl
from daga_guided_follower import kiti_model as km


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--logo', default='', help='logo picture (default: kiti_description/Kiti-Logo.png)')
    ap.add_argument('--urdf', default='', help='URDF of the picture (default: urdf/kiti_look.urdf)')
    ap.add_argument('--out-dir', default='', help='where to write (default: meshes/ of this package)')
    ap.add_argument('--x', type=float, default=kl.LOGO_CENTRE_X, help='centre of the logo along the robot [m]')
    ap.add_argument('--z', type=float, default=kl.LOGO_CENTRE_Z, help='centre of the logo above the ground [m]')
    ap.add_argument('--width', type=float, default=kl.LOGO_WIDTH_M,
                    help='length of the drawn logo, first to last coloured pixel [m]; the height follows')
    ap.add_argument('--gap', type=float, default=kl.LOGO_GAP_M, help='distance of the plate from the wall [m]')
    ap.add_argument('--cell', type=float, default=kl.LOGO_CELL_M, help='size of one square of the plate [m]')
    ap.add_argument('--background', type=int, nargs=3, default=None, metavar=('R', 'G', 'B'),
                    help='colour under the see-through parts, 0..255 each (default: the colour of the body part behind the logo)')
    a = ap.parse_args()

    rp = rospkg.RosPack()
    pkg = rp.get_path('daga_guided_follower')
    logo = os.path.expanduser(a.logo) or os.path.join(rp.get_path('kiti_description'), 'Kiti-Logo.png')
    urdf = os.path.expanduser(a.urdf) or os.path.join(pkg, 'urdf', 'kiti_look.urdf')
    out = os.path.expanduser(a.out_dir) or os.path.join(pkg, 'meshes')
    os.makedirs(out, exist_ok=True)

    with open(urdf) as f:
        model = km.load_urdf(f.read())
    body, behind = [], None
    for v in model['visuals']:
        if v['name'].startswith('logo_'):                     # an earlier plate is not part of the wall
            continue
        tri = km.visual_triangles(v, rp.get_path)
        if tri is None:
            print('ERROR: the file of part %s is missing: %s' % (v['name'], v['uri']))
            return 1
        body.append(tri)
        d = kl.side_surface(tri, kl.LEFT, [a.x], [a.z])[0, 0]  # which part is the wall at the logo's centre
        if not np.isnan(d) and (behind is None or d > behind[0]):
            behind = (d, v)
    body = np.vstack(body)
    if behind is None:
        print('ERROR: there is no wall at x %.3f z %.3f' % (a.x, a.z))
        return 1
    rgb = np.array((behind[1]['rgba'] or (0.7, 0.7, 0.7, 1.0))[:3])
    background = tuple(a.background) if a.background else tuple(int(round(255 * c)) for c in rgb)
    shine = kl.plate_shine(background)

    tex = os.path.join(out, kl.TEXTURE_FILE)
    info = kl.logo_texture(logo, tex, background)
    alpha = kl.texture_alpha(tex)
    box = kl.ink_box(alpha)
    print('Logo picture: %s (%d x %d), drawn part x %d..%d, y %d..%d' % ((logo,) + info['source_size'] + (
        info['box'][0], info['box'][2] - 1, info['box'][1], info['box'][3] - 1)))
    print('Body behind : part %s, colour %s' % (behind[1]['name'], background))
    print('Written     : %s (%d x %d, see-through, %.1f %% of it drawn; logo in pixels x %d..%d, y %d..%d)' % (
        (tex,) + info['size'] + (100.0 * (alpha > kl.ALPHA_INK).mean(), box[0], box[2] - 1, box[1], box[3] - 1)))
    for side, word in ((kl.LEFT, 'left'), (kl.RIGHT, 'right')):
        p = kl.logo_plate(body, side, alpha, centre_x=a.x, centre_z=a.z, logo_width=a.width, gap=a.gap, cell=a.cell)
        note = ('KITI logo plate for the %s side wall of urdf/kiti_look.urdf, in base_link, metres. Display only. '
                'Made by scripts/kiti_logo_make.py: centre x %.4f z %.4f, drawn logo %.3f m long, %.1f mm off the wall, '
                'squares of %.1f mm, only squares with a piece of the logo exist. '
                'Do not edit by hand: run the tool again.' % (word, a.x, a.z, a.width, 1000 * a.gap, 1000 * a.cell))
        path = os.path.join(out, kl.PLATE_FILES[side])
        with open(path, 'w') as f:
            f.write(kl.dae_text(p, kl.TEXTURE_FILE, name='kiti_logo_' + word, note=note, specular=shine))
        y = side * p['vertices'][:, 1]
        squares = len(p['faces']) // 2
        whole = int(round(p['size'][1] / a.cell)) * int(round((p['x'][1] - p['x'][0]) / a.cell))
        print('Written     : %s' % path)
        print('   %s wall: drawn logo x %.3f .. %.3f, z %.3f .. %.3f (%.3f x %.3f m), %d of %d squares exist, %d triangles' % (
            word, p['drawn'][0], p['drawn'][1], p['drawn'][2], p['drawn'][3], p['drawn'][1] - p['drawn'][0],
            p['drawn'][3] - p['drawn'][2], squares, whole, len(p['faces'])))
        print('   distance from the centre line %.1f .. %.1f mm, off the wall %.1f .. %.1f mm' % (
            1000 * y.min(), 1000 * y.max(), 1000 * p['clear'][0], 1000 * p['clear'][1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
