#!/usr/bin/env python3
"""
kiti_paint_make.py - make the blue paint of the lower band of the KITI picture.

    rosrun daga_guided_follower kiti_paint_make.py             (writes into this package's meshes/)
    rosrun daga_guided_follower kiti_paint_make.py --out-dir /tmp/try

DISPLAY ONLY. The printed body shell of the KITI picture is two STL files, and an STL file has
one colour. On the robot the lower part of that shell is blue (kiti_description/Figure 1.jpg and
One.3.24.jpg), so the blue is its own thin part, lying on the shell like paint:

    meshes/kiti_paint_lower_band.stl     in base_link, metres

urdf/kiti_look.urdf already shows it (visual paint_lower_band, colour kiti_blue), so after a new
run nothing else has to be changed. The files of kiti_description are only read.
Where the band is, and why, is written at the top of src/daga_guided_follower/kiti_paint.py.
"""
import argparse
import os
import sys

import numpy as np
import rospkg

from daga_guided_follower import kiti_model as km
from daga_guided_follower import kiti_paint as kp


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--urdf', default='', help='URDF of the picture (default: urdf/kiti_look.urdf)')
    ap.add_argument('--out-dir', default='', help='where to write (default: meshes/ of this package)')
    ap.add_argument('--shell', nargs='+', default=list(kp.SHELL_PARTS), help='the visuals that make the body shell')
    ap.add_argument('--gap', type=float, default=kp.PAINT_GAP_M, help='distance of the paint from the shell [m]')
    a = ap.parse_args()

    rp = rospkg.RosPack()
    pkg = rp.get_path('daga_guided_follower')
    urdf = os.path.expanduser(a.urdf) or os.path.join(pkg, 'urdf', 'kiti_look.urdf')
    out = os.path.expanduser(a.out_dir) or os.path.join(pkg, 'meshes')
    os.makedirs(out, exist_ok=True)

    with open(urdf) as f:
        model = km.load_urdf(f.read())
    shell = []
    for name in a.shell:
        found = [v for v in model['visuals'] if v['name'] == name]
        tri = km.visual_triangles(found[0], rp.get_path) if found else None
        if tri is None:
            print('ERROR: shell part %s is not in the URDF, or its file is missing' % name)
            return 1
        shell.append(tri)
    shell = np.vstack(shell)

    try:
        band = kp.lower_band(shell, gap=a.gap)
    except ValueError as e:
        print('ERROR: %s' % e)
        return 1
    path = os.path.join(out, kp.BAND_FILE)
    with open(path, 'wb') as f:
        f.write(kp.stl_bytes(band['tri'], name=kp.BAND_NOTE))

    p = band['tri'].reshape(-1, 3)
    print('Body shell  : %s, %d triangles' % (' + '.join(a.shell), len(shell)))
    for side, word in ((1, 'left'), (-1, 'right')):
        e = band['eyes'][side]
        print('Lower front light opening, %-5s: %.1f .. %.1f deg from straight ahead, z %.4f .. %.4f m' % (
            word, e['inner_deg'], e['outer_deg'], e['low'], e['high']))
    print('Band        : upper edge at z %.4f m outside the front; the front +-%.1f deg follows the line drawn in the shell' % (
        band['top'], band['front_deg']))
    print('Written     : %s' % path)
    print('   %d triangles, %.4f m2 painted, %.1f mm off the shell' % (len(band['tri']), band['area'], 1000 * a.gap))
    print('   x %.3f .. %.3f   y %.3f .. %.3f   z %.3f .. %.3f' % (
        p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
