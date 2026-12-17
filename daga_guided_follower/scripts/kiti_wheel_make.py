#!/usr/bin/env python3
"""
kiti_wheel_make.py - make the honeycomb wheels of the KITI picture.

    rosrun daga_guided_follower kiti_wheel_make.py             (writes into this package's meshes/)
    rosrun daga_guided_follower kiti_wheel_make.py --out-dir /tmp/try

DISPLAY ONLY. Writes the tyre (two rows of round holes in each side wall) and its hub:

    meshes/kiti_wheel_tire.stl     the rubber              } wheel frame: origin in the middle
    meshes/kiti_wheel_holes.stl    the inside of the holes } of the wheel, the axle along Y,
    meshes/kiti_wheel_hub.stl      the hub                 } metres

urdf/kiti_look.urdf shows the three six times. The size is that of the wheels of the 3D model
(radius 0.0768 m, width 0.045 m); see src/daga_guided_follower/kiti_wheel.py.
"""
import argparse
import os
import sys

import numpy as np
import rospkg

from daga_guided_follower import kiti_paint as kp
from daga_guided_follower import kiti_wheel as kw


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out-dir', default='', help='where to write (default: meshes/ of this package)')
    ap.add_argument('--radius', type=float, default=kw.WHEEL_RADIUS_M, help='outer radius of the tyre [m]')
    ap.add_argument('--width', type=float, default=kw.WHEEL_WIDTH_M, help='width of the tyre [m]')
    a = ap.parse_args()
    out = os.path.expanduser(a.out_dir) or os.path.join(rospkg.RosPack().get_path('daga_guided_follower'), 'meshes')
    os.makedirs(out, exist_ok=True)
    try:
        rubber, inside = kw.tire_parts(radius=a.radius, width=a.width)
        parts = ((kw.TIRE_FILE, kw.TIRE_NOTE, rubber), (kw.HOLES_FILE, kw.HOLES_NOTE, inside),
                 (kw.HUB_FILE, kw.HUB_NOTE, kw.hub(width=a.width)))
    except ValueError as e:
        print('ERROR: %s' % e)
        return 1
    for name, note, tri in parts:
        path = os.path.join(out, name)
        with open(path, 'wb') as f:
            f.write(kp.stl_bytes(tri, name=note))
        p = tri.reshape(-1, 3)
        print('Written     : %s' % path)
        print('   %d triangles, radius %.4f m, width %.4f m' % (len(tri), np.hypot(p[:, 0], p[:, 2]).max(), np.ptp(p[:, 1])))
    print('Tyre        : %d holes in each of the two rows of a side wall; tyre and holes together are a closed surface: %s' % (
        kw.HOLES, 'yes' if kw.open_edges(np.concatenate([rubber, inside])) == 0 else 'NO'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
