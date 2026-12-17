#!/usr/bin/env python3
"""
kiti_display_urdf.py - print a URDF as a standing-still picture of the robot (all joints fixed).

    kiti_display_urdf.py <file.xacro | file.urdf>

Used by launch/include/kiti_model.launch to fill the robot_description parameter that RViz
shows. xacro is expanded first. Display only: see daga_guided_follower/kiti_model.py.
"""
import subprocess
import sys

from daga_guided_follower import kiti_model as km


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('__') and ':=' not in a]
    if len(args) != 1:
        sys.stderr.write(__doc__)
        return 2
    sys.stdout.write(km.freeze_joints(subprocess.check_output(['xacro', args[0]]).decode()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
