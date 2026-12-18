#!/usr/bin/env python3
"""
jackal_urdf.py - print the URDF of the SIMULATED Jackal (urdf/jackal_daga.urdf.xacro) on stdout.

Used by the launch files as    <param name="robot_description" command="... jackal_urdf.py ..."/>
and by hand:                   rosrun daga_jackal jackal_urdf.py model:=simple > /tmp/jackal.urdf

Arguments are name:=value pairs, passed on to xacro (lidar_x, lidar_y, lidar_z, lidar_yaw,
lidar, scan_topic, ardupilot, fdm_port_in, fdm_port_out) plus:

  model:=auto    (default) Clearpath's own model (jackal_description) when it and everything it
                 needs is installed, otherwise the built-in plain model; which one is said on stderr
  model:=stock   Clearpath's model; an error if it cannot be built
  model:=simple  the built-in plain model (boxes and cylinders, no other package needed)

The two models have the same sizes, masses, wheels and joint names: only the look differs.
Simulation only: on the real robot the Jackal's own software publishes robot_description.
"""
import os
import shutil
import subprocess
import sys


def package_dir():
    try:
        import rospkg
        return rospkg.RosPack().get_path('daga_jackal')
    except Exception:
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def run_xacro(path, model, pairs):
    exe = shutil.which('xacro')
    if exe is None:
        return 127, '', 'xacro not found (source the ROS setup file first)'
    cmd = [exe, path, 'model:=%s' % model] + ['%s:=%s' % kv for kv in sorted(pairs.items())]
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    return p.returncode, p.stdout, p.stderr


def main(argv):
    pairs = {}
    for a in argv:
        if a.startswith('__'):                  # roslaunch / rosrun additions
            continue
        if ':=' not in a:
            sys.exit('jackal_urdf.py: arguments are name:=value pairs, not %r' % a)
        k, v = a.split(':=', 1)
        pairs[k] = v
    model = pairs.pop('model', 'auto')
    if model not in ('auto', 'stock', 'simple'):
        sys.exit('jackal_urdf.py: model must be auto, stock or simple, not %r' % model)
    path = os.path.join(package_dir(), 'urdf', 'jackal_daga.urdf.xacro')
    if model in ('auto', 'stock'):
        code, out, err = run_xacro(path, 'stock', pairs)
        if code == 0:
            sys.stderr.write('[jackal_urdf] model: stock (Clearpath jackal_description)\n')
            sys.stdout.write(out)
            return 0
        if model == 'stock':
            sys.stderr.write(err)
            sys.exit('jackal_urdf.py: the stock Jackal model could not be built (see above). '
                     'Install it:  sudo apt install ros-noetic-jackal-description   or use model:=simple')
        why = (err.strip().splitlines() or ['?'])[0]
        sys.stderr.write('[jackal_urdf] model: simple (built-in plain Jackal). Clearpath\'s model is not '
                         'usable here: %s. For the real look:  sudo apt install '
                         'ros-noetic-jackal-description\n' % why)
    code, out, err = run_xacro(path, 'simple', pairs)
    if code != 0:
        sys.stderr.write(err)
        sys.exit('jackal_urdf.py: xacro failed for the built-in model')
    if model == 'simple':
        sys.stderr.write('[jackal_urdf] model: simple (built-in plain Jackal)\n')
    sys.stdout.write(out)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
