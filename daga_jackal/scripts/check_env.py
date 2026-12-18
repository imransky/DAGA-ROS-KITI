#!/usr/bin/env python3
"""
check_env.py - TOOL, run by hand. Is this computer ready to run daga_jackal?

    rosrun daga_jackal check_env.py            # after: source <workspace>/devel/setup.bash

It starts nothing, needs no roscore and talks to no robot. It only tries to import what the
nodes import and looks for the ROS packages the launch files start, then prints what is missing
and the apt line that brings it. Made for the first setup on a Jackal that still has ROS
Melodic (Ubuntu 18.04), where ROS itself is Python 2 and these nodes are Python 3; it is just
as valid on ROS Noetic.
"""
from __future__ import print_function

import importlib
import os
import sys

DISTRO = os.environ.get('ROS_DISTRO', '')
MELODIC_LIKE = os.environ.get('ROS_PYTHON_VERSION', '') == '2' or DISTRO in ('melodic', 'kinetic')

# module -> apt package that provides it for Python 3 (Melodic, Noetic)
PY_MODULES = [
    ('yaml', 'python3-yaml', 'python3-yaml'),
    ('numpy', 'python3-numpy', 'python3-numpy'),
    ('rospkg', 'python3-rospkg-modules', 'python3-rospkg'),
    ('catkin_pkg', 'python3-catkin-pkg-modules', 'python3-catkin-pkg'),
    ('netifaces', 'python3-netifaces', 'python3-netifaces'),
]
# nice to have: the nodes run without them (module, apt package, what is lost without it)
OPTIONAL_MODULES = [
    ('PIL', 'python3-pil', 'no DAGA walls on the live map; the headless test has no walls'),
    ('matplotlib', 'python3-matplotlib', 'no picture (.png) in the mission record; the .csv files are still written'),
]
# module -> ROS package (apt: ros-<distro>-<name with dashes>)
ROS_MODULES = [
    ('rospy', 'rospy'), ('std_msgs.msg', 'std_msgs'), ('std_srvs.srv', 'std_srvs'),
    ('geometry_msgs.msg', 'geometry_msgs'), ('sensor_msgs.msg', 'sensor_msgs'), ('nav_msgs.msg', 'nav_msgs'),
    ('tf2_msgs.msg', 'tf2_msgs'), ('geographic_msgs.msg', 'geographic_msgs'),
    ('actionlib', 'actionlib'), ('actionlib_msgs.msg', 'actionlib_msgs'), ('move_base_msgs.msg', 'move_base_msgs'),
    ('dynamic_reconfigure.client', 'dynamic_reconfigure'),
    ('mavros_msgs.msg', 'mavros_msgs'), ('mavros_msgs.srv', 'mavros_msgs'),
]
ROS_PACKAGES = ['move_base', 'dwa_local_planner', 'clear_costmap_recovery', 'costmap_2d', 'mavros', 'tf2_ros',
                'twist_mux', 'rosbag']
OWN_MODULES = ['daga_jackal.tf_lite', 'daga_jackal.nav_supervisor', 'daga_jackal.collision', 'daga_jackal.base_gate']
PLUGIN_LIB = 'libdaga_jackal_path_planner.so'


def main():
    problems, apt = [], []

    def line(ok, what, hint=''):
        print('  %s  %s%s' % ('ok     ' if ok else 'MISSING', what, ('   ' + hint) if (hint and not ok) else ''))

    def ros_apt(pkg):
        return 'ros-%s-%s' % (DISTRO or '<distro>', pkg.replace('_', '-'))

    print('daga_jackal environment check')
    print('  Python %s (%s)' % (sys.version.split()[0], sys.executable))
    print('  ROS_DISTRO=%s  ROS_PYTHON_VERSION=%s' % (DISTRO or '(not set: source the ROS setup.bash first)',
                                                      os.environ.get('ROS_PYTHON_VERSION', '(not set)')))
    if sys.version_info < (3, 6):
        print('\nThe nodes need Python 3.6 or newer. Start this with python3, not with python.')
        return 1
    if not DISTRO:
        problems.append('ROS is not sourced in this terminal')

    print('\nPython 3 modules that rospy needs:')
    for mod, apt_melodic, apt_noetic in PY_MODULES:
        try:
            importlib.import_module(mod)
            line(True, mod)
        except Exception as e:
            pkg = apt_melodic if MELODIC_LIKE else apt_noetic
            line(False, mod, '%s  ->  %s' % (type(e).__name__, pkg))
            problems.append(mod)
            apt.append(pkg)

    optional = []
    for mod, pkg, lost in OPTIONAL_MODULES:
        try:
            importlib.import_module(mod)
            line(True, mod)
        except Exception:
            print('  optional %s is missing: %s   ->  %s' % (mod, lost, pkg))
            optional.append(pkg)

    print('\nROS Python modules the nodes import (under THIS Python):')
    for mod, pkg in ROS_MODULES:
        try:
            importlib.import_module(mod)
            line(True, mod)
        except Exception as e:
            follows = any(m in str(e) for m, _a, _b in PY_MODULES)      # only a consequence of the list above
            line(False, mod, '%s: %s  ->  %s' % (type(e).__name__, str(e)[:70],
                                                 'see the list above' if follows else ros_apt(pkg)))
            problems.append(mod)
            if not follows:
                apt.append(ros_apt(pkg))

    print('\nThis package:')
    for mod in OWN_MODULES:
        try:
            importlib.import_module(mod)
            line(True, mod)
        except Exception as e:
            line(False, mod, '%s: %s  (catkin_make, then source devel/setup.bash)' % (type(e).__name__, str(e)[:70]))
            problems.append(mod)
    libs = [os.path.join(p, 'lib', PLUGIN_LIB) for p in os.environ.get('CMAKE_PREFIX_PATH', '').split(os.pathsep) if p]
    built = [f for f in libs if os.path.isfile(f)]
    line(bool(built), 'planner plugin %s%s' % (PLUGIN_LIB, (' (' + built[0] + ')') if built else ''),
         'not built: catkin_make in the workspace, then source devel/setup.bash')
    if not built:
        problems.append(PLUGIN_LIB)

    print('\nROS packages the launch files start:')
    try:
        import rospkg
        rp = rospkg.RosPack()
        for pkg in ROS_PACKAGES + ['daga_jackal']:
            try:
                rp.get_path(pkg)
                line(True, pkg)
            except Exception:
                line(False, pkg, 'not built or not sourced: catkin_make, then source devel/setup.bash'
                     if pkg == 'daga_jackal' else '->  %s' % ros_apt(pkg))
                problems.append(pkg)
                if pkg != 'daga_jackal':
                    apt.append(ros_apt(pkg))
    except Exception:
        print('  (skipped: rospkg is missing, see above)')

    apt = sorted(set(apt))
    print()
    if optional:
        print('Optional:\n    sudo apt install %s' % ' '.join(optional))
    if not problems:
        print('RESULT: ready. Nothing %sis missing on this computer.' % ('needed ' if optional else ''))
        return 0
    print('RESULT: %d thing(s) missing.' % len(problems))
    if apt:
        print('Install:\n    sudo apt install %s' % ' '.join(apt))
    if MELODIC_LIKE:
        print('On Melodic do NOT install the plain "python3-rospkg" / "python3-catkin-pkg": they conflict with\n'
              'the Python 2 ones and apt would remove ROS. The "-modules" packages above are the right ones.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
