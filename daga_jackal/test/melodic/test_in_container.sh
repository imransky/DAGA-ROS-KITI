#!/bin/bash
# TEST TOOL ONLY. Runs INSIDE the Melodic container of test/melodic/Dockerfile (see there for the
# two commands). It builds and tests a COPY of the package (mounted read-only at /src_ro).
# It starts no launch file, no roscore and no node: build, the unit tests, the offline check,
# the plugin loader, imports, and roslaunch's parser only.
# Expected at the end: catkin_make exit 0, check_env "ready", 101 unit tests OK (2 skipped on
# purpose), 6 of 6 offline cases, "createInstance OK", and import failures only for the two
# Gazebo spawn scripts (the simulation is not installed in this image).
set -o pipefail
source /opt/ros/melodic/setup.bash
echo "===== 1 system"
. /etc/os-release; echo "$PRETTY_NAME"; python3 --version; python --version 2>&1
echo "ROS_DISTRO=$ROS_DISTRO ROS_PYTHON_VERSION=$ROS_PYTHON_VERSION"
python3 -c "import numpy, yaml; print('python3: numpy', numpy.__version__, 'PyYAML', yaml.__version__)"
gcc --version | head -1; cmake --version | head -1
for p in catkin rospy actionlib dynamic_reconfigure move_base dwa_local_planner costmap_2d mavros twist_mux tf2_ros; do printf "%s %s | " $p "$(rosversion $p)"; done; echo
echo "===== 2 build"
mkdir -p /ws/src && cp -r /src_ro /ws/src/daga_jackal && cd /ws
catkin_make > /tmp/build.log 2>&1; rc=$?; echo "catkin_make exit $rc"; grep -c "Built target" /tmp/build.log | sed 's/^/built targets: /'
grep -iE "error|warning" /tmp/build.log | grep -v "^--" | head -20; [ $rc -ne 0 ] && tail -40 /tmp/build.log
source devel/setup.bash
echo "===== 3 check_env.py"
rosrun daga_jackal check_env.py; echo "check_env exit $?"
echo "===== 4 unit tests (python3 = $(python3 --version 2>&1))"
cd /ws/src/daga_jackal
PYTHONDONTWRITEBYTECODE=1 python3 test/test_nav.py > /tmp/unit.log 2>&1; echo "unit tests exit $?"; tail -n 4 /tmp/unit.log; grep -E "^(ERROR|FAIL)|skipped" /tmp/unit.log | head -20
PYTHONDONTWRITEBYTECODE=1 python3 test/test_nav.py -v 2>&1 | grep -iE "skip" | head -10
echo "===== 5 offline check (three nodes, fake ROS, real Melodic message classes under Python 3)"
PYTHONDONTWRITEBYTECODE=1 python3 test/offline_glue_check.py > /tmp/glue.log 2>&1; echo "offline check exit $?"; grep -E "^CASE|GLUE CHECK|  FAIL|Traceback|Error|real-robot TF: the Jackal" /tmp/glue.log | cut -c1-220
echo "===== 6 planner plugin"
rospack plugins --attrib=plugin nav_core | grep daga
g++ -std=c++14 -o /tmp/load_plugin test/load_plugin.cpp $(pkg-config --cflags --libs roscpp pluginlib nav_core) 2>&1 | head -10; /tmp/load_plugin; echo "load_plugin exit $?"
echo "===== 7 imports of every node under Python 3 (module top level only, nothing is started)"
python3 - <<'PY'
import glob, importlib.util, os, sys, traceback
bad = 0
for f in sorted(glob.glob('scripts/*.py')):
    name = os.path.basename(f)[:-3]
    try:
        spec = importlib.util.spec_from_file_location('chk_' + name, f)
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)          # __name__ != '__main__': defines classes, imports ROS modules, runs nothing
        print('  ok     ', name)
    except SystemExit as e:
        print('  exit   ', name, e)
    except Exception as e:
        bad += 1
        print('  FAILED ', name, type(e).__name__, str(e)[:150])
print('import failures:', bad)
PY
echo "===== 8 launch files parsed by Melodic's roslaunch (nothing is started)"
for f in jackal_nav.launch jackal_nav_fake.launch; do n=$(roslaunch --nodes daga_jackal $f 2>/tmp/l.err | wc -l); echo "$f: $n nodes $(head -c 300 /tmp/l.err | tr '\n' ' ')"; done
roslaunch --dump-params daga_jackal jackal_nav.launch 2>/tmp/l.err | grep -c ":" | sed 's/^/jackal_nav.launch parameters dumped: /'; head -c 300 /tmp/l.err
roslaunch --nodes daga_jackal jackal_nav_sim.launch 2>&1 | tail -2 | cut -c1-200
echo "===== 9 dynamic_reconfigure client + actionlib client classes importable under Python 3"
python3 -c "
import dynamic_reconfigure.client as c, actionlib, inspect, sys
print('dynamic_reconfigure client from', inspect.getsourcefile(c))
print('actionlib from', inspect.getsourcefile(actionlib))
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf2_msgs.msg import TFMessage
from mavros_msgs.srv import CommandLong, StreamRate
from mavros_msgs.msg import State, GPSRAW, WaypointList, WaypointReached, StatusText
import rospy
print('rospy from', inspect.getsourcefile(rospy), '| python', sys.version.split()[0])
try:
    import tf2_ros
    print('tf2_ros imports under python3 here (unexpected)')
except Exception as e:
    print('tf2_ros under python3:', type(e).__name__, str(e)[:100], '-> the reason for tf_lite')
"
echo "===== done"
