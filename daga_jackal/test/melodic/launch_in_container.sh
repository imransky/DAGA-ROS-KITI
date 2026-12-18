#!/bin/bash
# TEST TOOL ONLY. Runs INSIDE the Melodic container of test/melodic/Dockerfile, never on the
# VM and never on a robot. UNLIKE test_in_container.sh THIS ONE STARTS A LAUNCH FILE: the
# headless jackal_nav_fake.launch (kinematic stand-in robot, no Gazebo, no SITL, no MATLAB),
# with its own ROS master inside the container. It builds a COPY of the package (mounted
# read-only at /src_ro), starts the launch with $LAUNCH_ARGS, waits until the mission ends
# (or $LIMIT_S seconds, default 420), writes the evidence to /out and stops the launch.
#
# On the host (no network for the container; the route is a recorded DAGA route, columns
# wp,lat,lon; start_east / start_north / start_heading_deg are where that route starts):
#   docker run --rm --network none \
#     -e LAUNCH_ARGS='route_csv:=/route/route.csv start_east:=17.963 start_north:=44.922 start_heading_deg:=188.7 obstacle_ahead_m:=0' \
#     -e HOST_UID=$(id -u) -e HOST_GID=$(id -g) \
#     -v "$(rospack find daga_jackal)":/src_ro:ro -v <folder with route.csv>:/route:ro -v <empty folder>:/out \
#     daga-melodic-test bash /src_ro/test/melodic/launch_in_container.sh
# In /out afterwards: summary.txt (what this script printed), launch.log, goal_status.csv,
# events.csv, clearance.csv (body clearance of the stand-in robot), roslog/ (every node's log).
set -u
OUT=/out
LIMIT=${LIMIT_S:-420}
trap 'chown -R ${HOST_UID:-1000}:${HOST_GID:-1000} $OUT 2>/dev/null' EXIT
{
echo "== system"; . /etc/os-release; echo "$PRETTY_NAME"; python3 --version; python2 --version 2>&1
source /opt/ros/melodic/setup.bash
echo "ROS_DISTRO=$ROS_DISTRO ROS_PYTHON_VERSION=${ROS_PYTHON_VERSION:-}"
echo "== build"
mkdir -p /ws/src && cp -r /src_ro /ws/src/daga_jackal && cd /ws
catkin_make > $OUT/build.log 2>&1; echo "catkin_make exit $?"
source /ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost
echo "== launch: roslaunch daga_jackal jackal_nav_fake.launch $LAUNCH_ARGS"
T0=$(date +%s)
roslaunch daga_jackal jackal_nav_fake.launch $LAUNCH_ARGS > $OUT/launch.log 2>&1 &
LP=$!
for i in $(seq 1 40); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done
rostopic echo -p /jackal_nav/goal_status > $OUT/goal_status.csv 2>/dev/null &
rostopic echo -p /jackal_nav/events > $OUT/events.csv 2>/dev/null &
rostopic echo -p /sim_fake_jackal/clearance > $OUT/clearance.csv 2>/dev/null &
rostopic echo -p /jackal_base_bridge/state > $OUT/bridge_state.csv 2>/dev/null &
sleep 12
echo "== 12 s after start"
rosnode list > $OUT/nodes.txt 2>&1; cat $OUT/nodes.txt
echo "-- processes"; ps -eo pid,etimes,pcpu,rss,args | grep -E "daga_jackal|move_base|rosmaster|rosout" | grep -v grep | cut -c1-150
echo "-- planners"; rosparam get /move_base/base_global_planner; rosparam get /move_base/base_local_planner
rosparam get /move_base/recovery_behaviors 2>&1 | head -5
echo "-- /cmd_vel rate"; timeout 6 rostopic hz /cmd_vel 2>&1 | tail -3
END=""
while true; do
  now=$(( $(date +%s) - T0 ))
  if grep -qE "GOAL_REACHED|GOAL_BLOCKED|FAILED|ALREADY_AT_GOAL" $OUT/goal_status.csv 2>/dev/null; then END="status"; break; fi
  if ! kill -0 $LP 2>/dev/null; then END="roslaunch died"; break; fi
  if [ $now -ge $LIMIT ]; then END="time limit ${LIMIT}s"; break; fi
  sleep 2
done
echo "== end of wait: $END after $(( $(date +%s) - T0 )) s"
sleep 3
rosnode list > $OUT/nodes_end.txt 2>&1; echo "nodes alive at the end: $(wc -l < $OUT/nodes_end.txt)"
rostopic echo -n 1 /jackal_nav/goal_status 2>/dev/null | head -3
rostopic echo -n 1 /jackal_nav/status 2>/dev/null | head -3
echo "-- top"; top -b -n 1 | head -15
kill -INT $LP 2>/dev/null; wait $LP 2>/dev/null; echo "roslaunch exit $?"
pkill -f "rostopic echo" 2>/dev/null
echo "== results"
echo "-- goal_status"; cat $OUT/goal_status.csv
echo "-- events"; cat $OUT/events.csv
echo "-- clearance: $(python3 - <<'PY'
import csv
v=[float(r[1]) for r in list(csv.reader(open('/out/clearance.csv')))[1:] if len(r)>1]
print('n=%d min=%.3f m' % (len(v), min(v)) if v else 'no samples')
PY
)"
echo "-- launch.log: ERROR / Traceback / missed-rate lines"
grep -nE "ERROR|Traceback|Exception|process has died|missed its desired rate|Aborting|escalat" $OUT/launch.log | cut -c1-230 | head -60
echo "-- launch.log counts: WARN=$(grep -c 'WARN' $OUT/launch.log) ERROR=$(grep -c 'ERROR' $OUT/launch.log) lines=$(wc -l < $OUT/launch.log)"
echo "-- sim report"; grep -n "sim_fake_jackal\] final" $OUT/launch.log
cp -r /ws/src/daga_jackal/results $OUT/results 2>/dev/null; cp -rL ~/.ros/log/latest $OUT/roslog 2>/dev/null
find $OUT/results -type f 2>/dev/null | head -30
} 2>&1 | tee $OUT/summary.txt
