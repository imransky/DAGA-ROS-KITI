#!/usr/bin/env bash
# start_sitl.sh - start ArduRover 4.4.0 SITL for the DAGA simulation.
#
# Usage: start_sitl.sh [--map N] [--frame gazebo-rover|rover-skid] [--wipe] [--console]
#
#   --frame gazebo-rover  (default) physics from Gazebo via the legacy
#                         ArduPilot plugin (UDP 9002/9003, lockstep)
#   --frame rover-skid    ArduPilot's built-in skid-steer physics, no Gazebo
#                         (Stage-1/2 test: SITL <-> MAVROS only)
#
# MAVLink endpoints (explicit, never the ambiguous default):
#   SERIAL0 tcp:127.0.0.1:5760  <- MAVROS  (fcu_url tcp://127.0.0.1:5760)
#       direct link, like MAVROS <-> Pixhawk USB/serial on the Jetson.
#       NO MAVProxy in between: a GCS on the MAVROS link pulls the mission after
#       every change and collided with MAVROS mission clear/push (observed:
#       "/mavros/mission/clear responded with an error" -> REROUTE_UPLOAD_FAILED).
#   SERIAL1 tcp:127.0.0.1:5762  optional GCS (QGC / MAVProxy) for watching only.
#   --mavproxy : old behaviour (MAVProxy console, UDP 14550/14560) for debugging.
#
# Home is the DAGA calibration reference cell of the selected map
# (cfg.refGps), which is also the Gazebo world origin.
set -e
MAP=1
FRAME=gazebo-rover
WIPE=""
CONSOLE=""
MAVPROXY=0
EXTRA=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --map) MAP="$2"; shift 2;;
    --frame) FRAME="$2"; shift 2;;
    --wipe) WIPE="-w"; shift;;
    --console) CONSOLE="--console --map"; MAVPROXY=1; shift;;
    --mavproxy) MAVPROXY=1; shift;;
    __name:=*|__log:=*) shift;;   # roslaunch adds these
    *) EXTRA+=("$1"); shift;;
  esac
done

ARDUPILOT_HOME="${ARDUPILOT_HOME:-$HOME/ardupilot}"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if command -v rospack >/dev/null 2>&1 && rospack find daga_simulation >/dev/null 2>&1; then
  PKG_DIR="$(rospack find daga_simulation)"
fi
PARAMS="$PKG_DIR/config/rover_sitl.params"

HOME_LOC=$(python3 -I - "$PKG_DIR" "$MAP" <<'EOF'
import sys
sys.path.insert(0, sys.argv[1] + '/src')
from daga_simulation import daga_geo as g
c = g.map_config(int(sys.argv[2]))
print('%.9f,%.9f,0,0' % c['refGps'])
EOF
)

if [[ ! -x "$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py" ]]; then
  echo "ERROR: ArduPilot not found at $ARDUPILOT_HOME (set ARDUPILOT_HOME)" >&2
  exit 1
fi

LOGDIR="${DAGA_SIM_LOG_DIR:-$HOME/.ros/daga_sim}/sitl"
mkdir -p "$LOGDIR"
cd "$LOGDIR"
echo "[start_sitl] ArduPilot : $ARDUPILOT_HOME ($(git -C "$ARDUPILOT_HOME" describe --tags --always 2>/dev/null))"
echo "[start_sitl] frame     : $FRAME   map: $MAP   home: $HOME_LOC"
echo "[start_sitl] params    : $PARAMS"
if [[ "$MAVPROXY" == "1" ]]; then
  LINK=(--out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14560 $CONSOLE)
  echo "[start_sitl] link      : MAVProxy -> udp 14550 (MAVROS fcu_url udp://:14550@)"
else
  LINK=(--no-mavproxy)
  echo "[start_sitl] link      : direct SERIAL0 tcp:5760 (MAVROS fcu_url tcp://127.0.0.1:5760)"
fi
exec python3 "$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py" \
  -v Rover -f "$FRAME" --no-rebuild $WIPE \
  --custom-location="$HOME_LOC" \
  --add-param-file="$PARAMS" \
  "${LINK[@]}" "${EXTRA[@]}"
