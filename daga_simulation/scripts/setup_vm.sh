#!/usr/bin/env bash
# setup_vm.sh - reproducible install of the DAGA simulation stack on
# Ubuntu 20.04 + ROS Noetic (VirtualBox VM). Safe to re-run.
#
#   Stage 0  inventory      -> $PKG/docs/environment_report_vm.md
#   Stage 1  apt deps       (MAVROS, gazebo_ros, Gazebo 11 dev, build tools)
#   Stage 2  ArduPilot      Rover-4.4.0 tag (matches the KITI Pixhawk 4 firmware),
#                           SITL build only, into ~/ardupilot (kept if already there)
#   Stage 3  ardupilot_gazebo legacy plugin (khancyr, Gazebo 9/11, ArduPilot <= 4.7)
#   Stage 4  catkin build   (existing ~/catkin_ws kept; daga_navigation backed up first)
#
# Usage:  bash setup_vm.sh [--skip-apt] [--skip-ardupilot] [--skip-plugin]
set -euo pipefail
SKIP_APT=0; SKIP_AP=0; SKIP_PLUGIN=0
for a in "$@"; do
  case "$a" in
    --skip-apt) SKIP_APT=1;; --skip-ardupilot) SKIP_AP=1;; --skip-plugin) SKIP_PLUGIN=1;;
  esac
done
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${CATKIN_WS:-$HOME/catkin_ws}"
AP_DIR="${ARDUPILOT_HOME:-$HOME/ardupilot}"
AP_TAG="Rover-4.4.0"
PLUGIN_DIR="$HOME/ardupilot_gazebo"
PLUGIN_COMMIT="a28cab40f939a42d4845390ed5ace6d36618385c"
LOG="$PKG/docs/environment_report_vm.md"
mkdir -p "$PKG/docs"

say() { echo -e "\n=== $* ==="; }

# ---------------------------------------------------------------- Stage 0
say "Stage 0: inventory -> $LOG"
{
  echo "# VM environment report ($(date -Iseconds))"
  echo '```'
  lsb_release -a 2>/dev/null || true
  uname -a
  python3 --version
  (source /opt/ros/noetic/setup.bash && rosversion -d && rosversion roslaunch) || echo "ROS Noetic not sourced"
  gazebo --version 2>/dev/null | head -2 || echo "gazebo: not found"
  (gz sim --versions 2>/dev/null) || echo "gz sim: not installed (expected for Gazebo Classic)"
  which mavros_node 2>/dev/null || true
  (source /opt/ros/noetic/setup.bash && rospack find mavros) 2>/dev/null || echo "mavros: not found"
  echo "--- catkin workspace $WS"
  ls -la "$WS/src" 2>/dev/null || echo "no $WS/src"
  echo "--- VirtualBox graphics"
  (glxinfo -B 2>/dev/null | grep -E "renderer|OpenGL version") || echo "glxinfo not available"
  nproc; free -h | head -2
  echo '```'
} | tee "$LOG"

# ---------------------------------------------------------------- Stage 1
if [[ $SKIP_APT == 0 ]]; then
  say "Stage 1: apt dependencies"
  sudo apt-get update
  sudo apt-get install -y ros-noetic-mavros ros-noetic-mavros-extras \
    ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-plugins libgazebo11-dev \
    git python3-pip python3-dev python3-lxml python3-future python3-pil python3-numpy \
    python3-matplotlib g++ make cmake rsync ccache screen
  if [[ ! -f /usr/share/GeographicLib/geoids/egm96-5.pgm ]]; then
    sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
  fi
  python3 -m pip install --user empy==3.3.4 pymavlink MAVProxy pexpect
fi

# ---------------------------------------------------------------- Stage 2
if [[ $SKIP_AP == 0 ]]; then
  say "Stage 2: ArduPilot $AP_TAG SITL in $AP_DIR"
  if [[ ! -d "$AP_DIR/.git" ]]; then
    git clone -b "$AP_TAG" --depth 1 --recurse-submodules --shallow-submodules \
      https://github.com/ArduPilot/ardupilot "$AP_DIR"
  else
    echo "Existing $AP_DIR found: $(git -C "$AP_DIR" describe --tags --always) (not modified)"
    if [[ "$(git -C "$AP_DIR" describe --tags --always)" != "$AP_TAG" ]]; then
      echo "WARNING: $AP_DIR is not at $AP_TAG. Set ARDUPILOT_HOME to a $AP_TAG checkout"
      echo "         or check it out yourself; this script does not change your checkout."
    fi
  fi
  command -v python >/dev/null || echo "NOTE: ArduPilot waf needs 'python' (sudo apt install python-is-python3)"
  (cd "$AP_DIR" && ./waf configure --board sitl && ./waf rover)
  echo "ArduPilot: $(git -C "$AP_DIR" describe --tags --always) $(git -C "$AP_DIR" rev-parse HEAD)" | tee -a "$LOG"
fi

# ---------------------------------------------------------------- Stage 3
if [[ $SKIP_PLUGIN == 0 ]]; then
  say "Stage 3: legacy ardupilot_gazebo plugin ($PLUGIN_COMMIT)"
  if [[ ! -d "$PLUGIN_DIR/.git" ]]; then
    git clone https://github.com/khancyr/ardupilot_gazebo "$PLUGIN_DIR"
  fi
  git -C "$PLUGIN_DIR" checkout -q "$PLUGIN_COMMIT"
  mkdir -p "$PLUGIN_DIR/build"
  (cd "$PLUGIN_DIR/build" && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j"$(nproc)" && sudo make install)
  echo "ardupilot_gazebo: $(git -C "$PLUGIN_DIR" rev-parse HEAD)" | tee -a "$LOG"
fi

# ---------------------------------------------------------------- Stage 4
say "Stage 4: catkin workspace $WS"
mkdir -p "$WS/src"
SRC_PKGS="$(cd "$PKG/.." && pwd)"
if [[ "$SRC_PKGS" != "$WS/src" ]]; then
  STAMP=$(date +%Y%m%d_%H%M%S)
  if [[ -d "$WS/src/daga_navigation" ]]; then
    mkdir -p "$HOME/daga_backups"
    cp -a "$WS/src/daga_navigation" "$HOME/daga_backups/daga_navigation_$STAMP"
    echo "Backed up existing daga_navigation -> ~/daga_backups/daga_navigation_$STAMP"
  fi
  rsync -a "$SRC_PKGS/daga_simulation/" "$WS/src/daga_simulation/"
  if [[ -d "$SRC_PKGS/daga_navigation" ]]; then
    rsync -a "$SRC_PKGS/daga_navigation/" "$WS/src/daga_navigation/"
  fi
fi
source /opt/ros/noetic/setup.bash
cd "$WS"
if [[ -d "$WS/.catkin_tools" ]]; then catkin build; else catkin_make; fi
grep -q "catkin_ws/devel/setup.bash" "$HOME/.bashrc" || echo "source $WS/devel/setup.bash" >> "$HOME/.bashrc"
grep -q "ARDUPILOT_HOME" "$HOME/.bashrc" || echo "export ARDUPILOT_HOME=$AP_DIR" >> "$HOME/.bashrc"
say "Done. Open a new terminal (or: source $WS/devel/setup.bash) and see README_SIMULATION.md"
