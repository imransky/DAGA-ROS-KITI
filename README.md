# DAGA-ROS-KITI

Outdoor navigation of the KITI delivery robot with the DAGA path planner:
MATLAB plans the route, ROS Noetic drives it through MAVROS and a Pixhawk (ArduRover 4.4.0).
PhD research code, private.

**Status (2026-12-17):** runs in simulation (Gazebo 11 + ArduRover SITL) with real MATLAB DAGA.
Not yet driven on the real robot.

## Content

| Folder | What it is |
|---|---|
| `matlab/` | The whole Windows "DAGA New" folder: DAGA planner, initial mission script, reroute server, maps. Its `daga_mission_manager.py` is an older copy; the one in use is in `daga_navigation/` |
| `daga_guided_follower/` | Jetson navigation in GUIDED mode: DAGA route + move_base/DWA, collision monitor, MAVROS bridge |
| `daga_simulation/` | Gazebo worlds, SITL launch files, live map, recorders, validation |
| `daga_jackal/` | Not in this repository since 2026-12-19: the Clearpath Jackal package has its own repository, `DAGA-ROS-Jackal` (its earlier commits remain in this repository's history) |
| `daga_navigation/` | DAGA v2.2 mission manager (AUTO mode) |
| `kiti_description/` | KITI robot model (URDF, STL parts, logo) |

Rule of the project: DAGA is the only global planner and replanner, DWA is the only local planner.

## Set up the ROS side

Ubuntu 20.04 with ROS Noetic. The packages must be somewhere below `~/catkin_ws/src`:

```bash
cd ~/catkin_ws/src
git clone git@github.com:imransky/DAGA-ROS-KITI.git
cd ~/catkin_ws
rosdep install --from-paths src/DAGA-ROS-KITI --ignore-src -r -y
catkin_make
```

The simulation also needs ArduPilot (Rover-4.4.0) and the `ardupilot_gazebo` plugin, which are not
in this repository. See `daga_simulation/README_SIMULATION.md`. Gazebo must find the models, so point it at the clone:
`export GAZEBO_MODEL_PATH=~/catkin_ws/src/DAGA-ROS-KITI/daga_simulation/models:$GAZEBO_MODEL_PATH`

## Run the simulation with MATLAB

1. In `matlab/daga_runtime_settings.m` set `rt.jetsonIp` (ROS machine) and `rt.laptopIp` (MATLAB machine).
   Both addresses change with DHCP.
2. On the ROS machine:
   `roslaunch daga_guided_follower guided_nav_sim.launch rover_model:=kiti spawn_obstacle:=false rviz:=true gui:=false`
3. In MATLAB run `DAGA_initial_mission_ros`, click the goal, then run `daga_ros_reroute_server_integrated`.

Real robot: `daga_guided_follower/launch/guided_nav.launch` (not tested on hardware yet).
Details: `daga_guided_follower/README.md`, `daga_simulation/README_SIMULATION.md`, `matlab/README_BN.txt`.

## Not in this repository

Mission results, rosbags, SITL logs and build folders (see `.gitignore`), and the Google Maps key of the
live map, which is read from `~/.daga_google_maps_key`. Never commit a key or password.
