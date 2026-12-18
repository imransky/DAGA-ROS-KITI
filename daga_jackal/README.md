# daga_jackal

DAGA navigation for a **Clearpath Jackal**, in simulation and on the real robot, as **one
independent ROS 1 package** for **ROS Noetic and ROS Melodic**. Version 0.2.0 (2026-12-19:
Melodic added, section 5.1); 0.1.0 was written 2026-12-18.

**সংক্ষেপে (বাংলা):** এই প্যাকেজটা Jackal রোবটের জন্য আলাদা করে বানানো। KITI-র প্যাকেজগুলোর
(`daga_guided_follower`, `daga_simulation`) কোনো ফাইল এটা ব্যবহার করে না, ওগুলোর কোনো ফাইল বদলায়ওনি।
নিয়ম একই: DAGA (MATLAB) একমাত্র global planner, DWA একমাত্র local planner। অবস্থান আসে Pixhawk
থেকে (শুধু সেন্সর হিসেবে, মোটর চালায় না, arm হয় না), আর DWA-র গতি সরাসরি Jackal-এর নিজের
controller-এ যায় (`/cmd_vel`)। **Gazebo-তে বা আসল রোবটে এখনো চালানো হয়নি**; শুধু Melodic-এর একটা
container-এ headless টেস্ট (হিসাবের রোবট) পাস করেছে: নিচের "What has been checked" দেখুন।
একই প্যাকেজ ROS Noetic (VM, simulation) আর ROS Melodic (আসল Jackal-এর কম্পিউটার) দুটোতেই চলার মতো করে
লেখা; Melodic-এ কী লাগে আর কী এখনো যাচাই হয়নি তা ৫.১ অংশে।

## 1. The rule (PhD validation of DAGA)

| Job | Who | Notes |
|---|---|---|
| Global route, every reroute | **DAGA in MATLAB** | the only global planner and the only replanner |
| Local driving on the route | **`dwa_local_planner`** in `move_base` | the only local planner |
| "Global planner" slot of `move_base` | `daga_jackal/DagaPathPlanner` | hands the DAGA route over, **plans nothing** |
| Position (GPS + IMU + compass) | **Pixhawk EKF3** through MAVROS | read only; the Pixhawk is a **sensor**, never armed |
| Wheels | **the Jackal's own controller** | from `/cmd_vel`, through the Jackal's `twist_mux` |

No A*, no Navfn, no rotate / back-up recovery anywhere. DAGA v2.2 topics and payloads are
unchanged, so MATLAB needs no change.

```
MATLAB DAGA ──/daga/initial/route, /daga/reroute/route──► jackal_nav (supervisor: rules only)
     ▲                                                        │ ~plan (part of the DAGA route)
     └──/daga/reroute/request (obstacle)──────────────────────┤
                                                              ▼
            move_base: DagaPathPlanner (no planning) + dwa_local_planner on the LiDAR costmap
                                                              │ /jackal_nav/cmd_vel_raw
                                                              ▼
                               collision_monitor (slows or stops, never steers)
                                                              │ /jackal_nav/cmd_vel_safe
                                                              ▼
              jackal_base_bridge (operator's ENABLE, limits, stale checks) ──► /cmd_vel
                                                              ▼
                        Jackal twist_mux (joystick has priority) ──► wheel controller

Pixhawk (EKF3, RTK GPS) ──MAVROS──► pose, odom, fix  (read only; SERVOx_FUNCTION 0, never armed)
```

## 2. Independent of the other packages

* Own repository since 2026-12-19: `DAGA-ROS-Jackal` (private, `github.com/imransky/DAGA-ROS-Jackal`),
  with this package at the repository root.
* Own copies of everything it needs: navigation nodes, `nav_core` plugin (own library
  `libdaga_jackal_path_planner.so`, own class `daga_jackal/DagaPathPlanner`), maps, Gazebo worlds,
  live map, mission recorder, SITL start script.
* Own names: node `/jackal_nav`, topics `/jackal_nav/...`, `/jackal_sim/...`, `/jackal_base_bridge/...`,
  logs in `~/.ros/daga_jackal`, results in this package's `results/`.
* It finds, imports and launches nothing from `daga_guided_follower`, `daga_simulation`,
  `daga_navigation` or the older Jackal packages (a unit test checks this). Those older packages
  were moved out of the workspace on 2026-12-18, to `~/jackal_old_2026-12-18`.
* Shared by nature, because there is one VM: Gazebo, ArduPilot SITL (`~/ardupilot`), the ArduPilot
  Gazebo plugin (`~/ardupilot_gazebo`), MAVROS, ports 5760 / 9002 / 9003 / 8080. So **never run a
  launch of this package together with a launch of the KITI packages.** The supervisor also
  refuses to drive when it sees `/guided_nav` or `/mavros_bridge` on the ROS master.

## 3. What differs from the Pixhawk rover (KITI)

| | Pixhawk rover | Jackal (this package) |
|---|---|---|
| Who turns the wheels | Pixhawk (ArduRover GUIDED) | the Jackal's own velocity controller |
| DWA command goes to | `/mavros/setpoint_raw/local` | `/cmd_vel` (Jackal `twist_mux`, lowest priority) |
| Pixhawk | drives, armed | **sensor only**: `SERVO1_FUNCTION 0`, `SERVO3_FUNCTION 0`, never armed |
| Operator's permission | arm + GUIDED | **enable** of `jackal_base_bridge` (joystick button / service) |
| End of mission | HOLD | zero speed, enable goes off |
| Body rectangle (collision monitor) | 0.640 x 0.558 m | **0.508 x 0.430 m** |
| Costmap circle (DWA) | 0.55 m | **0.55 m, the same on purpose** (see `config/nav/costmap_footprint.yaml`) |
| Everything else | | the same code and the same values |

## 4. Files

```
launch/jackal_nav_sim.launch     simulation: Gazebo + Jackal + SITL (sensor only) + MAVROS + stack
launch/jackal_nav.launch         real Jackal
launch/jackal_nav_fake.launch    headless kinematic test (no Gazebo, no SITL)
launch/include/                  the stack, Gazebo + Jackal, SITL + MAVROS
scripts/jackal_nav_supervisor.py DAGA protocol, waypoint progress, goal, when to ask DAGA (no planning)
scripts/jackal_base_bridge.py    enable + checked command -> /cmd_vel; TF from the Pixhawk pose
scripts/collision_monitor.py     safety filter on the raw LiDAR
src/daga_path_planner.cpp        the nav_core plugin that plans nothing
src/daga_jackal/base_gate.py     the enable rules and command limits (plain Python, unit-tested)
src/daga_jackal/tf_lite.py       this package's own small TF (send one transform, read the latest): no tf2_ros,
                                 so the same Python 3 nodes run on Noetic and on Melodic
scripts/check_env.py             tool: is this computer ready? (imports, packages, plugin; starts nothing)
urdf/jackal_daga.urdf.xacro      simulated Jackal + LiDAR + "Pixhawk" (ArduPilot plugin, no control channel)
urdf/jackal_simple.urdf.xacro    built-in plain Jackal (no other package needed)
config/nav/                      costmaps, DWA, supervisor, collision monitor, bridge
config/sim/                      Jackal wheel controller, twist_mux, SITL parameters
maps/, worlds/                   DAGA maps 1-3 and their Gazebo worlds
test/                            unit tests, offline glue check, plugin load check
test/melodic/                    Docker recipe + scripts: build and test the package in a real ROS Melodic system
                                 (test_in_container.sh starts nothing; launch_in_container.sh starts the headless launch)
```

## 5. Build

Get the package into the workspace's `src` as `daga_jackal` (the repository is private, so the
computer needs a GitHub login or a deploy key of its own):

```
cd ~/catkin_ws/src && git clone git@github.com:imransky/DAGA-ROS-Jackal.git daga_jackal
```

Then build:

```
cd ~/catkin_ws && catkin_make --pkg daga_jackal && source devel/setup.bash
```

Optional, for the real Jackal look in Gazebo and RViz (needs sudo, about 10 packages):

```
sudo apt install ros-noetic-jackal-description
```

Without it the simulation uses the built-in plain Jackal (`jackal_model:=simple`): same sizes,
masses, wheels and joints, drawn with boxes. `jackal_model:=auto` (default) picks Clearpath's
model when it can be built and says which one it took.
After that install ROS finds Clearpath's `jackal_description` under `/opt/ros/noetic`; the
workspace holds no copy of it. Installed on the VM on 2026-12-19: `auto` now takes Clearpath's
model. That model also loads Clearpath's two Gazebo sensor plugins (hector GPS on `/navsat/fix`,
with Clearpath's default reference 49.9 N 8.9 E, and hector IMU on `/imu/data`). Nothing in this
package reads them: the position still comes only from the Pixhawk (SITL) through MAVROS.

### 5.1 ROS Melodic (Ubuntu 18.04): the real Jackal's computer

The Jackal here still runs ROS Melodic (the user's word, 2026-12-19). The same package, the same
launch files and the same commands are used there; nothing is switched by hand.

What is different on Melodic, and how the package deals with it:

| On Melodic | In this package |
|---|---|
| ROS itself is Python 2.7 | The nodes are Python 3 on both releases (`#!/usr/bin/env python3`; Ubuntu 18.04 has Python 3.6). `rospy`, `actionlib`, `dynamic_reconfigure` and the message classes are plain Python and import under Python 3 once the few modules below are installed. |
| `tf2_ros` for Python is compiled for Python 2 only | The nodes do not use it. `src/daga_jackal/tf_lite.py` does the two TF jobs (send one transform, read the latest one) with plain messages on `/tf` and `/tf_static`. The same code runs on Noetic, so the simulation tests the code the robot runs. move_base, RViz and the Jackal's own software keep the normal tf2. |
| Python 3.6, numpy 1.13 | Nothing newer is used (`ThreadingHTTPServer` of the live map is spelled out). Unit tests keep it that way. |
| move_base, DWA, costmap 1.16.7 instead of 1.17 | Same parameter names and defaults (compared one by one against the Melodic source); every key in `config/nav/` exists there. The `nav_core` plugin interface is identical. |

On the Jackal's computer (needs internet and sudo, once):

```
sudo apt update
sudo apt install python3-rospkg-modules python3-catkin-pkg-modules python3-yaml python3-numpy python3-netifaces \
     python3-pil python3-matplotlib \
     ros-melodic-move-base ros-melodic-dwa-local-planner ros-melodic-clear-costmap-recovery \
     ros-melodic-mavros ros-melodic-mavros-extras ros-melodic-geographic-msgs ros-melodic-twist-mux
sudo /opt/ros/melodic/lib/mavros/install_geographiclib_datasets.sh
```

`python3-pil` and `python3-matplotlib` are optional: without the first the live map shows no DAGA
walls, without the second the mission record has no picture (the `.csv` files are still written).

If `sudo apt update` complains about the ROS key (`EXPKEYSIG` or `NO_PUBKEY F42ED6FBAB17C654`), fetch
the current one and run the update again:

```
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
```

Seen on 2026-12-19: `packages.ros.org/ros/ubuntu bionic` (the server a normally installed robot
points at) still delivers every Melodic package of the list above, with that key.
`snapshots.ros.org/melodic/final` (what the `ros:melodic` Docker images point at) answered 403 for
part of them.

**Never `sudo apt install python3-rospkg` or `python3-catkin-pkg` on Melodic**: those two conflict with
the Python 2 packages and apt would remove ROS Melodic itself. The `-modules` packages above are the
right ones. If apt ever lists `ros-melodic-*` packages under "The following packages will be
REMOVED", answer no.

Then build in a catkin workspace on the robot and let the package check the computer:

```
cd ~/catkin_ws && catkin_make && source devel/setup.bash
rosrun daga_jackal check_env.py        # starts nothing; lists what is missing and the apt line for it
```

The Gazebo simulation (`jackal_nav_sim.launch`) is meant for the Noetic VM and has not been tried
on Melodic. What has and has not been checked for Melodic is in section 9.

## 6. Simulation

```
roslaunch daga_jackal jackal_nav_sim.launch                 # map 1, then start MATLAB as usual
roslaunch daga_jackal jackal_nav_sim.launch map_id:=2 rviz:=true
roslaunch daga_jackal jackal_nav_sim.launch enable_mode:=latch
roslaunch daga_jackal jackal_nav_sim.launch route_csv:=<mission folder>/planned_path_initial.csv
```

Before a launch: `pgrep -x gzserver; pgrep -x ardurover; pgrep -x roslaunch` must print nothing.

* Gazebo world = the DAGA map (same worlds as the rover simulation); the Jackal starts at the map's
  home cell (`start_row` / `start_col` for another cell).
* ArduRover SITL is the Pixhawk. The ArduPilot Gazebo plugin on the Jackal has **no control
  channel**: it reports the Jackal's motion to SITL and moves nothing. SITL has no motor output
  (`config/sim/jackal_sitl.params`) and is never armed.
* The wheels: `gazebo_ros_control` + `diff_drive_controller` with the Jackal's own values, fed as on
  the robot: `/cmd_vel` → `twist_mux` → wheel controller.
* `enable_mode:=auto` (default in the simulation only): the robot drives as soon as a route is
  accepted. `enable_mode:=latch` behaves like the real robot:
  `rosservice call /jackal_base_bridge/set_enable "data: true"`.
* Live map `http://<VM IP>:8080`, mission records in `results/sim/missions/`.
* Gazebo runs without ROS sim time, as in the rover simulation. Two side effects are handled by
  `scripts/sim_jackal_glue.py` (wheel command timeout, wheel joint stamps); see its header.

## 7. The operator's enable

`jackal_base_bridge` sends a command to the Jackal **only while the enable is on**.

| `enable_mode` | On | Off |
|---|---|---|
| `latch` (default) | joystick `joy_enable_button`, or `rosservice call /jackal_base_bridge/set_enable "data: true"`, or topic `/jackal_base_bridge/enable_cmd` | `joy_stop_button`, service / topic with false, `/e_stop` true, the operator driving by hand, **end of the mission** |
| `hold` | only while `joy_enable_button` is held (dead-man) | button released, joystick not heard for 0.5 s |
| `auto` | always | simulation only; refused on a robot |

While the enable is off the supervisor holds no `move_base` goal and its timers stand still, so
driving by hand in the middle of a mission does not cause a reroute request. Enable again and the
mission continues from where the robot stands.

State: `/jackal_base_bridge/state` (`ENABLED` / `DISABLED <reason>`), also on the live map.

## 8. Real robot (NOT RUN YET)

`roslaunch daga_jackal jackal_nav.launch` on the Jackal's own computer (ROS Melodic, section 5.1), or
on another ROS 1 computer (Melodic or Noetic) that shares the ROS master with the Jackal. To settle
before the first run:

1. **ROS version of the Jackal.** ROS 1 Melodic (the user's word, 2026-12-19). This package runs on
   Melodic and on Noetic; run `rosrun daga_jackal check_env.py` on the robot first (section 5.1).
2. **Pixhawk as a sensor.** Fixed rigidly on the Jackal, arrow forward, GPS antenna with clear sky,
   compass away from the motors. Parameters: `SERVO1_FUNCTION 0`, `SERVO3_FUNCTION 0`. Never arm
   it. Compass calibration on the robot. The stack starts MAVROS itself
   (`fcu_url:=/dev/ttyACM0:921600`) and asks for 10 Hz position data.
3. **Where the Pixhawk sits.** The EKF reports the position of the Pixhawk (IMU) itself. The
   footprint is drawn about the middle of the robot (`base_link`). Mount the Pixhawk near the
   middle, or tell me the offset: it is not corrected in the code yet.
4. **TF.** Default `tf_mode:=map_to_odom`: the Jackal's own EKF keeps publishing `odom → base_link`
   and this stack adds `map → odom` from the Pixhawk pose. Nothing on the Jackal is changed.
   (`tf_mode:=odom_to_base` only with the Jackal's EKF off, `ENABLE_EKF=false`.)
5. **LiDAR.** A 2-D scan on `/scan` (`scan_topic`), frame `lidar_frame`, mount `lidar_x / y / z / yaw`.
   The defaults are assumptions. Check the direction with a box 1 m in front, enable off.
6. **Joystick buttons.** `joy_enable_button`, `joy_stop_button`: not the buttons the Jackal's own
   teleop uses (PS4: 4 and 5). Until they are set, enable by service.
7. **First tests, in this order:** robot on blocks (wheels free) → enable / stop / joystick priority /
   e-stop → open ground without obstacles, short route → one obstacle.

The e-stop button on the robot cuts the motors whatever ROS does. The joystick always has
priority over this stack.

## 9. What has been checked (2026-12-18 and 19), and what has not

Checked, without starting any launch:

* `python3 test/test_nav.py`: 101 unit tests pass (supervisor rules, collision monitor with the
  Jackal body, costmap rules, enable gate, command limits, `map_to_odom`, independence, launch wiring,
  `tf_lite` including 1620 lookups compared with the real tf2, and the rules for the two ROS releases).
* `python3 test/offline_glue_check.py`: 6 of 6 cases pass (free, side, wall, goalbox, teleop, realtf).
  The three Python nodes run in one process against a fake ROS; it checks the wiring only. `realtf`
  is the real robot's TF mode (`map_to_odom`): with a stand-in for the Jackal's EKF that drifts
  4.3 m, `map → base_link` through TF stays on the Pixhawk pose (error below 1e-14 m).
* `catkin_make --pkg daga_jackal` builds; pluginlib loads `daga_jackal/DagaPathPlanner` next to the
  rover's plugin.
* The built-in Jackal model converts to SDF (`gz sdf -p`): four driven wheels, LiDAR, IMU sensor,
  ArduPilot plugin with no control channel.
* `roslaunch --nodes` and `--dump-params` on the three launch files (parse only).

**Not checked:** nothing has been run in Gazebo, with SITL, with MATLAB or on a robot. In
particular still to be seen in the first simulation run: that SITL's EKF follows the Jackal with
the plugin as a sensor only; how the skid-steer Jackal turns in Gazebo under DWA; the controller
start-up. Clearpath's own model (`jackal_model:=stock`, what `auto` takes since
`jackal_description` was installed on 2026-12-19) converts from xacro without error (14 links, the
same wheel joints, 18.6 kg) but has not been seen in Gazebo either.

**For ROS Melodic, checked on 2026-12-19 in a real Melodic system** (Docker image `ros:melodic-ros-base`
plus exactly the apt list of section 5.1: Ubuntu 18.04.6, Python 3.6.9 beside Python 2.7.17, numpy
1.13.3, GCC 7.5, catkin 0.7.29, rospy 1.14.13, move_base / DWA / costmap 1.16.7, MAVROS 1.16.0). The
recipe is `test/melodic/Dockerfile`, the checks are `test/melodic/test_in_container.sh`; the container
has no network and works on a copy of the package:

* `catkin_make` builds the package, and Melodic's pluginlib loads `daga_jackal/DagaPathPlanner`.
* `check_env.py` says "ready": `rospy`, `actionlib`, `dynamic_reconfigure`, the message packages and
  `daga_jackal` itself import under Python 3.6. `tf2_ros` does not (as expected: that is why
  `tf_lite.py` exists).
* The 101 unit tests pass there (2 are skipped on purpose: the comparison with tf2 and the syntax
  check that only a newer Python can do).
* The offline check passes 6 of 6 cases there, i.e. the three Python nodes work with Melodic's own
  message classes under Python 3.6.
* Every script of the real-robot stack imports; Melodic's `roslaunch` parses `jackal_nav.launch`
  (10 nodes, 406 parameters) and `jackal_nav_fake.launch` (8 nodes).

Checked by reading the Melodic sources as well: the dynamic parameters of DWA, costmap, inflation and
move_base 1.16.7 have the same names and defaults as Noetic's and every key of `config/nav/` exists
there; `nav_core`'s planner interface is identical; Melodic's catkin leaves a `python3` first line
alone; the rosdep names in `package.xml` exist.

**Started on Melodic on 2026-12-19, the first time anything of this package ran there:** the headless
`jackal_nav_fake.launch` in that container (network off), started by
`test/melodic/launch_in_container.sh`. The ROS master and all nodes came up and stayed up: Melodic's
own `move_base` 1.16.7 with `daga_jackal/DagaPathPlanner` and `dwa_local_planner/DWAPlannerROS`, and
this package's nodes under Python 3.6. The route was a recorded DAGA route of map 1 (KITI mission
`20261217_132248`, 5 waypoints, 54.2 m), sent by `sim_replay_route.py` the way MATLAB sends it:

| Run | Result | Time | Distance to the goal | Smallest body clearance | Reroutes |
|---|---|---|---|---|---|
| free (`obstacle_ahead_m:=0`) | `GOAL_REACHED` | 108.0 s | 0.35 m | 0.39 m (a wall corner of the map) | 0 |
| a 0.6 x 0.6 m box on the route line, 3 m ahead after 2 m of driving | `GOAL_REACHED` | 110.6 s | 0.33 m | 0.35 m (the box) | 0 |

In both runs `/cmd_vel` came at 20 Hz, no node died, there was no ERROR line while driving, move_base
never reported a missed control loop, and it aborted nothing. In the second run the supervisor changed
the DWA weights through `dynamic_reconfigure` when the box appeared (path 24 / goal 32) and back ten
seconds later (30 / 28); DWA went round the box, so no reroute was needed. Seen in the logs: "DWA
planner failed to produce path" for single control cycles (once at waypoint 2 in the free run, five
times in the run with the box; the next cycle had a path each time), and, only after Ctrl-C at the
end, rospy 1.14's own `tcpros_base.py` writes `AttributeError: 'NoneType' object has no attribute
'close'` into the node log files (its shutdown, after the mission).

What these two runs are not: the robot is the kinematic stand-in of `sim_fake_jackal.py` (no Gazebo,
no SITL, no wheel slip, a perfect position), the route is a replay (MATLAB was not there, so a reroute
could not have been answered), and the same launch has not been run on Noetic, so there is no Noetic
figure to compare these with.

**Not checked for Melodic:** a reroute (it needs MATLAB) and the real-robot launch `jackal_nav.launch`
(it needs the Jackal, MAVROS and the Pixhawk). The container is not the Jackal: Clearpath's own
packages, the robot's apt sources and its network are not in it. The simulation
(`jackal_nav_sim.launch`) is not installed in the image and stays a Noetic matter.

## 10. Useful topics

```
/jackal_nav/goal_status   WAITING_ROUTE | EN_ROUTE | REROUTING | GOAL_REACHED | GOAL_BLOCKED | FAILED
/jackal_nav/status        JSON: state, waypoint, enabled, fcu_connected, blocked, ages ...
/jackal_nav/events        one line per event
/jackal_base_bridge/state ENABLED | DISABLED <reason>
/jackal_base_bridge/cmd   what was sent to the Jackal (TwistStamped)
/collision_monitor/state  FREE | SLOW | APPROACH | STOP | ESCAPE | STALE | IDLE
```
