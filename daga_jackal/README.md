# daga_jackal

DAGA navigation for a **Clearpath Jackal**, in simulation and on the real robot, as **one
independent ROS 1 (Noetic) package**. Version 0.1.0, written 2026-12-18.

**সংক্ষেপে (বাংলা):** এই প্যাকেজটা Jackal রোবটের জন্য আলাদা করে বানানো। KITI-র প্যাকেজগুলোর
(`daga_guided_follower`, `daga_simulation`) কোনো ফাইল এটা ব্যবহার করে না, ওগুলোর কোনো ফাইল বদলায়ওনি।
নিয়ম একই: DAGA (MATLAB) একমাত্র global planner, DWA একমাত্র local planner। অবস্থান আসে Pixhawk
থেকে (শুধু সেন্সর হিসেবে, মোটর চালায় না, arm হয় না), আর DWA-র গতি সরাসরি Jackal-এর নিজের
controller-এ যায় (`/cmd_vel`)। **এখনো কোনো launch চালানো হয়নি**: নিচের "What has been checked" দেখুন।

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
urdf/jackal_daga.urdf.xacro      simulated Jackal + LiDAR + "Pixhawk" (ArduPilot plugin, no control channel)
urdf/jackal_simple.urdf.xacro    built-in plain Jackal (no other package needed)
config/nav/                      costmaps, DWA, supervisor, collision monitor, bridge
config/sim/                      Jackal wheel controller, twist_mux, SITL parameters
maps/, worlds/                   DAGA maps 1-3 and their Gazebo worlds
test/                            unit tests, offline glue check, plugin load check
```

## 5. Build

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
workspace holds no copy of it.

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

`roslaunch daga_jackal jackal_nav.launch` on a ROS 1 Noetic computer that shares the ROS master
with the Jackal. To settle before the first run:

1. **ROS version of the Jackal.** This package is ROS 1 Noetic. A Jackal delivered with ROS 2
   needs a bridge for `/cmd_vel` and the joystick topics, or its ROS 1 image.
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

## 9. What has been checked (2026-12-18), and what has not

Checked, without starting any launch:

* `python3 test/test_nav.py`: 84 unit tests pass (supervisor rules, collision monitor with the
  Jackal body, costmap rules, enable gate, command limits, `map_to_odom`, independence, launch wiring).
* `python3 test/offline_glue_check.py`: 5 of 5 cases pass (free, side, wall, goalbox, teleop). The
  three Python nodes run in one process against a fake ROS; it checks the wiring only.
* `catkin_make --pkg daga_jackal` builds; pluginlib loads `daga_jackal/DagaPathPlanner` next to the
  rover's plugin.
* The built-in Jackal model converts to SDF (`gz sdf -p`): four driven wheels, LiDAR, IMU sensor,
  ArduPilot plugin with no control channel.
* `roslaunch --nodes` and `--dump-params` on the three launch files (parse only).

**Not checked:** nothing has been run in Gazebo, with SITL, with MATLAB or on a robot. In
particular still to be seen in the first simulation run: that SITL's EKF follows the Jackal with
the plugin as a sensor only; how the skid-steer Jackal turns in Gazebo under DWA; the controller
start-up. Clearpath's own model (`jackal_model:=stock`) could not be built here because
`sick_tim` is not installed.

## 10. Useful topics

```
/jackal_nav/goal_status   WAITING_ROUTE | EN_ROUTE | REROUTING | GOAL_REACHED | GOAL_BLOCKED | FAILED
/jackal_nav/status        JSON: state, waypoint, enabled, fcu_connected, blocked, ages ...
/jackal_nav/events        one line per event
/jackal_base_bridge/state ENABLED | DISABLED <reason>
/jackal_base_bridge/cmd   what was sent to the Jackal (TwistStamped)
/collision_monitor/state  FREE | SLOW | APPROACH | STOP | ESCAPE | STALE | IDLE
```
