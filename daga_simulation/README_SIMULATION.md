# DAGA v2.2: ROS / Gazebo / ArduRover SITL simulation

This package simulates the hardware-validation architecture of DAGA v2.2:

```text
MATLAB DAGA (Windows)  --/daga/initial/route-->  daga_mission_manager.py (unchanged v2.2 logic)
                                                   | MAVROS mission clear/push/set_current, set_mode
                                                   v
                                     MAVROS <-> ArduRover 4.4.0 SITL   (stands in for the Pixhawk 4)
                                                   | legacy ArduPilot Gazebo plugin (lockstep, UDP 9002/9003)
                                                   v
                                     Gazebo 11 kiti_rover_sim          (stands in for KITI)
                                       front LiDAR -> /scan
Gazebo LiDAR /scan + SITL GPS/speed/heading -> stuck detection (1.5 m, ±35°, <0.05 m/s for 5 s, 10 s cooldown)
  -> /daga/reroute/request (8 values) -> MATLAB DAGA reroute -> /daga/reroute/route
  -> MAVROS mission replacement -> AUTO resumes
```

DAGA is the only global planner. ArduRover runs the uploaded GPS waypoint
mission and the low-level control. All ArduPilot avoidance and path planning
is off (`OA_TYPE 0`, `AVOID_ENABLE 0`, `FENCE_ENABLE 0`; see `config/rover_sitl.params`).
No move_base, Navfn, SLAM or BendyRuler is used.

## Run with real MATLAB (one command)  <- start here

Everything on the VM is already set up (ArduRover 4.4.0 SITL, Gazebo plugin,
MAVROS geoid data, catkin workspace). Every new terminal loads the environment
from `~/.bashrc` (block `# >>> DAGA sim >>>`) and prints a line such as
`[DAGA sim] ROS_MASTER_URI=http://192.168.0.170:11311 (MATLAB: jetsonIp='192.168.0.170')`.

1. **Ubuntu VM:** open a terminal and run

   ```bash
   roslaunch daga_simulation daga_matlab.launch          # Map 1 (map_id:=2 / 3 for the others)
   ```

   Wait until Gazebo shows the rover and the terminal prints
   `DAGA mission manager READY.` (`/daga/initial/status` = `JETSON_INITIAL_MISSION_READY`).

2. **MATLAB (Windows):** in `daga_runtime_settings.m`: `rt.mapId = 1`,
   `rt.simulationMode = false`, `rt.manualTestObstacle = false`,
   `rt.jetsonIp = '<IP printed by the terminal>'`, `rt.laptopIp = '<Windows IPv4>'`.
   Then in the handoff folder:

   ```matlab
   addpath(genpath(pwd))
   DAGA_initial_mission_ros        % click START and GOAL anywhere (START on a free cell)
   ```

   The VM uploads the route to ArduRover SITL (`INITIAL_UPLOADED_1_N_x`), moves the
   Gazebo rover to the route's first waypoint (your START) facing the second
   waypoint, waits until MAVROS reports that position, and then waits for the
   reroute server; the terminal prints `waiting for MATLAB reroute server ...`.

3. **MATLAB:** start the reroute server

   ```matlab
   daga_ros_reroute_server_integrated
   ```

   As soon as it subscribes to `/daga/reroute/request` the VM arms the rover,
   switches to AUTO and places a red blocking box 3 m ahead on the active leg.

4. **Watch:** LiDAR detects the box -> rover stops -> after 5 s the 8-value request
   goes to MATLAB -> DAGA replans to the SAME goal -> new mission uploaded ->
   AUTO resumes -> rover reaches the goal. The report is written to
   `daga_simulation/results/validation_runs/run_<time>/report.md` (+ events.csv, trajectory.csv/png,
   bag in `~/.ros/daga_sim/bags`). Gazebo stays open; stop with **Ctrl+C**.

Notes
* `daga_matlab.launch` uses `obstacle_center_offset_m:=1.0` (simulation opt-in).
  With the original v2.2 value 0.0 the rover and the obstacle fall into the same
  1 m DAGA cell on Map 1 and DAGA answers `FAILED_1` ("Stage 1 did not find a
  route"). Reproduce with `obstacle_center_offset_m:=0.0`.
* A second reroute can happen if the rover touches a wall corner on a DAGA
  route that passes one cell from a wall (seen once on Map 1); the event-triggered
  rerouting handles it, but report test T5 ("exactly one request") then shows FAIL.
* The arm/AUTO step and the obstacle are simulation helpers only
  (`sim_auto_starter.py`, `spawn_blocking_obstacle.py`, `wait_for_reroute_subscriber`).
  DAGA and `daga_mission_manager.py` are unchanged.
* START and GOAL are interactive: the rover is spawned at the map's reference
  cell and teleported to whatever START you click (`follow_route_start:=true`,
  simulation helper only). The obstacle is placed on the active leg relative to
  where the rover actually is when AUTO starts.
* Without MATLAB (Ubuntu-only test): `roslaunch daga_simulation daga_matlab.launch mock_matlab:=true`
  (the mock bridge is NOT DAGA). Other start/goal for the mock:
  `mock_start_row:=30 mock_start_col:=14 mock_goal_row:=2 mock_goal_col:=31`.


### Local obstacle avoidance on the Jetson/computer (DWA) + DAGA reroute fallback

`scripts/local_avoidance.py` is the local layer. ArduPilot avoidance stays OFF
(`OA_TYPE 0`, `AVOID_ENABLE 0`, read back in every test run). Pixhawk/SITL only
executes the commands.

- **AUTO:** ArduRover follows the DAGA mission.
- **GUIDED:** when the corridor (±0.45 m) to the current mission item is blocked within 2.5 m,
  the node switches to GUIDED. It sends body-frame speed + yaw-rate on
  `/mavros/setpoint_raw/local` (gap-selection sub-goal + DWA, robot radius 0.43 m).
- **Back to AUTO:** when the corridor is clear again, it sends `set_current` + AUTO.
- **Recovery:** if there is no forward trajectory, it backs up if the LiDAR shows free
  space behind (max 2 times).
- **Give up:** this happens on no forward trajectory, no progress for 12 s, or 30 s in GUIDED.
  The node then turns toward the nearest obstacle and sets HOLD. The unchanged v2.2 stuck rule
  then sends the normal DAGA reroute request.

```bash
roslaunch daga_simulation daga_matlab_avoid.launch                 # real MATLAB, obstacle 3 m ahead
roslaunch daga_simulation daga_matlab_avoid.launch obstacle_shape:=slalom \
    "obstacle_params:={slalom_gap_m: 2.0, slalom_offset_m: 0.4}"     # GUI demo: tight slalom
# then MATLAB: DAGA_initial_mission_ros -> daga_ros_reroute_server_integrated
```

| Argument | Values |
|---|---|
| `obstacle_shape` | `box`, `cylinder`, `slalom`, `gap_pair`, `passage`, `crossing`, `u_trap` |
| `obstacle_params` | spawner YAML |
| `avoid_params` | local_avoidance YAML |
| mock (no MATLAB) | add `mock_matlab:=true` |

Test suite (headless, mock MATLAB):

```bash
~/daga_sim_setup/run_avoid_suite.sh [IDs]
```

Results are in `~/daga_sim_setup/avoid_suite_20261211_v2b/results.md`.

Known limits:
- A 0.93 m passage beside a wall is not entered (S09). The robot needs 0.86 m plus a turn-in.
- Obstacles DAGA cannot model with its 1 m radius (wide barriers, deep U, passage) loop through
  reroutes. The mission manager has no reroute limit.

### Obstacle ON a waypoint: skip it / GOAL_BLOCKED (`skip_blocked_waypoints`)

ArduRover follows waypoints, so an obstacle standing exactly on a mission item makes that
item unreachable: the old behaviour drives at it until GIVE UP -> HOLD -> stuck rule -> DAGA
reroute. With `skip_blocked_waypoints:=true` (default in `daga_matlab_avoid.launch`, false in
the other launches) `local_avoidance.py` checks the current item while it is <= 5 m ahead:
if >= 3 LiDAR returns lie within 0.6 m of it for 0.5 s, the LiDAR beam towards it stops short of it
(the obstacle is on / in front of it, not just beside it) and it is >= 1.5 m ahead,
- an **intermediate** item is skipped: `WP n BLOCKED -> SKIPPED`, `mission/set_current(n+1)`;
  the rover keeps moving (DWA drives around the obstacle toward n+1 if needed). No stop, no reroute.
- the **final goal**: `GOAL_BLOCKED`: approach slowly, stop when the nearest return in the front
  +-35 deg is <= 1.8 m, HOLD. `goal_monitor` publishes `GOAL_BLOCKED mission_id=.. dist=..`
  (live map orange banner, mission recorder closes the mission). No reroute: 1.8 m is outside
  the unchanged mission-manager stuck rule (front < 1.5 m + stopped 5 s -> reroute).
- anything else that blocks keeps the 12 s no-progress / 30 s GIVE UP -> HOLD -> DAGA reroute fallback.
Params: `~wp_block_radius_m` 0.6, `~wp_block_persist_s` 0.5, `~wp_block_check_range_m` 5,
`~wp_block_min_points` 3, `~goal_stop_clear_m` 1.8, `~goal_approach_v` 0.25.
Test spawn: `spawn_obstacle:=true obstacle_at_waypoint:=<k|goal>` (k = FCU mission item, 1 = first after home).

Sim result 2026-12-13 (mock_matlab, map 1, 0.6 m box, `results/tests/blocked_waypoint_20261213/`):

| run | result | time s | lost vs no obstacle | reroutes | min body clearance | goal dist |
|---|---|---|---|---|---|---|
| S0 no obstacle | GOAL_REACHED | 142.8 | - | 0 | - | 0.23 m |
| A box on item 4, skip=false | not reached in 12 min | - | - | 22 | 0.23 m | - |
| A box on item 4, skip=true | GOAL_REACHED | 160.6 | 17.8 s | 0 | 0.23 m | 0.09 m |
| B box on goal, skip=false | stuck REROUTING (12 min) | - | - | 1 | 0.10 m | - |
| B box on goal, skip=true | GOAL_BLOCKED, HOLD | 129.1 | - | 0 | 1.54 m | 2.51 m |

A skip=false loops: the rover circles the box, GIVE UP -> HOLD -> the stuck-rule reroute names the
obstacle in front of the rover (not the box), so each new route goes through the box again.
A skip=true also skipped item 5 (1.4 m from the box centre, 1.1 m from its edge, behind it): with the
sim GPS/heading error the box counted as on item 5 too; harmless here, tune `~wp_block_radius_m` if needed.

### Live satellite map + Mission Planner (watch only)

- **Live map (built in):** `daga_matlab.launch` and `daga_matlab_avoid.launch` start `scripts/live_map.py`
  (`live_map:=false` turns it off). Open **http://192.168.0.170:8080** in Firefox on the VM or in a browser
  on Windows. The page shows Esri satellite or OSM, the rover position/heading/trail, its ground speed (m/s and km/h), the DAGA initial route,
  each reroute, obstacle estimates with the DAGA radius, the mission now in the Pixhawk, the DAGA map cells,
  status strings and front_min. It is read-only: it only subscribes to topics.
- **Mission Planner (Windows):** connect **TCP**, host `192.168.0.170`, port `5762` (SITL SERIAL1).
  Use it only to watch. Do not upload or read missions or change modes while DAGA runs: a GCS mission
  read collides with MAVROS mission clear/push. Mission Planner does not run natively in the Ubuntu VM.

### Goal-only missions (START = rover GPS), several missions in one launch

The operator clicks **only the GOAL** in MATLAB (`DAGA_initial_mission_ros` with `rt.startFromRoverGps = true`,
`rt.goalToleranceM = 1.0`). START is the rover's current GPS position, converted to the DAGA grid and snapped
to a free cell.

- If the goal is within 1 m of the rover (or in the same cell), MATLAB sends no route. It publishes
  `/daga/initial/goal_check` = `ALREADY_AT_GOAL_<id>_DIST_<d>`, and `goal_monitor` reports `ALREADY_AT_GOAL`.
- Route and reroute payloads (v2.2) and the mission manager are unchanged.
- In simulation, `sim_auto_starter` now handles **every** new `INITIAL_UPLOADED_…`: it arms if needed and sets AUTO.
- `follow_route_start` is now `false` by default (no teleport). Use `follow_route_start:=true` only with the
  old click-START MATLAB script.
- MATLAB: `DAGA_initial_mission_ros` runs `rosshutdown`. **Restart `daga_ros_reroute_server_integrated` after
  every new goal** (the mock bridge keeps serving by itself).

Mock test with three goals:

```bash
roslaunch daga_simulation daga_matlab_avoid.launch mock_matlab:=true \
    "mock_goals:=[[2,31],[30,14],[30,14]]"
```

The third goal is the same as the second, so the expected result is `ALREADY_AT_GOAL`.
Add `obstacle_each_mission:=true` to spawn a new obstacle on every mission.

### Goal reached message

`scripts/goal_monitor.py` is on by default in `daga_matlab*.launch` (`goal_monitor:=false` turns it off).
It publishes a latched `/daga_sim/goal_status` (std_msgs/String): `WAITING_ROUTE`, `EN_ROUTE …`,
`REROUTING request=k`, and finally
`GOAL_REACHED mission_id=1 dist=0.15m time=183.4s reroutes=1 by=mission_complete`.

At that point it prints a `GOAL REACHED SUCCESSFULLY` banner in the terminal, and the live map shows a
green banner. The goal counts as reached when either of these is true:
- ArduRover reports "Mission Complete" near the DAGA goal.
- The rover is within 0.5 m of the goal and slower than 0.1 m/s for 2 s.

Nothing is sent to the vehicle: ArduRover keeps its standard end (HOLD, armed).
Check it with `rostopic echo /daga_sim/goal_status`.

### LiDAR: RPLIDAR A3 (approx.)

The KITI rover uses a Slamtec RPLIDAR A3, so the simulated sensor (`rplidar_a3` in
`models/kiti_rover_sim/model.sdf`) uses its datasheet values: 360°, 10 Hz,
1600 samples (0.225°, Enhanced mode), range 0.2–25 m, topic `/scan`, frame
`laser_link`. Datasheet accuracy is 1 % (≤3 m), 2 % (3–5 m), 2.5 % (5–25 m);
Gazebo ray noise is a constant Gaussian, so stddev 0.015 m (≈1 % at the 1.5 m
trigger distance) is used. Mount position x = 0.10 m, z = 0.33 m is kept from the
earlier model because the real mount has not been measured. Returns closer than
0.2 m are reported as invalid by the sensor and ignored by the mission manager
(`rng < range_min`).

## Versions (why these)

| Component | Version | Reason |
|---|---|---|
| Ubuntu / ROS | 20.04 / Noetic | your VM |
| Gazebo | Classic 11 (ROS Noetic default) | no Gazebo upgrade needed |
| ArduRover SITL | **Rover-4.4.0** tag (`9279df61`) | matches the KITI Pixhawk 4 firmware (ArduRover v4.4.0). The legacy Gazebo backend exists up to 4.7 and was removed in 4.8 ([ArduPilot docs](https://ardupilot.org/dev/docs/sitl-with-gazebo-legacy.html)) |
| Gazebo plugin | khancyr/ardupilot_gazebo `a28cab4` (legacy, Gazebo 8 to 11) | the plugin the legacy-Gazebo docs point to; frame `gazebo-rover` |
| MAVROS | 1.x (apt `ros-noetic-mavros`) | the same interfaces as the Jetson |

## Package layout

```text
daga_simulation/
├── launch/
│   ├── gazebo_rover.launch      world (map N) + rover spawned at a DAGA grid cell
│   ├── sitl_mavros.launch       ArduRover SITL + MAVROS (direct tcp:5760 link)
│   ├── mission_manager.launch   daga_navigation/daga_mission_manager.py with explicit v2.2 parameters
│   ├── daga_full_sim.launch     one-command Ubuntu side (Mode B, real MATLAB by default)
│   └── validation.launch        unattended plumbing test with the MOCK bridge
├── config/rover_sitl.params     differential drive (skid-steer outputs), 0.5 m/s, WP_RADIUS 0.5, avoidance off
├── config/simulation.yaml       reference values
├── models/kiti_rover_sim/       diff-drive rover, RPLIDAR A3 (approx.) on /scan, ArduPilot plugin
├── worlds/map{1,2,3}.world      GENERATED from map/mapN.png with the DAGA calibration
├── maps/                        map PNGs (+ optional MATLAB-exported mapN_grid.csv)
├── scripts/
│   ├── setup_vm.sh                  install / build everything (reproducible)
│   ├── start_sitl.sh                SITL wrapper (home = DAGA calibration reference)
│   ├── build_world_from_daga_map.py map PNG -> Gazebo world (merged collision boxes)
│   ├── spawn_rover.py               spawn the rover at a grid cell
│   ├── spawn_blocking_obstacle.py   physical obstacle ahead of the rover on the active leg
│   ├── mock_matlab_bridge.py        Ubuntu-only MATLAB stand-in (NOT DAGA)
│   ├── sim_auto_starter.py          SIM-ONLY opt-in arm + AUTO after INITIAL_UPLOADED
│   ├── validate_simulation.py       event timeline, trajectory, acceptance checks
│   ├── record_validation.py         rosbag of all evidence topics
│   ├── check_sitl_mavros.py         Stage-2 check
│   ├── check_lidar_forward.py       Test 4: scan angle 0 = forward, +90 = left
│   └── coordinate_check.py          grid <-> GPS <-> Gazebo sanity test
├── src/daga_simulation/daga_geo.py  Python port of the DAGA map/calibration helpers
├── src/daga_simulation/mock_planner.py  mock-only A* (NOT DAGA)
├── test/octave_reference.m          runs the ORIGINAL MATLAB helpers for comparison
└── docs/                            environment report, validation results, mission-manager patch
```

## Coordinate convention (no new convention invented)

The simulator follows the fixed DAGA calibration. Nothing in MATLAB was changed.

* DAGA (from `daga_grid_to_gps_fixed.m`): `baseE = (row - refRow)·rho`,
  `baseN = (col - refCol)·rho`, `[E;N] = scale · R(yaw) · [baseE; baseN]`,
  then WGS-84 local ENU about `cfg.refGps`.
* **Gazebo origin = `cfg.refGridRC` = ArduRover SITL home (`cfg.refGps`).**
* **Gazebo +X = North, +Y = West, +Z = Up.** This is the legacy ArduPilot
  plugin's `gazeboXYZToNED` (roll = π). So `x = N`, `y = −E`.
* Every map cell is placed with the same yaw and scale, so the walls are
  rotated about −92° to −94° and scaled 0.954 to 1.001 like the real calibration.
* **Gazebo metres ↔ lat/lon follow ArduPilot (since 2026-12-16).** ArduRover SITL
  turns the Gazebo position into lat/lon with ArduPilot's own conversion
  (`north = dlat · 111318.845 m/deg`, `east = dlon · 111318.845 · cos(mid latitude)`;
  `SIM_Aircraft.cpp` `update_position()`, `Location::offset()`). At this latitude
  that gives +0.51 % more metres north-south and −0.06 % east-west than the WGS-84
  radii used by the DAGA calibration. So `daga_geo.grid_to_gazebo()` now goes
  grid → (DAGA calibration, WGS-84) → lat/lon → (ArduPilot) → Gazebo, and every wall
  stands at the lat/lon DAGA has for it, as SITL reports lat/lon (checked offline on
  the three world files: box corners within 0.007 cell). Before, the WGS-84 metres
  were used directly as Gazebo metres, and a wall stood up to 0.25 m (Map 1, far from
  the reference cell) from DAGA's lat/lon for it. One cell in Gazebo is now
  1.0064 × 1.0008 m on Map 1, 0.9906 × 0.9850 m on Map 2 and 0.9592 × 0.9539 m on
  Map 3 (along rows × along columns). Nothing in DAGA, MATLAB or the lat/lon that
  goes to and from MATLAB changed. To go back, set `SIM_LATLON_MODEL = 'wgs84'` in
  `src/daga_simulation/daga_geo.py` and run
  `python3 scripts/build_world_from_daga_map.py --all --outdir worlds`; the files
  as they were are in `~/backups/sim_walls_ardupilot_2026-12-16_before/`.

| Map | yaw (deg) | scale | ref cell |
|---|---|---|---|
| 1 | −93.777 | 1.001373 | [49,14] |
| 2 | −92.296 | 0.985577 | [44,13] |
| 3 | −91.116 | 0.954382 | [42,23] |

Compass heading (MAVROS, clockwise from North) = −(Gazebo yaw) mod 360.

**Occupancy grid caveat.** `daga_load_binary_map.m` uses MATLAB
`imresize(...,'nearest')`. The Python port reproduces MATLAB's documented
index mapping. GNU Octave's `imresize` differs from it in 17 to 30 boundary
cells per map, so to be certain the world matches MATLAB exactly, export the
grid once in MATLAB:

```matlab
for m=1:3, dlmwrite(sprintf('map%d_grid.csv',m), daga_load_binary_map(daga_map_config(m))); end
```

Copy the CSVs into `daga_simulation/maps/` and regenerate the worlds:
`rosrun daga_simulation build_world_from_daga_map.py --all`.
`maps/mapN_grid.csv` is then used automatically everywhere.

## Install (VM, once)

```bash
# put daga_simulation/ and daga_navigation/ next to each other, then:
bash daga_simulation/scripts/setup_vm.sh
```

The script writes `docs/environment_report_vm.md`, installs MAVROS and the
Gazebo dev packages, builds ArduRover SITL `Rover-4.4.0` into `~/ardupilot`
(an existing checkout is left as it is), builds and installs the legacy
plugin, backs up your existing `~/catkin_ws/src/daga_navigation` to
`~/daga_backups/`, copies both packages into `~/catkin_ws/src` and builds.

## Network for MATLAB on the Windows host (Mode B)

* Use a VirtualBox **Bridged** adapter (or Host-only plus NAT), so that Windows
  can reach the VM and the VM can reach Windows. Check with `ping` both ways
  before debugging ROS.
* In **every** VM terminal that starts ROS nodes:

  ```bash
  export ROS_MASTER_URI=http://<VM_IP>:11311
  export ROS_IP=<VM_IP>          # MATLAB cannot resolve the VM hostname
  ```
* MATLAB `daga_runtime_settings.m`: `rt.jetsonIp = '<VM_IP>'`,
  `rt.laptopIp = '<Windows IP reachable from the VM>'`,
  `rt.simulationMode = false`, `rt.manualTestObstacle = false`.
* Allow MATLAB through the Windows firewall (ROS uses random TCP ports).

## A. One-command run (normal use, real MATLAB)

```bash
# VM, terminal 1
roslaunch daga_simulation daga_full_sim.launch map_id:=1 start_row:=49 start_col:=14
#   wait for: "DAGA mission manager READY."  and MAVROS "CON: Got HEARTBEAT"
#   and a GPS fix (rostopic echo -n1 /mavros/global_position/global)
```

```matlab
% Windows MATLAB
DAGA_initial_mission_ros          % click START and GOAL (any free cells; with daga_matlab.launch the rover follows START)
% expect: Jetson status: INITIAL_UPLOADED_1_N_<n>
daga_ros_reroute_server_integrated
```

```bash
# VM, terminal 2: start the mission (the operator's job on hardware)
rosservice call /mavros/cmd/arming "value: true"
rosservice call /mavros/set_mode "custom_mode: 'AUTO'"
# terminal 3: put the physical obstacle in front of the moving rover
rosrun daga_simulation spawn_blocking_obstacle.py _map_id:=1 _ahead_m:=3.0
```

The rover hits the obstacle and stalls. After 5 s the mission manager sends
the 8-value request, MATLAB replans to the same clicked goal, the mission is
replaced and AUTO resumes. Add `record:=true validate:=true spawn_obstacle:=true`
to the launch to log everything automatically.

> START must be the rover's spawn cell. The rover is spawned at
> `[start_row, start_col]`, and you click that same cell as START. Any free
> cell works, so pass different launch args to start elsewhere.

## B. Separate terminals (debugging), in dependency order

```bash
T1: roscore
T2: roslaunch daga_simulation gazebo_rover.launch map_id:=1 start_row:=49 start_col:=14
T3: rosrun daga_simulation start_sitl.sh --map 1 --wipe          # waits for Gazebo
T4: roslaunch mavros apm.launch fcu_url:=tcp://127.0.0.1:5760 respawn_mavros:=true
    rosrun daga_simulation check_sitl_mavros.py                    # Stage-2 check
T5: roslaunch daga_simulation mission_manager.launch               # wait for READY
T6: rosrun daga_simulation validate_simulation.py _map_id:=1  and/or  rosrun daga_simulation record_validation.py
Windows MATLAB: DAGA_initial_mission_ros -> daga_ros_reroute_server_integrated
```

### Where the results are: `daga_simulation/results/`

All results are written inside the project folder, `~/catkin_ws/src/daga_simulation/results/`
(launch arg `results_dir`): `missions/` (mission recorder), `validation_runs/run_<time>/`
(validator report), `avoid_suite/` (DWA suites), `tests/`. Rosbags and SITL logs stay in
`~/.ros/daga_sim/bags` and `~/.ros/daga_sim/sitl` (large; `results/.gitignore` ignores *.bag).
Older results from `~/.ros/daga_sim/run_*`, `~/.ros/daga_sim/missions` and
`~/daga_sim_setup/avoid_suite_*` were copied there (originals kept). See `results/README.md`.

### Mission recording: PLANNED path (MATLAB) vs EXECUTED path (rover GPS)

`scripts/mission_recorder.py` (launch arg `mission_recorder`, default **true** in
`daga_matlab.launch` / `daga_matlab_avoid.launch`; `missions_dir` default
`daga_simulation/results/missions`) writes one folder per mission. A mission starts with a new
`/daga/initial/route` or with `ALREADY_AT_GOAL` on `/daga/initial/goal_check`, and is closed on
GOAL_REACHED / ALREADY_AT_GOAL / the next mission. Folder `<YYYYmmdd_HHMMSS>_mission<id>`
(timestamp, so a repeated mission id never overwrites). Read-only: it only subscribes.

| file | content |
|---|---|
| `planned_path_initial.csv` | PLANNED: DAGA initial route from MATLAB (wp, lat, lon) |
| `planned_path_reroute_<k>.csv` | PLANNED: k-th reroute route from MATLAB |
| `planned_path_all.csv` | all planned paths in order, `source` column |
| `executed_path.csv` | EXECUTED: every rover GPS fix (`/mavros/global_position/global`, native rate, ~7 Hz in SITL): time, lat, lon, alt, fix status, h_acc, heading, ground speed, mode, armed, current wp, cross_track_m |
| `executed_path.gpx` | executed path as GPX track + planned paths as GPX routes |
| `uploaded_waypoints.csv` | waypoints really uploaded to the Pixhawk, with reached time and status reached / superseded (replaced by a reroute) / skipped / not_reached |
| `pixhawk_mission_<k>.csv` | raw FCU mission each time it changed |
| `reroute_requests.csv` | the 8-value reroute requests with time |
| `events.csv` | DAGA status topics, AVOID START/EXIT, mode/arm changes, FCU text, goal status |
| `mission.geojson` | layers `planned_initial`, `planned_reroute_<k>`, `executed_path`, `uploaded_waypoints`, `obstacle`, `start`, `goal` (geojson.io, QGIS, Google Earth import) |
| `summary.json` | start/goal GPS, planned vs executed length, cross-track deviation of the executed path from the planned path in effect (max / mean / p95), duration, drive time, reroutes, goal error |

Turn off with `mission_recorder:=false`.

### Executed waypoints: a minimal mission from the executed GPS path (to repeat a route)

`executed_path.csv` stays the full raw GPS record (every fix + quality: fix_type
3D/DGPS/RTK_FLOAT/RTK_FIXED, satellites, hdop/vdop, gps_h_acc_m/gps_v_acc_m, v_acc_m, heading,
speed, mode, current wp). From it every closed mission also gets **executed waypoints**:

| file | content |
|---|---|
| `executed_waypoints.csv` | wp, lat, lon, spacing_from_prev_m, heading_change_deg, reason (start / goal / corner / corner_in / corner_out / shape / straight) |
| `executed_waypoints.waypoints` | QGC WPL 110 (Mission Planner / QGroundControl): row 0 home = start, then NAV_WAYPOINT, frame 3, acceptance 0.5 m |
| `executed_waypoints.gpx` | waypoints + route |
| `executed_waypoints.png` | executed GPS track vs executed waypoints vs planned path |

Algorithm (`src/daga_simulation/path_simplify.py`): good fixes only (fix ok, h_acc <= 0.5 m
unless RTK, standing still removed) -> ENU -> 1 m moving average -> Douglas-Peucker 0.3 m ->
corners (> 20 deg) kept, sharp corners (> 45 deg) get one extra point 1.5 m before and after
-> short gaps (< 5 m) merged while the line stays within 0.5 m (= WP radius) of the track ->
no gap > 10 m. Start and goal always kept. Typical result on the 50 m test route:
~600-700 good fixes -> 9-13 waypoints, mean spacing 4.6-6 m, max deviation 0.22-0.38 m.

```bash
# (re)make them for one mission or a whole folder, other parameters
rosrun daga_simulation make_executed_waypoints.py results/missions [--min 5 --max 10 --tol 0.3 --merge-tol 0.5]
# send them back to the rover as a DAGA initial route (v2.2 payload on /daga/initial/route)
rosrun daga_simulation send_waypoint_mission.py results/missions/<time>_mission<id> --id 900 [--from-rover] [--reverse]
```
Recorder params: `~wp_min_spacing_m` 5, `~wp_max_spacing_m` 10, `~wp_tolerance_m` 0.3,
`~wp_merge_tolerance_m` 0.5.

### Field route recorder (real KITI): drive manually, record RTK GPS -> waypoint mission

`roslaunch daga_simulation field_route_recorder.launch route_name:=<name>` (needs MAVROS only;
read-only: never arms, changes mode or uploads). Drive in MANUAL; it records every receiver fix
(`raw_gps.csv`, with fix type / quality / satellites / accuracy) and on stop (`rosservice call
/field_recorder/stop` or Ctrl+C) writes `field_waypoints.csv/.waypoints/.gpx/.png` into
`results/field_routes/<time>_<name>/`: 5-10 m on straights, denser at corners, only RTK-fixed
fixes by default (`quality:=rtk_float|3d`), manual marks via `/field_recorder/mark` or an RC
switch. Full steps for the Jetson: **FIELD_RECORDER.md**. Simulate it in Gazebo with the
keyboard: `roslaunch daga_simulation field_recorder_sim.launch` + `rosrun daga_simulation keyboard_teleop_rc.py`
(sim params set `SYSID_MYGCS 1` so ArduPilot accepts RC override from MAVROS). Send it back as a mission:
`rosrun daga_simulation send_waypoint_mission.py <field_route_folder> --from-rover`.

### Live map shows only the current mission

When a new mission starts (new initial route or ALREADY_AT_GOAL) the live map clears the
planned path, reroutes, obstacle markers, the Pixhawk mission line and the executed trail.
Older missions are kept in the **previous missions** layer (bottom-right checkbox, off by
default). Legend: blue dashed = Planned path (MATLAB initial), orange = Planned reroutes
(MATLAB), lime = Executed path (rover GPS), white dotted = remaining mission in Pixhawk.

## Ubuntu-only plumbing test (no MATLAB): `validation.launch`

```bash
roslaunch daga_simulation validation.launch map_id:=1 start_row:=49 start_col:=14 goal_row:=2 goal_col:=31
```

This publishes a mock initial route in the exact v2.2 format, waits for the
upload acknowledgement, arms and switches to AUTO (sim only), spawns a box on
the active leg 3 m ahead, and lets the real mission manager detect the stall
and send the 8-value request. The mock answers in the exact v2.2 format,
then the mission is replaced and the rover drives to the goal. The launch
exits with a report in `daga_simulation/results/validation_runs/run_<time>/` (`report.md`,
`events.csv`, `trajectory.csv`, `trajectory.png`) and a bag in
`~/.ros/daga_sim/bags/`.

**The mock is not DAGA.** It uses A* with DAGA-style thinning only so that
the ROS, MAVROS, SITL and Gazebo plumbing can be tested. Never report its
routes as DAGA results. Disable it (`mock_matlab:=false`, the default of
`daga_full_sim.launch`) whenever MATLAB is connected.

## Mode A: manual regression (unchanged)

`rt.simulationMode = true; rt.manualTestObstacle = true;` then run `roscore`
only and follow `QUICK_RUN.txt`, pasting the 5-value command that MATLAB
prints. Nothing in this package changes that path.

## Mission-manager change (opt-in, default off)

`daga_navigation/scripts/daga_mission_manager.py` has one added parameter,
`~obstacle_center_offset_m` (default `0.0` = the original v2.2 behaviour).
The diff is in `docs/daga_mission_manager_v2_2_sim.patch`. Why: the LiDAR
returns the obstacle's near face. When the rover is pinned against the
obstacle, that point is about 0.2 m ahead and often rounds into the rover's
own grid cell. `daga_mark_dynamic_obstacle` then blocks all 4 neighbours of
the start, and DAGA's diagonal corner rule leaves no exit, so the reroute
fails (`FAILED_<id>`). This was observed in simulation. `validation.launch`
sets the offset to 1.0 m (= `obstacle_radius`). `daga_full_sim.launch`
keeps 0.0 unless you pass `obstacle_center_offset_m:=1.0`.

## Known limitations / observations

* Timers in `daga_mission_manager.py` use wall-clock time. If Gazebo runs
  slower than real time in VirtualBox (`gz stats` factor < 1), the 5 s stuck
  window covers less simulated time. Check the real-time factor.
* There is no reverse manoeuvre. After a reroute the rover turns in place
  next to the obstacle, as ArduRover does on hardware.
* Routes that hug walls make the LiDAR front sector (±35°) read below 1.5 m
  along the wall. A stop longer than 5 s there (for example a slow pivot)
  would also trigger a reroute, which is the designed behaviour of the trigger.
* Do not connect a GCS that edits or pulls missions on the MAVROS link while
  DAGA runs. With MAVProxy in the link, its mission pull collided with MAVROS
  `mission/clear` and gave `REROUTE_UPLOAD_FAILED`. MAVROS therefore talks to
  SITL directly (tcp:5760). An observer GCS can use tcp:5762.
* SITL/Gazebo results are not hardware validation. Mock-bridge results are
  not DAGA validation.

## Troubleshooting (lowest layer first)

1. Gazebo: `gz stats` (factor near 1.0), `rostopic hz /scan` (about 10 Hz),
   `rosrun daga_simulation check_lidar_forward.py`.
   For a slow GUI in VirtualBox use `gui:=false` and watch with `gzclient`
   only when needed, or `export LIBGL_ALWAYS_SOFTWARE=1` if gzclient crashes.
2. SITL: the `start_sitl.sh` output shows `--model gazebo-rover` and the
   home location. Start Gazebo first, because SITL waits for FDM packets on UDP 9002/9003.
3. MAVROS: `rosrun daga_simulation check_sitl_mavros.py`.
4. Mission manager: `DAGA mission manager READY.`, then `rostopic echo /daga/initial/status`.
5. MATLAB: `ROS_IP`/`ROS_MASTER_URI`, firewall, `rostopic list` from MATLAB.
