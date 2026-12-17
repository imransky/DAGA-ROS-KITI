# Field route recorder: drive KITI manually, record RTK GPS, get a waypoint mission

`scripts/field_route_recorder.py` + `launch/field_route_recorder.launch`

**Read-only and safe on the real robot.** It only subscribes to MAVROS topics. It never arms
or disarms, never changes the mode and never uploads a mission. You drive the rover yourself
(RC, MANUAL mode); the recorder writes the GPS track and, when you stop, turns it into a short
waypoint list: 5-10 m apart on straight road, more points at corners for smooth turning, start,
end and your manual marks always kept (same algorithm as `executed_waypoints`,
`src/daga_simulation/path_simplify.py`).

## Output

`~/catkin_ws/src/daga_simulation/results/field_routes/<YYYYmmdd_HHMMSS>_<route_name>/`

| file | content |
|---|---|
| `raw_gps.csv` | every GPS receiver fix (`/mavros/global_position/raw/fix`): time, lat, lon, alt, fix_type (6 = RTK fixed, 5 = RTK float), quality, satellites, hdop, vdop, h_acc, v_acc, heading, ground speed, mode, armed, used (1 = good enough for waypoints), mark |
| `field_waypoints.csv` | wp, lat, lon, spacing_from_prev_m, heading_change_deg, reason (start / goal / corner / shape / straight / mark) |
| `field_waypoints.waypoints` | QGC WPL 110: open in Mission Planner (Plan > Load WP file) |
| `field_waypoints.gpx` | Google Earth / GPS tools |
| `field_waypoints.png` | GPS track vs waypoints |
| `marks.csv` | manual marks |
| `summary.json` | fixes, fixes below quality, driven distance, waypoint count, spacing min/mean/max, max/mean deviation of the waypoint line from the track |

## GPS quality

* Best: install `mavros_extras` on the Jetson, then `/mavros/gpsstatus/gps1/raw` gives the real
  `fix_type` (6 = RTK FIXED). `sudo apt install ros-noetic-mavros-extras`
* Without it the quality is **estimated** from the horizontal accuracy of `raw/fix`:
  h_acc <= 0.05 m -> `RTK_FIXED_est`, <= 0.5 m -> `RTK_FLOAT_est` (params
  `~rtk_fixed_hacc_m`, `~rtk_float_hacc_m`). The `quality` column says which one was used.
* `quality:=rtk_fixed` (default): only RTK fixed fixes become waypoints. Others are still saved
  in `raw_gps.csv` with `used=0`, and the terminal prints
  `!!! GPS quality ... NOT used for waypoints !!!`. `quality:=rtk_float` or `quality:=3d` relax it
  (SITL: use `quality:=3d`).
* GPS rate: the file gets every fix MAVROS publishes. Ask for 5-10 Hz: ArduPilot
  `SR0_POSITION`/`SR0_RAW_SENS` (or `rosservice call /mavros/set_stream_rate 0 10 1`) and the
  GPS module at 5-10 Hz (`GPS_RATE_MS 100-200`).

## Steps on the real Jetson

1. Copy the `daga_simulation` package into `~/catkin_ws/src/` and build:
   `cd ~/catkin_ws && catkin_make && source devel/setup.bash`
2. Start MAVROS to the Pixhawk (port/baud of your setup), e.g.
   `roslaunch mavros apm.launch fcu_url:=/dev/ttyACM0:115200`
3. Check the GPS:
   `rostopic echo -n1 /mavros/global_position/raw/fix` (lat/lon, covariance)
   `rostopic echo -n1 /mavros/gpsstatus/gps1/raw` (fix_type 6 = RTK fixed; needs mavros_extras)
4. Wait at the start point until RTK FIXED, then start the recorder:
   `roslaunch daga_simulation field_route_recorder.launch route_name:=campus_road`
   (it starts recording at once; `autostart:=false` + `rosservice call /field_recorder/start` to start later)
5. Drive in MANUAL with the RC, slowly (<= 1 m/s), along the road. The terminal prints every 3 s:
   quality, satellites, fixes (used / below quality), driven metres, waypoints so far.
6. Force a waypoint at an important place (gate, junction):
   `rosservice call /field_recorder/mark` or an RC switch: `mark_rc_channel:=7 mark_rc_pwm:=1700`.
7. At the end stop: `rosservice call /field_recorder/stop` or **Ctrl+C** (also saves).
   The terminal prints `STOPPED. N fixes (M used) -> K waypoints, spacing ..., max dev ...`.
8. Copy the folder to the PC, e.g. from Windows/VM:
   `scp -r <user>@<jetson-ip>:~/catkin_ws/src/daga_simulation/results/field_routes/<folder> .`

## Use the waypoints

* Mission Planner: Plan > Load WP file > `field_waypoints.waypoints` (row 0 = start as home,
  acceptance 0.5 m).
* Through the DAGA chain (mission manager uploads it like a MATLAB route):
  `rosrun daga_simulation send_waypoint_mission.py <field_route_folder> --id 900 --from-rover`
  (`--reverse` to drive it back). The operator arms and switches to AUTO.
* Other spacing later (recomputed from raw_gps.csv, marks kept):
  `rosrun daga_simulation make_executed_waypoints.py <field_route_folder> --min 5 --max 10`

## Launch args

`out_dir`, `route_name` (route), `autostart` (true), `min_spacing` (5), `max_spacing` (10),
`tolerance` (0.3, shape detection), `merge_tolerance` (0.5, = WP radius), `acceptance` (0.5),
`quality` (rtk_fixed | rtk_float | 3d), `require_rtk_fixed` (true; false = accept any 3D fix),
`mark_rc_channel` (0 = off), `mark_rc_pwm` (1700), `live_map` (false), `live_map_port` (8080).

## Simulate in Gazebo (VM): drive with the keyboard

The same recorder runs against the SITL rover. The keyboard replaces the RC transmitter
(MANUAL mode + `/mavros/rc/override`; the sim params set `SYSID_MYGCS 1` so ArduPilot accepts
overrides from MAVROS; simulation only).

1. Make sure no other simulation is running (`ps aux | grep roslaunch`), then terminal 1:
   ```bash
   source ~/daga_sim_setup/sim_env.sh
   roslaunch daga_simulation field_recorder_sim.launch route_name:=test1
   ```
   Gazebo, SITL, MAVROS, live map (http://localhost:8080), the field recorder (recording starts
   at once, `quality:=3d` because SITL has no RTK), plus mission manager + sim_auto_starter for
   the replay. No MATLAB, no mock, no obstacle.
2. Terminal 2 (needs keyboard focus):
   ```bash
   source ~/daga_sim_setup/sim_env.sh
   rosrun daga_simulation keyboard_teleop_rc.py
   ```
   `r` arm (y), `w`/`s` throttle up/down, `a`/`d` steer, `space` stop, `c` centre steering,
   `m` mark a waypoint, `q` quit (neutral + release the override). Throttle is capped
   (`_max_throttle_pwm:=250`), the status line shows mode, armed, throttle, steer, speed.
   Drive along the roads of the map (watch Gazebo or the live map: the magenta points are the
   waypoints so far).
3. Stop and save: `rosservice call /field_recorder/stop` (or Ctrl+C in terminal 1).
   Result: `results/field_routes/<time>_test1/` (field_waypoints.png shows track vs waypoints).
4. Replay the recorded route in AUTO (the rover drives it alone):
   ```bash
   rosrun daga_simulation send_waypoint_mission.py results/field_routes/<time>_test1 --from-rover
   # back to the start: add --reverse
   ```
   The mission manager uploads it, sim_auto_starter arms and sets AUTO, the mission recorder
   writes the replay into `results/missions/` (executed path vs planned = your field waypoints).
   The teleop releases the override automatically while the mode is not MANUAL.

## Gazebo SITL test, 2026-12-13 (`results/tests/field_recorder_sim_20261213/`)

- Scripted RC drive in MANUAL (RC override), 95 m out-and-back with one mark:
  585 fixes -> 16 waypoints, max deviation 0.42 m.
  The mark sat on the turn-around corner and gave a 0.05 m leg. Fixed since then: points closer than
  1 m are de-duplicated (mark > corner > shape), so the route now has 15 waypoints, spacing 1.43-9.61 m.
- AUTO replay of the route (reverse): the rover followed it for 29 m with 0.10 m mean and 0.26 m max
  cross-track against the RC track. It then stopped at the turn-around: a pivot turn next to a
  wall means front < 1.5 m while stopped, so the mission manager stuck rule asked for a reroute. This
  launch has no MATLAB, so the rover stayed in HOLD.
  For field routes: avoid recording a U-turn right next to a wall, or run with MATLAB/DAGA up.
