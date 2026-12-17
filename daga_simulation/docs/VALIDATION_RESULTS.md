# Validation results

Everything below was **observed**. Nothing is extrapolated. "Cloud" means the
Ubuntu 20.04 / ROS Noetic / Gazebo 11.15 container described in
`environment_report.md`, running Gazebo headless. The VM end-to-end run with
real Windows MATLAB is **still to do** and is marked as such.

The automatic runs used `mock_matlab_bridge.py`. That validates the ROS,
MAVROS, SITL and Gazebo plumbing only. **It is not a DAGA result.**

## Summary of unattended runs (`validation.launch`, map 1, start [49,14], goal [2,31])

| Run | Mission-manager obstacle estimate | Result | Upload ack (s) | AUTO (s) | Obstacle spawned (s) | Reroute request (s) | Mission replaced (s) | Goal reached (s) | Final dist (m) |
|---|---|---|---|---|---|---|---|---|---|
| run 8 | hit + 1.0 m (opt-in) | **PASS** | 25.2 | 47.4 | 52.6 | 64.8 | 66.4 | 178.5 | 0.25 |
| rep1 | hit + 1.0 m (opt-in) | **PASS** | 25.3 | 47.5 | 52.7 | 68.4 | 69.9 | 184.0 | 0.10 |
| rep2 | hit + 1.0 m (opt-in) | **PASS** | 25.1 | 47.4 | 52.7 | 78.4 | 79.9 | 191.4 | 0.14 |
| orig1 | v2.2 original (hit point) | **PASS** | 31.4 | 53.6 | 58.6 | 70.5 | 72.1 | 184.4 | 0.16 |
| orig2 | v2.2 original (hit point) | **PASS** | 25.1 | 47.4 | 52.7 | 62.9 | 64.4 | 177.3 | 0.12 |
| run 7 | v2.2 original (hit point) | **FAIL**: planner `FAILED_1`, rover stays in HOLD | 23.4 | 45.6 | 50.7 | 67.2 | n/a | n/a | n/a |

Times are seconds from launch. The "goal reached" tolerance is 1.0 m on
Gazebo ground truth. The final distance is the minimum ground-truth distance
to the selected goal.

Earlier development runs (1 to 6) found and fixed three simulator defects,
listed at the end.

## Acceptance tests

| # | Test | Status | Evidence |
|---|---|---|---|
| 1 | Environment: Noetic, Gazebo, ArduRover SITL, MAVROS connect | **PASS (cloud)**, VM pending | `check_sitl_mavros.py`: connected=true, GPS 23.876769400/90.320416600 (= map 1 ref), heading, velocity, mission/mode services, HOLD accepted |
| 2 | DAGA-style route on `/daga/initial/route` uploaded through MAVROS into SITL without exceptions | **PASS** | mission manager: "Initial DAGA mission received ... N=8", "Pixhawk mission upload complete: 8 waypoints", `INITIAL_UPLOADED_1_N_8`; route source was the mock |
| 3 | Gazebo rover physically follows the mission | **PASS** | `trajectory.csv` / `trajectory.png` (Gazebo ground truth follows the legs) |
| 4 | Front obstacle on `/scan` with angle 0 forward | **PASS** | `check_lidar_forward.py`: pole 1.0 m ahead read 0.942 m at +1.0°, pole at +90° read 0.946 m at +91.0° (LiDAR 0.10 m ahead of base; pole radius 0.05 m) |
| 5 | < 1.5 m and < 0.05 m/s for 5 s gives exactly one request, 10 s cooldown | **PASS** | 1 request per run; request came 4.99 to 5.12 s after the last uninterrupted blocked+stopped start |
| 6 | 8-value request: current GPS, same goal, obstacle GPS, radius | **PASS** | goal equal to the last initial waypoint (to 1e-9 deg); current GPS within 0.03 to 0.06 m of ground truth; radius 1.0 |
| 7 | Real MATLAB DAGA reroute | **NOT YET RUN** | needs the Windows MATLAB host (VM stage) |
| 8 | HOLD, clear, push, set current, AUTO | **PASS** | `REROUTE_RECEIVED_1_N_n`, then upload, then `REROUTE_ACTIVE_1`; mode AUTO→HOLD→AUTO about 1.5 s after the request |
| 9 | Rover bypasses the obstacle and reaches the same goal | **PASS** with the mock route | "rover_passed_obstacle", "goal_reached" 0.10 to 0.25 m |
| 10 | 5-value manual regression still works | **Unchanged by construction** (no MATLAB file edited; 5-value handling not touched); re-run with MATLAB in the VM stage | n/a |

## Coordinate checks (Stage 4)

* The Python port (`daga_geo.py`) was compared with the original
  `daga_compute_calibration.m`, `daga_grid_to_gps_fixed.m` and
  `daga_gps_to_grid_fixed.m`, run unchanged in GNU Octave
  (`test/octave_reference.m`), at four non-collinear cells per map.
  The maximum difference is **5.0e-8 m** (map 1), 2.1e-8 m (map 2) and
  4.6e-8 m (map 3). Calibration yaw/scale match to 1e-9.
* Gazebo ground truth versus SITL/MAVROS GPS while stationary at the
  reference cell: **0.013 m** (`raw/fix`) and **0.027 m** (`global`, EKF).
* Along whole runs (`/mavros/global_position/global`, EKF, includes GPS and
  EKF lag while moving at 0.5 m/s): median 0.11 to 0.15 m, p95 0.28 to 0.31 m,
  max 0.30 to 0.39 m.
* Heading: SITL compass_hdg versus Gazebo ground-truth yaw differed by about 2°
  at rest (EKF, declination −0.44°).
* Occupancy grid: the Python resize follows MATLAB's `imresize` nearest
  mapping. Octave's differs in 17/18/30 boundary cells (maps 1/2/3), so the
  exact MATLAB grid should be exported once (`maps/mapN_grid.csv`, see
  README) and the worlds regenerated.

## Findings (fixed or reported)

1. **MAVProxy on the MAVROS link broke mission replacement (fixed).**
   MAVProxy, acting as a GCS, pulled the mission after every change. MAVROS
   then answered `/mavros/mission/clear` with an error, which gave
   `REROUTE_UPLOAD_FAILED_1`, and a second request 5 s later. MAVROS now
   connects to SITL directly (tcp:5760), like the Jetson to the Pixhawk.
2. **Simulated stall chatter (fixed).** With a 2-wheel + caster body, soft
   contacts and Gazebo's default `contact_max_correcting_vel`, the stalled
   rover vibrated: IMU σ_z 0.53 m/s², EKF speed p95 0.17 m/s while ground
   truth was still to 1 mm. The speed rarely stayed below 0.05 m/s for 5 s, so
   triggering took 40 to 60 s. After the fixes (4-wheel skid-steer
   differential drive, stall-limited wheel torque, ODE correcting velocity
   0.1 m/s), the pinned rover reads EKF speed p95 0.025 m/s, IMU σ about 0, and
   the request comes about 10 to 25 s after contact.
3. **Obstacle estimate can box in the DAGA start (reported, opt-in fix).**
   The rover pinned on the obstacle gives a LiDAR hit about 0.19 m ahead. In
   run 7 the reported obstacle rounded into the rover's own cell [45,15].
   `daga_mark_dynamic_obstacle` blocked all four neighbours and DAGA's
   diagonal rule left no move, so the planner failed. Real `DAGA_plan` would
   fail the same way ("Stage 1 did not find a route"). This happened in 1 of
   3 runs with the original estimate and 0 of 3 with
   `obstacle_center_offset_m:=1.0`.

## Still to do in the VM

* `setup_vm.sh` on the real VM, plus the VM environment report.
* Gazebo GUI and real-time factor under VirtualBox graphics.
* Test 7 / 9 / 10 with real Windows MATLAB (Mode B, 8-value, then Mode A).
