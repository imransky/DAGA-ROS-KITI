# Environment report

## 1. Development / pre-validation environment (cloud container, 2026-12-10)

The user's VM was not yet reachable, so the package was developed and tested
in a clean Ubuntu 20.04 + ROS Noetic container built from `osrf/ros:noetic-desktop-full`.
It has the same OS, ROS and Gazebo versions as the target VM. Gazebo ran
headless (`gzserver`, `gui:=false`).

| Item | Version |
|---|---|
| OS | Ubuntu 20.04.6 LTS (container) |
| Python | 3.8.10 |
| ROS | Noetic, roslaunch 1.17.4 |
| Gazebo | Classic 11.15.1, gazebo_ros 2.9.3 |
| MAVROS | 1.20.1, built from source with mavlink `release/noetic/mavlink/2025.5.5-1` (the container could not reach packages.ros.org, so the VM uses apt `ros-noetic-mavros` instead) |
| GeographicLib datasets | egm96-5 geoid, egm96 gravity, emm2015 magnetic |
| ArduPilot | **Rover-4.4.0** tag, commit `9279df6191a772c098b2e4797c95ac954f258d88` (`ArduRover V4.4.0`), SITL board, `./waf rover` |
| ArduPilot Gazebo plugin | khancyr/ardupilot_gazebo `a28cab40f939a42d4845390ed5ace6d36618385c` (legacy, Gazebo 8 to 11) |
| SITL frame | `gazebo-rover` (defaults `rover.parm` + `rover-skid.parm` + `config/rover_sitl.params`) |
| pymavlink / MAVProxy | 2.4.50 / 1.8.75 (MAVProxy is not used in the default link) |
| GNU Octave | 5.2.0 (only to run the original MATLAB calibration helpers for cross-checking) |

### Compatibility evidence
* ArduPilot's "Using SITL with legacy versions of Gazebo" says the legacy
  Gazebo backend works only with ArduPilot 4.7 or earlier (removed in 4.8),
  and points to khancyr/ardupilot_gazebo. Rover-4.4.0 is inside that range,
  and `Tools/autotest/pysim/vehicleinfo.py` at that tag defines `gazebo-rover`.
* The plugin built against `libgazebo11-dev` 11.15 without changes.

## 2. Target VM

Run `scripts/setup_vm.sh`. Its Stage 0 writes the measured VM inventory to
`docs/environment_report_vm.md` (OS, ROS, Gazebo, MAVROS, catkin packages and
VirtualBox graphics) before installing anything.

## 3. Change log (what was changed outside this package)

* `daga_navigation/scripts/daga_mission_manager.py`: one opt-in parameter
  `~obstacle_center_offset_m` (default 0.0 = v2.2 behaviour), see
  `daga_mission_manager_v2_2_sim.patch`. Nothing else changed: the topics,
  payloads, thresholds, service-before-subscriber order and
  `auto_start_initial=false` default are the same.
* No MATLAB file was changed.
