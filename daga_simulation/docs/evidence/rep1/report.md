# DAGA simulation validation run

Output: `/work/logs/rep1/out/run_20261210_200718`

| Test | Result | Info |
|---|---|---|
| T2 initial route received + uploaded via MAVROS | PASS | initial N=8 |
| T3 rover moved in AUTO (physical motion) | PASS |  |
| T4 obstacle seen on /scan in front sector (<1.5 m) | PASS |  |
| T5 exactly one reroute request | PASS | 1 request(s) |
| T5 request after >=5 s blocked+stopped | PASS | dt=5.11 s |
| T6 8-value request: same selected goal | PASS |  |
| T6 8-value request: current GPS vs ground truth | PASS | 0.059 m |
| T6 8-value request: obstacle GPS vs obstacle centre | PASS | 0.614 m (estimate = LiDAR hit + obstacle_center_offset_m=1.00; box half-size 0.30 m) |
| T6 8-value request: radius | PASS | 1.00 m |
| T7 reroute planner returned a route (no FAILED_ status) | PASS |  |
| T8 replacement mission uploaded (REROUTE_ACTIVE) | PASS |  |
| T8 AUTO resumed after reroute | PASS |  |
| T9 reroute ends at SAME selected goal | PASS |  |
| T9 rover bypassed obstacle (passed it toward the goal) | PASS |  |
| INFO min rover-centre clearance to obstacle box after reroute | INFO | 0.70 m (rover footprint corner radius 0.41 m; the rover pivots in place at the obstacle) |
| T9 goal reached (ground truth) | PASS | min dist 0.096 m |
| Coordinate residual Gazebo GT vs MAVROS GPS (median < 0.5 m) | PASS | median 0.136 m, p95 0.278 m, max 0.300 m |

## Event timeline

| t (s) | event | detail |
|---|---|---|
| 0.63 | initial_status | JETSON_INITIAL_MISSION_READY |
| 0.63 | jetson_status | JETSON_REROUTE_READY |
| 1.05 | matlab_status | MATLAB_DAGA_READY |
| 1.85 | mode_change |  -> CMODE(16) armed=False |
| 1.98 | mode_change | CMODE(16) -> INITIALISING armed=False |
| 6.36 | mode_change | INITIALISING -> MANUAL armed=False |
| 24.01 | initial_route_received | id=1 N=8 goal=(23.8771833333,90.3206138889) |
| 24.02 | initial_status | INITIAL_RECEIVED_1_N_8 |
| 24.05 | mode_change | MANUAL -> HOLD armed=False |
| 25.28 | initial_status | INITIAL_UPLOADED_1_N_8 |
| 25.29 | initial_mission_uploaded | INITIAL_UPLOADED_1_N_8 |
| 30.43 | sim_helper | SIM_ARMED |
| 47.50 | mode_change | HOLD -> AUTO armed=True |
| 47.50 | auto_started |  |
| 48.49 | sim_helper | SIM_AUTO_STARTED |
| 52.69 | obstacle_spawned | {"mode": "ahead_on_route", "leg": [0, 1], "ahead_m": 3.0, "rover_xy": [2.0095237490628066, -0.25296345186726626], "x": 4.8675558910250665, "y": -1.1942463082941555, "yaw": -0.24059577411681735, "size_m": 0.6, "lat": 23.876813392730543, "lon": 90.32042839238817, "grid_rc_float": [44.071111504532325, 14.869803851990076], "t": 1796933291.0781534, "success": true} |
| 54.92 | obstacle_detected | front_min=1.477 m at 0.0 deg |
| 58.12 | stuck_timer_started | front_min=0.193 speed=0.048 |
| 58.72 | stuck_timer_reset | front_min=0.190 speed=0.059 |
| 63.32 | stuck_timer_started | front_min=0.190 speed=0.049 |
| 68.43 | reroute_request_published | 8 values: ['1.0000000000', '23.8768079000', '90.3204257000', '23.8771833333', '90.3206138889', '23.8768186433', '90.3204264555', '1.0000000000'] |
| 68.43 | jetson_status | REROUTE_REQUEST_1 |
| 68.44 | matlab_status | PLANNING_1 |
| 68.44 | matlab_planning | PLANNING_1 |
| 68.44 | mode_change | AUTO -> HOLD armed=True |
| 68.63 | matlab_status | ROUTE_READY_1_N_10 |
| 68.63 | jetson_status | REROUTE_RECEIVED_1_N_10 |
| 68.63 | rerouted_route_published | id=1 N=10 last=(23.8771833333,90.3206138889) |
| 68.64 | rerouted_route_received_by_manager | REROUTE_RECEIVED_1_N_10 |
| 69.93 | jetson_status | REROUTE_ACTIVE_1 |
| 69.93 | replacement_mission_uploaded | REROUTE_ACTIVE_1 |
| 69.95 | mode_change | HOLD -> AUTO armed=True |
| 69.95 | auto_resumed_after_reroute |  |
| 71.92 | stuck_timer_started | front_min=0.327 speed=0.040 |
| 88.92 | rover_passed_obstacle | rover 44.11 m from goal, obstacle 45.12 m |
| 136.82 | obstacle_detected | front_min=1.500 m at 34.0 deg |
| 184.02 | goal_reached | dist=0.983 m (ground truth) |
