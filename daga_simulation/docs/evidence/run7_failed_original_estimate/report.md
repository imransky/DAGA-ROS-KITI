# DAGA simulation validation run

Output: `/work/logs/val7/out/run_20261210_195427`

| Test | Result | Info |
|---|---|---|
| T2 initial route received + uploaded via MAVROS | PASS | initial N=8 |
| T3 rover moved in AUTO (physical motion) | PASS |  |
| T4 obstacle seen on /scan in front sector (<1.5 m) | PASS |  |
| T5 exactly one reroute request | PASS | 1 request(s) |
| T5 request after >=5 s blocked+stopped | PASS | dt=4.96 s |
| T6 8-value request: same selected goal | PASS |  |
| T6 8-value request: current GPS vs ground truth | PASS | 0.072 m |
| T6 8-value request: obstacle GPS vs obstacle centre | PASS | 0.535 m (LiDAR hits the near face; box half-size 0.30 m) |
| T6 8-value request: radius | PASS | 1.00 m |
| T8 replacement mission uploaded (REROUTE_ACTIVE) | PASS |  |
| T8 AUTO resumed after reroute | PASS |  |
| T9 reroute ends at SAME selected goal | PASS |  |
| T9 rover bypassed obstacle (passed it toward the goal) | FAIL |  |
| INFO min rover-centre clearance to obstacle box after reroute | INFO | 0.80 m (rover footprint corner radius 0.41 m; the rover pivots in place at the obstacle) |
| T9 goal reached (ground truth) | FAIL | min dist 44.383 m |
| Coordinate residual Gazebo GT vs MAVROS GPS (median < 0.5 m) | PASS | median 0.039 m, p95 0.088 m, max 0.120 m |

## Event timeline

| t (s) | event | detail |
|---|---|---|
| 0.10 | initial_status | JETSON_INITIAL_MISSION_READY |
| 0.10 | jetson_status | JETSON_REROUTE_READY |
| 1.11 | matlab_status | MATLAB_DAGA_READY |
| 1.61 | mode_change |  -> CMODE(16) armed=False |
| 1.77 | mode_change | CMODE(16) -> INITIALISING armed=False |
| 9.33 | mode_change | INITIALISING -> MANUAL armed=False |
| 26.95 | initial_route_received | id=1 N=8 goal=(23.8771833333,90.3206138889) |
| 26.96 | initial_status | INITIAL_RECEIVED_1_N_8 |
| 26.96 | mode_change | MANUAL -> HOLD armed=False |
| 28.23 | initial_status | INITIAL_UPLOADED_1_N_8 |
| 28.23 | initial_mission_uploaded | INITIAL_UPLOADED_1_N_8 |
| 33.27 | sim_helper | SIM_ARMED |
| 50.34 | mode_change | HOLD -> AUTO armed=True |
| 50.34 | auto_started |  |
| 51.32 | sim_helper | SIM_AUTO_STARTED |
| 55.45 | obstacle_spawned | {"mode": "ahead_on_route", "leg": [0, 1], "ahead_m": 3.0, "rover_xy": [2.0151782843129102, -0.16104338306728244], "x": 4.851617426496964, "y": -1.1903358339516503, "yaw": -0.24059577411681735, "size_m": 0.6, "lat": 23.876813248825016, "lon": 90.32042835399314, "grid_rc_float": [44.08725079806224, 14.86695574213605], "t": 1796932522.4747238, "success": true} |
| 57.65 | obstacle_detected | front_min=1.499 m at -7.0 deg |
| 60.55 | stuck_timer_started | front_min=0.226 speed=0.046 |
| 61.35 | stuck_timer_reset | front_min=0.227 speed=0.053 |
| 61.45 | stuck_timer_started | front_min=0.227 speed=0.014 |
| 62.65 | stuck_timer_reset | front_min=0.227 speed=0.059 |
| 63.05 | stuck_timer_started | front_min=0.219 speed=0.046 |
| 63.25 | stuck_timer_reset | front_min=0.228 speed=0.082 |
| 63.85 | stuck_timer_started | front_min=0.222 speed=0.050 |
| 63.95 | stuck_timer_reset | front_min=0.220 speed=0.061 |
| 64.65 | stuck_timer_started | front_min=0.222 speed=0.044 |
| 69.05 | stuck_timer_reset | front_min=0.222 speed=0.051 |
| 76.55 | stuck_timer_started | front_min=0.216 speed=0.049 |
| 81.51 | jetson_status | REROUTE_REQUEST_1 |
| 81.51 | reroute_request_published | 8 values: ['1.0000000000', '23.8768087000', '90.3204229000', '23.8771833333', '90.3206138889', '23.8768098485', '90.3204246261', '1.0000000000'] |
| 81.51 | matlab_status | PLANNING_1 |
| 81.51 | matlab_planning | PLANNING_1 |
| 81.52 | mode_change | AUTO -> HOLD armed=True |
| 81.76 | matlab_status | ROUTE_READY_1_N_10 |
| 81.76 | jetson_status | REROUTE_RECEIVED_1_N_10 |
| 81.76 | rerouted_route_published | id=1 N=10 last=(23.8771833333,90.3206138889) |
| 81.76 | rerouted_route_received_by_manager | REROUTE_RECEIVED_1_N_10 |
| 83.11 | jetson_status | REROUTE_ACTIVE_1 |
| 83.11 | replacement_mission_uploaded | REROUTE_ACTIVE_1 |
| 83.15 | mode_change | HOLD -> AUTO armed=True |
| 83.15 | auto_resumed_after_reroute |  |
