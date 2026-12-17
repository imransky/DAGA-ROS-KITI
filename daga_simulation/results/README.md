# daga_simulation results

Default output of every launch (arg `results_dir`, default `$(find daga_simulation)/results`):

| folder | written by | content |
|---|---|---|
| `missions/<YYYYmmdd_HHMMSS>_mission<id>/` | `mission_recorder.py` | planned_path_*.csv (MATLAB), executed_path.csv/.gpx (rover GPS), uploaded_waypoints.csv, mission.geojson, summary.json, events.csv |
| `validation_runs/run_<time>/` | `validate_simulation.py` | report.md, report.json, events.csv, ... |
| `avoid_suite/avoid_suite_<time>/` | `~/daga_sim_setup/run_avoid_suite.sh` | results.md/csv, per-scenario path.png |
| `tests/` | manual tests | goal-only test, mission recorder test |

Rosbags and SITL logs stay in `~/.ros/daga_sim/bags` and `~/.ros/daga_sim/sitl` (large).
Use another place with e.g. `roslaunch daga_simulation daga_matlab_avoid.launch results_dir:=/path`.
