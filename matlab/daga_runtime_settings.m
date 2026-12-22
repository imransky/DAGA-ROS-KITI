function rt = daga_runtime_settings()
% DAGA_RUNTIME_SETTINGS  Edit this ONE file before running the project.
%
% mapId          : 1, 2, or 3
% jetsonIp       : Ubuntu/Jetson/ROS-master IP address
% laptopIp       : MATLAB laptop IP address reachable from ROS master
% missionId      : integer mission identifier used in initial route payload
% ackTimeoutSec  : wait time for Jetson acknowledgement in hardware mode
%
% simulationMode:
%   true  = software-only/manual rerouting test. The initial MATLAB script
%           generates/saves the selected route but skips Pixhawk mission
%           upload/acknowledgement. The reroute server accepts the old
%           5-value manual ROS command and inserts a configured test obstacle.
%   false = hardware/production integration through Jetson + MAVROS/Pixhawk.
%
% manualTestObstacle:
%   true  = a 5-value reroute request inserts a manual test obstacle.
%   false = dynamic obstacle is inserted only from an 8-value request.

rt.mapId = 1;
rt.jetsonIp = '192.168.0.170';
rt.laptopIp = '192.168.0.102';
rt.missionId = 1;
rt.ackTimeoutSec = 15;

% Current default: VirtualBox/manual software validation.
rt.simulationMode = false;
rt.manualTestObstacle = false;
rt.manualTestObstacleRadiusM = 1.5;
%rt.routeClearanceM = 0.762;   % মিটারে: 1 ft = 0.305, 1.5 ft = 0.457, 2 ft = 0.61

% Fixed goal for data runs (added 2026-12-22).
%   rt.useFixedGoal = false : click the GOAL on the map (default, as before).
%   rt.useFixedGoal = true  : no GOAL click. The GOAL of rt.mapId is taken
%                             from rt.fixedGoalRC below.
% rt.fixedGoalRC has one row [row col] per map:
%   row 1 = Map 1, row 2 = Map 2, row 3 = Map 3.
% The value passes the same checks as a click (inside the map, free cell,
% route clearance). If it fails one, the mission script stops with a message
% and nothing is planned or uploaded.
rt.useFixedGoal = false;
rt.fixedGoalRC  = [ 2 29 ;    % Map 1
                    2 31 ;    % Map 2
                    3 22 ];   % Map 3

% Replay warm start (added 2026-12-22, option of DAGA_plan.m).
%   rt.replayWarmStart = false : DAGA_plan runs as before.
%   rt.replayWarmStart = true  : (default since 2026-12-23)
%                                the saved replay memory is checked against
%                                the present map and goal and replayed 2 times
%                                before the first ant. A reroute then reads
%                                the memory file but does not write it.
rt.replayWarmStart = true;
end
