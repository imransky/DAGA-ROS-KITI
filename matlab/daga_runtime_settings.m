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

rt.mapId = 3;
rt.jetsonIp = '192.168.0.170';
rt.laptopIp = '192.168.0.103';
rt.missionId = 1;
rt.ackTimeoutSec = 15;

% Current default: VirtualBox/manual software validation.
rt.simulationMode = false;
rt.manualTestObstacle = false;
rt.manualTestObstacleRadiusM = 1.5;
%rt.routeClearanceM = 0.762;   % মিটারে: 1 ft = 0.305, 1.5 ft = 0.457, 2 ft = 0.61
end
