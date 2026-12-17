% Add these lines inside daga_runtime_settings.m, just before the final "end".
% Keep your existing mapId / jetsonIp / laptopIp / simulationMode values.

% Goal-only missions: START = rover's current GPS from ROS, click only GOAL.
% Used only when rt.simulationMode = false.
% false = legacy v2.2 behaviour (click START and GOAL).
rt.startFromRoverGps = true;
rt.goalToleranceM = 1.0;                 % within this distance: ALREADY_AT_GOAL
rt.roverGpsTopic = '/mavros/global_position/global';
