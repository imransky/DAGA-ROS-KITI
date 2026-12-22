
%% DAGA_INITIAL_MISSION_ROS
% Generate the INITIAL DAGA route in MATLAB and upload it to KITI/Pixhawk
% through the ROS network. Mission Planner is not required for upload.
%
% MATLAB publishes:
%   /daga/initial/route   std_msgs/Float64MultiArray
%   Data = [mission_id, N, lat1, lon1, ..., latN, lonN]
%
% Jetson mission manager receives the route and uploads it to Pixhawk
% through MAVROS mission services.
%
% IMPORTANT:
% - This script uploads the sparse DAGA waypoint list only.
% - It does NOT arm the robot.
% - By default, the Jetson keeps Rover in HOLD after initial upload.
%   The operator can then arm and start AUTO using the normal safe procedure.

clear;
clc;
close all;

%% ======================= USER SETTINGS =================================
% Edit daga_runtime_settings.m only. Both initial mission and reroute server
% read the same MAP_ID/IP settings, preventing configuration mismatch.
rt = daga_runtime_settings();
MAP_ID = rt.mapId;
JETSON_IP = rt.jetsonIp;
LAPTOP_IP = rt.laptopIp;
ROS_MASTER = ['http://' JETSON_IP ':11311'];
MISSION_ID = rt.missionId;
ackTimeoutSec = rt.ackTimeoutSec;

% Keep all generated files out of the MATLAB workspace root.
projectRoot = fileparts(mfilename('fullpath'));
outputDir = fullfile(projectRoot,'outputs',sprintf('Map%d',MAP_ID));
if ~exist(outputDir,'dir')
    mkdir(outputDir);
end
fprintf('Output folder         : %s\n', outputDir);

%% ======================= MAP + DAGA ====================================

cfg = daga_map_config(MAP_ID);
G = daga_load_binary_map(cfg);
cal = daga_compute_calibration(cfg);

fprintf('\n===== INITIAL DAGA MISSION =====\n');
fprintf('Map                 : %d\n', MAP_ID);
fprintf('Grid                : %d x %d\n', cfg.gridSize, cfg.gridSize);
fprintf('Resolution          : %.3f m/cell\n', cfg.rho);
fprintf('Calibration ref RC  : [%d,%d]\n', cfg.refGridRC(1), cfg.refGridRC(2));
fprintf('Yaw                 : %.3f deg\n', cal.yawDeg);
fprintf('Scale               : %.6f\n', cal.scaleFactor);

% Obstacle clearance (2026-12-17). DAGA_plan.m itself keeps every leg of the
% route at least clearanceM from every obstacle (from the route line = robot
% centre) and never touches an obstacle corner. Set the distance in
% daga_runtime_settings.m: rt.routeClearanceM (metres, any value above 0), or
% rt.robotDiameterM + rt.robotBodyGapM. Default 0.762 m (2.5 ft).
% The grid maps show only free (white) and obstacle (black) cells. A GOAL
% click on a cell closer than the clearance to an obstacle is refused with a
% message in the Command Window (DAGA could not keep the clearance there).
[clearanceM, clearanceSource, replaySuffix] = daga_route_clearance_setting(rt);
pickInfo = struct();
[pickInfo.usable, pickInfo.gapM] = daga_cell_clearance(G, clearanceM, cfg.rho);
pickInfo.clearanceM = clearanceM;
fprintf('Route clearance     : %.3f m (%.2f ft) from the route line, %s\n', ...
    clearanceM, clearanceM/0.3048, clearanceSource);

% Mission endpoints.
% Goal-only mode (rt.startFromRoverGps = true): START is the rover's current
% RTK-GPS position read once from ROS/MAVROS, converted to the DAGA grid and
% snapped to the nearest free cell. The operator clicks only the GOAL. If the
% GOAL is within rt.goalToleranceM of the rover (or in the same grid cell),
% no route is sent and ALREADY_AT_GOAL is published on /daga/initial/goal_check.
% Legacy mode (rt.startFromRoverGps = false, or simulationMode): click START
% and GOAL as in v2.2.
% Default is goal-only (true) when the setting is absent.
startFromRoverGps = true;
if isfield(rt,'startFromRoverGps'); startFromRoverGps = logical(rt.startFromRoverGps); end
if isfield(rt,'simulationMode') && rt.simulationMode
    startFromRoverGps = false;   % offline v2.2 mode has no rover GPS
    fprintf('START MODE          : LEGACY click START+GOAL (rt.simulationMode = true)\n');
elseif startFromRoverGps
    fprintf('START MODE          : GOAL-ONLY (START = rover live GPS)\n');
else
    fprintf('START MODE          : LEGACY click START+GOAL (rt.startFromRoverGps = false)\n');
end
goalTolM = 1.0;
if isfield(rt,'goalToleranceM'); goalTolM = rt.goalToleranceM; end
gpsTopic = '/mavros/global_position/global';
if isfield(rt,'roverGpsTopic'); gpsTopic = rt.roverGpsTopic; end

% Fixed goal (2026-12-22). Default: the GOAL is clicked on the map, as before.
% With rt.useFixedGoal = true in daga_runtime_settings.m the GOAL of this map
% is taken from rt.fixedGoalRC (one row [row col] per map) and no GOAL click
% is asked. The value passes the same checks as a click (inside the map, free
% cell, route clearance); if it fails one, the script stops here and nothing
% is planned or uploaded. When the setting is absent or false, the function
% below is not called at all.
fixedGoalRC = [];
if isfield(rt,'useFixedGoal') && ~isempty(rt.useFixedGoal) && ~isequal(rt.useFixedGoal,false)
    fixedGoalRC = daga_fixed_goal_setting(rt, MAP_ID, G, pickInfo);
end
if isempty(fixedGoalRC)
    fprintf('GOAL MODE           : CLICK on the map\n');
else
    fprintf('GOAL MODE           : FIXED [%d,%d] from rt.fixedGoalRC (rt.useFixedGoal = true), no click\n', ...
        fixedGoalRC(1), fixedGoalRC(2));
end

if startFromRoverGps
    try
        rosshutdown;
    catch
    end
    fprintf('\nConnecting MATLAB to ROS master: %s\n', ROS_MASTER);
    try
        rosinit(ROS_MASTER, 'NodeHost', LAPTOP_IP);
    catch
        rosinit(ROS_MASTER);
    end

    [roverLat, roverLon] = readRoverGps(gpsTopic, 15);
    rcF = daga_gps_to_grid_fixed(roverLat, roverLon, cfg, cal);
    startRC = round(rcF(:)');
    startRC(1) = min(max(startRC(1),1),cfg.gridSize);
    startRC(2) = min(max(startRC(2),1),cfg.gridSize);
    startRC = snapToNearestFreeInit(startRC, G, cfg.snapSearchRadiusCells);

    fprintf('Rover GPS (START)   : %.10f, %.10f\n', roverLat, roverLon);
    fprintf('Rover grid (START)  : [%d,%d]\n', startRC(1), startRC(2));

    goalRC = selectGoalOnMap(G, MAP_ID, startRC, pickInfo, fixedGoalRC);

    [gLat, gLon] = daga_grid_to_gps_fixed(goalRC, cfg, cal);
    distToGoal = gpsDistanceInit(roverLat, roverLon, gLat(1), gLon(1));
    fprintf('Rover -> goal       : %.2f m\n', distToGoal);

    if distToGoal <= goalTolM || isequal(startRC, goalRC)
        statusText = sprintf('ALREADY_AT_GOAL_%d_DIST_%.2f', MISSION_ID, distToGoal);
        fprintf('\nALREADY AT GOAL: rover is %.2f m from the selected goal (tolerance %.2f m).\n', ...
            distToGoal, goalTolM);
        fprintf('No route is planned or uploaded.\n');
        try
            goalCheckPub = rospublisher('/daga/initial/goal_check', ...
                'std_msgs/String', 'DataFormat', 'struct');
            pause(1.0);
            gmsg = rosmessage(goalCheckPub);
            gmsg.Data = statusText;
            send(goalCheckPub, gmsg);
            pause(0.5);
        catch ME
            warning('Could not publish ALREADY_AT_GOAL: %s', ME.message);
        end
        return;
    end
else
    % Legacy v2.2: select START and GOAL interactively on the binary map.
    [startRC, goalRC] = selectStartGoalOnMap(G, MAP_ID, pickInfo, fixedGoalRC);
end

goalToRouteTimer = tic;   % timing only: goal selected -> route published
fprintf('Selected start RC   : [%d,%d]\n', startRC(1), startRC(2));
fprintf('Selected goal RC    : [%d,%d]\n', goalRC(1), goalRC(2));

plannerOpts = struct();
% Each clearance keeps its own replay memory (e.g. _clear076cm).
plannerOpts.replayFile = fullfile(outputDir, sprintf( ...
    'experience_replay_map%d_%d%s.mat', MAP_ID, cfg.gridSize, replaySuffix));
plannerOpts.ants = 30;
plannerOpts.acoIterations = 100;
plannerOpts.clearanceM = clearanceM;
plannerOpts.cellSizeM = cfg.rho;
% Replay warm start (2026-12-22): only with rt.replayWarmStart = true in
% daga_runtime_settings.m. Setting absent or false: DAGA_plan runs as before.
replayWarmStartOn = isfield(rt,'replayWarmStart') && isequal(rt.replayWarmStart,true);
if replayWarmStartOn
    plannerOpts.replayWarmStart = true;
    fprintf('REPLAY WARM START   : ON (rt.replayWarmStart = true)\n');
else
    fprintf('REPLAY WARM START   : OFF\n');
end
planCallTimer = tic;      % timing only: whole DAGA_plan call
try
    [pathRC, info] = DAGA_plan(G, startRC, goalRC, plannerOpts);
catch ME
    if strcmp(ME.identifier, 'DAGA:noSafeRoute')
        error(['NO SAFE ROUTE: no route from [%d,%d] to [%d,%d] keeps %.3f m ' ...
               '(%.2f ft) from the obstacles. Nothing was uploaded. Pick another ' ...
               'goal, or set a smaller rt.routeClearanceM.'], ...
            startRC(1), startRC(2), goalRC(1), goalRC(2), clearanceM, clearanceM/0.3048);
    end
    rethrow(ME);
end
planCallSec = toc(planCallTimer);

% DAGA's route is the final route (no clean-up step after DAGA).
printRouteClearance(info.clearance);
if ~info.clearance.ok
    error('Route breaks the %.3f m clearance. Nothing was uploaded.', clearanceM);
end

[lat, lon, eastM, northM] = ...
    daga_grid_to_gps_fixed(pathRC, cfg, cal);

N = numel(lat);

fprintf('DAGA route points   : %d sparse waypoints\n', N);
fprintf('Planning runtime    : %.3f s\n', info.runtimeSec);
fprintf('PLANNING TIME       : %.3f s (whole DAGA_plan call; planner core %.3f s)\n', ...
    planCallSec, info.runtimeSec);
if replayWarmStartOn
    fprintf(['WARM START RESULT   : %d loaded, %d enter the goal, %d replays before the ' ...
        'first ant, %d Stage-1 iterations, GA start %d\n'], ...
        info.replayWarmStart.loadedRows, info.replayWarmStart.goalRows, ...
        info.replayWarmStart.sweeps, info.stage1Iterations, info.gaStartPopulation);
end
fprintf('Selected start GPS  : %.10f, %.10f\n', lat(1), lon(1));
fprintf('Selected goal GPS   : %.10f, %.10f\n', lat(end), lon(end));
if isfield(info,'pathLengthGrid')
    fprintf('Path length         : %.2f cells (~%.2f m)\n', ...
        info.pathLengthGrid, info.pathLengthGrid*cfg.rho);
end

% Print the planned waypoint list.
fprintf('\n  WP   Row  Col        Latitude        Longitude\n');
for k = 1:N
    fprintf('  %2d   %3d  %3d   %.10f   %.10f\n', ...
        k, pathRC(k,1), pathRC(k,2), lat(k), lon(k));
end
fprintf('\n');

% Show the planned DAGA path on the grid.
plotInitialPathOnGrid(G, MAP_ID, pathRC, startRC, goalRC, startFromRoverGps, ...
    fullfile(outputDir, sprintf('Map%d_DAGA_initial_path.png', MAP_ID)));


%% ======================= SAVE EXACT INITIAL PATH ========================
% Save the EXACT DAGA path used for this mission. The rerouting server
% loads this file later for Initial-vs-Reroute visualization. DAGA is NOT
% executed again to reconstruct the initial path.

initialPathRC     = pathRC;
initialLat        = lat;
initialLon        = lon;
initialEastM      = eastM;
initialNorthM     = northM;
initialMapId      = MAP_ID;
initialMissionId  = MISSION_ID;
initialStartRC    = startRC;
initialGoalRC     = goalRC;
initialGoalFixed  = ~isempty(fixedGoalRC);   % true: goal from rt.fixedGoalRC, false: clicked
initialGridSize   = cfg.gridSize;
initialRho        = cfg.rho;
initialYawDeg     = cal.yawDeg;
initialScale      = cal.scaleFactor;
initialPathInfo   = info;

initialPathFile = fullfile(outputDir, sprintf( ...
    'Map%d_DAGA_initial_path.mat', ...
    MAP_ID));

save( ...
    initialPathFile, ...
    'initialPathRC', ...
    'initialLat', ...
    'initialLon', ...
    'initialEastM', ...
    'initialNorthM', ...
    'initialMapId', ...
    'initialMissionId', ...
    'initialStartRC', ...
    'initialGoalRC', ...
    'initialGoalFixed', ...
    'initialGridSize', ...
    'initialRho', ...
    'initialYawDeg', ...
    'initialScale', ...
    'initialPathInfo');

fprintf('Saved exact initial DAGA path: %s\n', initialPathFile);

%% ======================= SAVE AUDIT CSV ================================

T = table( ...
    (1:N)', ...
    pathRC(:,1), ...
    pathRC(:,2), ...
    eastM, ...
    northM, ...
    lat, ...
    lon, ...
    'VariableNames', { ...
        'Waypoint', ...
        'GridRow', ...
        'GridColumn', ...
        'East_m', ...
        'North_m', ...
        'Latitude_deg', ...
        'Longitude_deg'});

csvFile = fullfile(outputDir, sprintf('Map%d_DAGA_initial_route_ROS.csv', MAP_ID));
writetable(T, csvFile);


%% ================= SAVE QGC WPL 110 WAYPOINT FILE ======================

% Mission / MAVLink settings for the saved backup file.
% These values do not affect the ROS transfer itself.
relativeAltitudeM = 0.0;      % Rover mission altitude
holdTimeSec       = 0.0;
acceptanceRadiusM = 0.5;      % Recommended KITI waypoint acceptance radius
passRadiusM       = 0.0;
desiredYawDeg     = 0.0;      % Let Rover/controller manage heading
autoContinue      = 1;

mavFrame   = 3;               % MAV_FRAME_GLOBAL_RELATIVE_ALT
mavCommand = 16;              % MAV_CMD_NAV_WAYPOINT

waypointFile = fullfile(outputDir, sprintf( ...
    'Map%d_DAGA_initial_Mission_%03d.waypoints', ...
    MAP_ID, MISSION_ID));

fid = fopen(waypointFile, 'w');

if fid == -1
    error('Cannot create waypoint file: %s', waypointFile);
end

% Ensure the file is closed even if an error occurs below.
fileCleanup = onCleanup(@() closeFileSafely(fid));

% QGroundControl / Mission Planner waypoint-file header.
fprintf(fid, 'QGC WPL 110\n');

for k = 1:N

    % QGC waypoint sequence starts from 0.
    sequenceNumber = k - 1;

    % Mark the first mission item as the current item.
    currentItem = double(k == 1);

    fprintf(fid, ...
        ['%d\t%d\t%d\t%d\t%.6f\t%.6f\t%.6f\t%.6f\t' ...
         '%.10f\t%.10f\t%.3f\t%d\n'], ...
        sequenceNumber, ...
        currentItem, ...
        mavFrame, ...
        mavCommand, ...
        holdTimeSec, ...
        acceptanceRadiusM, ...
        passRadiusM, ...
        desiredYawDeg, ...
        lat(k), ...
        lon(k), ...
        relativeAltitudeM, ...
        autoContinue);
end

fclose(fid);
clear fileCleanup;

fprintf('Saved QGC WPL 110 file: %s\n', waypointFile);

%% ======================= SOFTWARE-ONLY SIMULATION ======================
% In manual/VirtualBox validation there is no Pixhawk/MAVROS mission upload.
% The initial path has already been generated and saved above. The reroute
% server will load this exact MAT file and can be triggered with rostopic.
if isfield(rt,'simulationMode') && rt.simulationMode
    fprintf('\nSIMULATION MODE: initial path generated and saved.\n');
    fprintf('ROS/Pixhawk initial mission upload is skipped.\n');
    fprintf('Next run: daga_ros_reroute_server_integrated\n');
    fprintf('Then publish the 5-value manual reroute command from Ubuntu.\n');
    return;
end

%% ======================= CONNECT TO ROS ================================

try
    rosshutdown;
catch
end

fprintf('\nConnecting MATLAB to ROS master: %s\n', ROS_MASTER);

try
    rosinit(ROS_MASTER, 'NodeHost', LAPTOP_IP);
catch
    rosinit(ROS_MASTER);
end

% Standard ROS messages only; no MAVROS custom-message generation is needed
% on MATLAB because Jetson performs the MAVROS service calls.
routePub = rospublisher( ...
    '/daga/initial/route', ...
    'std_msgs/Float64MultiArray', ...
    'DataFormat', 'struct');

statusSub = rossubscriber( ...
    '/daga/initial/status', ...
    'std_msgs/String', ...
    'DataFormat', 'struct');

pause(0.5);

%% ======================= BUILD PAYLOAD =================================

% Payload:
% [mission_id, N, lat1,lon1, lat2,lon2, ...]
payload = zeros(2 + 2*N, 1);
payload(1) = MISSION_ID;
payload(2) = N;

idx = 3;
for k = 1:N
    payload(idx)   = lat(k);
    payload(idx+1) = lon(k);
    idx = idx + 2;
end

%% ======================= PUBLISH INITIAL ROUTE =========================

msg = rosmessage(routePub);
msg.Data = payload;

fprintf('\nPublishing initial route to /daga/initial/route ...\n');
send(routePub, msg);
fprintf('GOAL -> ROUTE SENT  : %.3f s (goal selected -> route published; DAGA %.3f s)\n', ...
    toc(goalToRouteTimer), planCallSec);

fprintf('Mission ID          : %d\n', MISSION_ID);
fprintf('Route points        : %d\n', N);
fprintf('First GPS           : %.10f, %.10f\n', lat(1), lon(1));
fprintf('Goal GPS            : %.10f, %.10f\n', lat(end), lon(end));

%% ======================= WAIT FOR ACK ==================================

fprintf('Waiting up to %.1f s for Jetson upload acknowledgement...\n', ...
    ackTimeoutSec);

deadline = tic;
ackReceived = false;

while toc(deadline) < ackTimeoutSec

    try
        statusMsg = receive(statusSub, 1.0);
        statusText = string(statusMsg.Data);

        fprintf('Jetson status: %s\n', statusText);

        if contains(statusText, sprintf('INITIAL_UPLOADED_%d', MISSION_ID))
            ackReceived = true;
            break;
        end

        if contains(statusText, sprintf('INITIAL_UPLOAD_FAILED_%d', MISSION_ID))
            error('Jetson reported initial mission upload failure.');
        end

    catch ME
        % A receive timeout is normal while waiting.
        if ~contains(ME.message, 'timeout', 'IgnoreCase', true)
            rethrow(ME);
        end
    end
end

if ackReceived
    fprintf('\nSUCCESS: Initial DAGA mission uploaded to Pixhawk through ROS/MAVROS.\n');
    fprintf('The Jetson keeps the Rover in HOLD unless auto_start_initial=true.\n');
    fprintf('CSV audit file: %s\n', csvFile);
    fprintf('Waypoint file : %s\n', waypointFile);
    fprintf('Initial path MAT: %s\n', initialPathFile);
else
    warning(['No INITIAL_UPLOADED acknowledgement received within %.1f s. ' ...
             'Check Jetson ROS node, MAVROS, and ROS network connectivity.'], ...
             ackTimeoutSec);
end

%% ======================= LOCAL FUNCTION ================================

function [startRC,goalRC] = selectStartGoalOnMap(G,mapId,pickInfo,fixedGoalRC)
% Select START then GOAL by clicking free cells on the binary occupancy map.
% Occupancy convention: G=0 free, G=1 obstacle.
% fixedGoalRC not empty (rt.useFixedGoal = true): only START is clicked.

    if nargin < 4, fixedGoalRC = []; end
    nRows = size(G,1);
    nCols = size(G,2);

    h = figure('Name',sprintf('Map %d - Select DAGA Start and Goal',mapId), ...
        'NumberTitle','off');
    imagesc(G);
    axis image;
    axis([0.5 nCols+0.5 0.5 nRows+0.5]);
    set(gca,'YDir','reverse');
    colormap(flipud(gray));
    caxis([0 1]);
    grid on;
    xticks(1:nCols);
    yticks(1:nRows);
    xlabel('Column');
    ylabel('Row');
    if isempty(fixedGoalRC)
        title({'Click START on a free cell, then click GOAL on a free cell', ...
               'White = free, black = obstacle'});
    else
        title({'Click START on a free cell', ...
               sprintf('GOAL is fixed at [%d,%d] by rt.fixedGoalRC (no click)', ...
               fixedGoalRC(1),fixedGoalRC(2))});
    end
    hold on;

    startRC = pickFreeCell(G,'START',pickInfo,true);
    plot(startRC(2),startRC(1),'go','MarkerFaceColor','g','MarkerSize',9);
    text(startRC(2)+0.5,startRC(1),'START','Color','g','FontWeight','bold');

    if isempty(fixedGoalRC)
        goalRC = pickFreeCell(G,'GOAL',pickInfo,false);
    else
        goalRC = fixedGoalRC;
    end
    plot(goalRC(2),goalRC(1),'rx','LineWidth',2.5,'MarkerSize',10);
    text(goalRC(2)+0.5,goalRC(1),'GOAL','Color','r','FontWeight','bold');

    if isequal(startRC,goalRC)
        close(h);
        error('Start and goal cannot be the same grid cell. Run again and select two different free cells.');
    end

    drawnow;
    pause(0.4);
end

function goalRC = selectGoalOnMap(G,mapId,startRC,pickInfo,fixedGoalRC)
% Show the rover's current grid cell and let the operator click only GOAL.
% fixedGoalRC not empty (rt.useFixedGoal = true): the map is shown, no click.
    if nargin < 5, fixedGoalRC = []; end
    nRows = size(G,1);
    nCols = size(G,2);
    figure('Name',sprintf('Map %d - Select DAGA Goal',mapId), ...
        'NumberTitle','off');
    imagesc(G);
    axis image;
    axis([0.5 nCols+0.5 0.5 nRows+0.5]);
    set(gca,'YDir','reverse');
    colormap(flipud(gray));
    caxis([0 1]);
    grid on;
    xlabel('Column');
    ylabel('Row');
    if isempty(fixedGoalRC)
        title({'START = rover current GPS position (green)', ...
               'Click GOAL on a free cell'});
    else
        title({'START = rover current GPS position (green)', ...
               sprintf('GOAL is fixed at [%d,%d] by rt.fixedGoalRC (no click)', ...
               fixedGoalRC(1),fixedGoalRC(2))});
    end
    hold on;
    plot(startRC(2),startRC(1),'go','MarkerFaceColor','g','MarkerSize',9);
    text(startRC(2)+0.5,startRC(1),'ROVER','Color','g','FontWeight','bold');
    if isempty(fixedGoalRC)
        goalRC = pickFreeCell(G,'GOAL',pickInfo,false);
    else
        goalRC = fixedGoalRC;
    end
    plot(goalRC(2),goalRC(1),'rx','LineWidth',2.5,'MarkerSize',10);
    text(goalRC(2)+0.5,goalRC(1),'GOAL','Color','r','FontWeight','bold');
    drawnow;
    pause(0.4);
end

function plotInitialPathOnGrid(G,mapId,pathRC,startRC,goalRC,fromRover,pngFile)
% Draw the initial DAGA path (sparse waypoints) on the binary grid.
    nRows = size(G,1);
    nCols = size(G,2);
    h = figure('Name',sprintf('Map %d - Initial DAGA Path',mapId), ...
        'NumberTitle','off');
    imagesc(G);
    axis image;
    axis([0.5 nCols+0.5 0.5 nRows+0.5]);
    set(gca,'YDir','reverse');
    colormap(flipud(gray));
    caxis([0 1]);
    grid on;
    xlabel('Column');
    ylabel('Row');
    hold on;
    plot(pathRC(:,2),pathRC(:,1),'b-','LineWidth',2);
    plot(pathRC(:,2),pathRC(:,1),'bo','MarkerFaceColor','c','MarkerSize',6);
    for k = 1:size(pathRC,1)
        text(pathRC(k,2)+0.4,pathRC(k,1)-0.4,sprintf('%d',k), ...
            'Color','b','FontSize',8,'FontWeight','bold');
    end
    if fromRover
        startLabel = 'START (rover GPS)';
    else
        startLabel = 'START';
    end
    plot(startRC(2),startRC(1),'go','MarkerFaceColor','g','MarkerSize',10);
    text(startRC(2)+0.6,startRC(1)+0.6,startLabel,'Color',[0 0.5 0],'FontWeight','bold');
    plot(goalRC(2),goalRC(1),'rx','LineWidth',2.5,'MarkerSize',12);
    text(goalRC(2)+0.6,goalRC(1)+0.6,'GOAL','Color','r','FontWeight','bold');
    title({sprintf('Map %d - Initial DAGA path: %d waypoints', mapId, size(pathRC,1)), ...
        sprintf('START [%d,%d]  ->  GOAL [%d,%d]', startRC(1),startRC(2),goalRC(1),goalRC(2))});
    drawnow;
    try
        saveas(h,pngFile);
        fprintf('Saved initial path figure: %s\n', pngFile);
    catch
    end
end

function [lat,lon] = readRoverGps(topic,timeoutSec)
% Read one valid NavSatFix from MAVROS.
    sub = rossubscriber(topic,'sensor_msgs/NavSatFix','DataFormat','struct');
    t0 = tic;
    while toc(t0) < timeoutSec
        try
            m = receive(sub,2.0);
        catch
            continue;
        end
        if m.Status.Status >= 0 && isfinite(m.Latitude) && ...
                isfinite(m.Longitude) && abs(m.Latitude) > 1e-6
            lat = m.Latitude;
            lon = m.Longitude;
            return;
        end
    end
    error(['No valid rover GPS on %s within %.0f s. Check MAVROS/GPS fix, ' ...
           'rt.laptopIp, or set rt.startFromRoverGps=false.'],topic,timeoutSec);
end

function rc = snapToNearestFreeInit(rc0,G,maxR)
% Same rule as snapToNearestFree in the reroute server.
    if G(rc0(1),rc0(2)) == 0
        rc = rc0;
        return;
    end
    [nr,nc] = size(G);
    for rad = 1:maxR
        best = [];
        bestD = inf;
        for r = max(1,rc0(1)-rad):min(nr,rc0(1)+rad)
            for c = max(1,rc0(2)-rad):min(nc,rc0(2)+rad)
                if G(r,c) == 0
                    dd = hypot(r-rc0(1),c-rc0(2));
                    if dd < bestD
                        bestD = dd;
                        best = [r c];
                    end
                end
            end
        end
        if ~isempty(best)
            rc = best;
            return;
        end
    end
    error('Rover cell [%d,%d] has no free cell within %d cells.',rc0(1),rc0(2),maxR);
end

function d = gpsDistanceInit(lat0,lon0,lat1,lon1)
% Approximate local WGS84 distance in metres (same as the reroute server).
    a = 6378137.0;
    f = 1/298.257223563;
    e2 = f*(2-f);
    lat0r = deg2rad(lat0);
    ss = sin(lat0r);
    Nphi = a/sqrt(1-e2*ss^2);
    Mphi = a*(1-e2)/(1-e2*ss^2)^(3/2);
    northM = deg2rad(lat1-lat0)*Mphi;
    eastM  = deg2rad(lon1-lon0)*Nphi*cos(lat0r);
    d = hypot(eastM,northM);
end

function rc = pickFreeCell(G,labelText,pickInfo,allowNearObstacle)
% Click a free cell. pickInfo.usable marks the cells that are at least the
% route clearance from every obstacle (daga_cell_clearance). GOAL must be such
% a cell; START may be closer (DAGA then leaves it by the shortest way).
    if nargin < 4, allowNearObstacle = false; end
    nRows = size(G,1);
    nCols = size(G,2);

    while true
        fprintf('Click %s on the displayed map...\n',labelText);
        [x,y,button] = ginput(1);

        if isempty(x) || isempty(y) || isempty(button)
            error('%s selection cancelled.',labelText);
        end

        col = round(x);
        row = round(y);

        if row < 1 || row > nRows || col < 1 || col > nCols
            warning('%s click is outside the map. Please click again.',labelText);
            continue;
        end

        if G(row,col) ~= 0
            warning('%s [%d,%d] is on an obstacle. Please select a free cell.', ...
                labelText,row,col);
            continue;
        end

        if ~pickInfo.usable(row,col)
            if ~allowNearObstacle
                warning(['%s [%d,%d] is only %.2f m from the nearest obstacle, closer ' ...
                         'than the route clearance %.3f m. Please click a cell ' ...
                         'further from the walls.'], ...
                    labelText,row,col,pickInfo.gapM(row,col),pickInfo.clearanceM);
                continue;
            end
            fprintf(['%s [%d,%d] is %.2f m from the nearest obstacle, closer than the ' ...
                     'route clearance %.3f m; DAGA leaves it by the shortest way.\n'], ...
                labelText,row,col,pickInfo.gapM(row,col),pickInfo.clearanceM);
        end

        rc = [row col];
        return;
    end
end

function printRouteClearance(c)
% Print DAGA's clearance check of the final route (info.clearance).
    fprintf('Route clearance check: setting %.3f m (%.2f ft)\n', c.settingM, c.settingM/0.3048);
    for k = 1:numel(c.legGapM)
        note = '';
        if any(c.exceptionLegs == k)
            note = '  (leaves/enters the start or goal cell, which is closer than the setting)';
        end
        fprintf('  leg %2d : %.3f m%s\n', k, c.legGapM(k), note);
    end
    fprintf('  smallest gap %.3f m -> %s\n', c.smallestGapOutsideExceptionM, ...
        ternaryText(c.ok, 'OK', 'BELOW SETTING'));
end

function t = ternaryText(cond,a,b)
    if cond, t = a; else, t = b; end
end

function closeFileSafely(fid)
    if fid ~= -1
        try
            fclose(fid);
        catch
        end
    end
end
