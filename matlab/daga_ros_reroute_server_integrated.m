function daga_ros_reroute_server_integrated()
% DAGA_ROS_REROUTE_SERVER_INTEGRATED
% v2.2 adaptation of the user-provided v2 manual rerouting server.
% The original 5/8-value request protocol and two-panel visualization are
% retained; v2.2 adds interactive-goal persistence, organized outputs,
% shared runtime settings, and map-specific replay memory.
%
% PURPOSE
% -------
% Receives an event-triggered rerouting request from the Jetson Nano,
% converts the robot's current RTK-GPS location to a new DAGA grid start,
% optionally inserts a temporary blocking obstacle, replans to the SAME
% original goal, converts the rerouted path to GPS, publishes the new route,
% and visualizes the EXACT initial mission path against the new reroute.
%
% IMPORTANT
% ---------
% The initial path is NOT regenerated here. It is loaded from:
%
%   MapX_DAGA_initial_path.mat
%
% created by DAGA_initial_mission_ros.m when the initial mission was
% generated and uploaded.
%
% Jetson -> MATLAB request:
%
%   Preferred 8-value request:
%   [request_id, current_lat, current_lon, goal_lat, goal_lon, ...
%    obstacle_lat, obstacle_lon, obstacle_radius_m]
%
%   Basic 5-value request:
%   [request_id, current_lat, current_lon, goal_lat, goal_lon]
%
% MATLAB -> Jetson route:
%
%   [request_id, N, lat1, lon1, ..., latN, lonN]
%
% VISUALIZATION
% -------------
% A two-panel figure is generated:
%
%   Left  : Binary/grid map
%           - exact initial DAGA path
%           - rerouted DAGA path
%           - original start
%           - current robot position
%           - unchanged goal
%           - temporary obstacle region and centre
%
%   Right : Raw satellite map
%           - exact initial GPS path
%           - rerouted GPS path
%           - original start GPS
%           - current robot GPS
%           - unchanged goal GPS
%           - temporary obstacle centre/radius
%
% The comparison figure is also saved at 300 dpi.

clc;

%% ======================== USER SETTINGS ================================
% Edit daga_runtime_settings.m only. The initial mission and reroute server
% therefore always use the same map and ROS-network settings.
rt = daga_runtime_settings();
JETSON_IP = rt.jetsonIp;
LAPTOP_IP = rt.laptopIp;
ROS_MASTER = ['http://' JETSON_IP ':11311'];
MAP_ID = rt.mapId;

% Keep all generated files grouped by map.
projectRoot = fileparts(mfilename('fullpath'));
MAP_OUTPUT_DIR = fullfile(projectRoot,'outputs',sprintf('Map%d',MAP_ID));
if ~exist(MAP_OUTPUT_DIR,'dir')
    mkdir(MAP_OUTPUT_DIR);
end

% Visualization
VISUALIZE_COMPARISON = true;
SAVE_COMPARISON_FIGURE = true;
COMPARISON_FIGURE_DIR = fullfile(MAP_OUTPUT_DIR,'reroute_visualizations');

% ----------------------------------------------------------------------
% OPTIONAL MANUAL SOFTWARE TEST MODE
% ----------------------------------------------------------------------
% false = production behavior. A temporary obstacle is inserted only when
%         an 8-value ROS request contains obstacle GPS information.
%
% true  = if a 5-value request is received, MATLAB inserts the following
%         artificial grid obstacle. Useful for software-only testing.
%
MANUAL_TEST_OBSTACLE = logical(rt.manualTestObstacle);
TEST_OBSTACLE_RADIUS_M = rt.manualTestObstacleRadiusM;

% Preserve the same manual test cells/current-GPS examples from the
% user-provided v2 server, but select the correct one automatically by map.
switch MAP_ID
    case 1
        TEST_OBSTACLE_RC = [25 28];
        MANUAL_CURRENT_GPS = [23.876970 90.320547];
    case 2
        TEST_OBSTACLE_RC = [24 28];
        MANUAL_CURRENT_GPS = [23.878456 90.321518];
    case 3
        TEST_OBSTACLE_RC = [26 23];
        MANUAL_CURRENT_GPS = [23.879472 90.321402];
    otherwise
        error('MAP_ID must be 1, 2, or 3.');
end

%% ======================== MAP / CALIBRATION ============================

cfg = daga_map_config(MAP_ID);
Gstatic = daga_load_binary_map(cfg);
cal = daga_compute_calibration(cfg);
fprintf('Output folder             : %s\n',MAP_OUTPUT_DIR);

% Obstacle clearance (2026-12-17). DAGA_plan.m itself keeps every leg of each
% reroute at least clearanceM from the walls AND from the temporary obstacle
% (a circle at its GPS position with its radius), from the route line. Same
% setting as the initial mission: rt.routeClearanceM in daga_runtime_settings.m
% (or rt.robotDiameterM + rt.robotBodyGapM). Default 0.762 m (2.5 ft).
[clearanceM,clearanceSource,replaySuffix] = daga_route_clearance_setting(rt);
fprintf('Route clearance           : %.3f m (%.2f ft) from the route line, %s\n', ...
    clearanceM,clearanceM/0.3048,clearanceSource);

if SAVE_COMPARISON_FIGURE && ~exist(COMPARISON_FIGURE_DIR,'dir')
    mkdir(COMPARISON_FIGURE_DIR);
end

%% ==================== LOAD EXACT INITIAL MISSION PATH ==================

initialPathFile = fullfile(MAP_OUTPUT_DIR, sprintf( ...
    'Map%d_DAGA_initial_path.mat', ...
    MAP_ID));

if ~isfile(initialPathFile)
    error([ ...
        'Initial path file not found: %s\n' ...
        'Run DAGA_initial_mission_ros.m first for Map %d. ' ...
        'The rerouting server intentionally does NOT regenerate the ' ...
        'initial DAGA path because the planner is stochastic.'], ...
        initialPathFile,MAP_ID);
end

Sinitial = load(initialPathFile);

if ~isfield(Sinitial,'initialPathRC')
    error('%s does not contain initialPathRC.',initialPathFile);
end

initialPathRC = double(Sinitial.initialPathRC);

if size(initialPathRC,2) ~= 2
    error('initialPathRC must be an N-by-2 [row,column] array.');
end

% Use the GPS coordinates saved at original mission generation whenever
% possible. This guarantees that the satellite overlay represents the
% exact mission sent to the robot.
if isfield(Sinitial,'initialLat') && isfield(Sinitial,'initialLon')
    initialLat = double(Sinitial.initialLat(:));
    initialLon = double(Sinitial.initialLon(:));
else
    [initialLat,initialLon] = ...
        daga_grid_to_gps_fixed(initialPathRC,cfg,cal);
end

% Basic consistency checks.
if isfield(Sinitial,'initialMapId') && Sinitial.initialMapId ~= MAP_ID
    error('Saved initial path belongs to Map %d, not Map %d.', ...
        Sinitial.initialMapId,MAP_ID);
end

if ~isfield(Sinitial,'initialStartRC') || ~isfield(Sinitial,'initialGoalRC')
    error(['%s does not contain the interactively selected initialStartRC/' ...
           'initialGoalRC. Re-run DAGA_initial_mission_ros.m with this v2.2 build.'], ...
        initialPathFile);
end

initialStartRC = round(double(Sinitial.initialStartRC(:)'));
selectedGoalRC = round(double(Sinitial.initialGoalRC(:)'));

% The selected goal GPS is derived from the same fixed map calibration.
[selectedGoalLat,selectedGoalLon] = ...
    daga_grid_to_gps_fixed(selectedGoalRC,cfg,cal);
selectedGoalLat = selectedGoalLat(1);
selectedGoalLon = selectedGoalLon(1);

fprintf('Loaded exact initial path : %s\n',initialPathFile);
fprintf('Initial path waypoints    : %d\n',size(initialPathRC,1));
fprintf('Selected initial start    : [%d,%d]\n',initialStartRC(1),initialStartRC(2));
fprintf('Selected final goal       : [%d,%d]\n',selectedGoalRC(1),selectedGoalRC(2));

if MANUAL_TEST_OBSTACLE
    fprintf('Manual test obstacle RC   : [%d,%d], radius %.2f m\n', ...
        TEST_OBSTACLE_RC(1),TEST_OBSTACLE_RC(2),TEST_OBSTACLE_RADIUS_M);
    fprintf('\nManual reroute command for this selected goal:\n');
    fprintf(['rostopic pub -1 /daga/reroute/request std_msgs/Float64MultiArray ' ...
        '"data: [9001, %.10f, %.10f, %.10f, %.10f]"\n\n'], ...
        MANUAL_CURRENT_GPS(1),MANUAL_CURRENT_GPS(2), ...
        selectedGoalLat,selectedGoalLon);
end

%% ======================== RAW SATELLITE MAP ============================

[rawImageFile,imageBounds] = getRawSatelliteSettings(cfg,MAP_ID);

if isfile(rawImageFile)
    fprintf('Raw satellite image      : %s\n',rawImageFile);
else
    warning(['Raw satellite image not found: %s. Grid comparison will ' ...
             'still be shown, but the satellite panel will display a ' ...
             'missing-image notice.'],rawImageFile);
end

%% ======================== ROS CONNECTION ===============================

try
    rosshutdown;
catch
end

fprintf('Connecting MATLAB to ROS master %s\n',ROS_MASTER);

try
    rosinit(ROS_MASTER,'NodeHost',LAPTOP_IP);
catch
    rosinit(ROS_MASTER);
end

routePub = rospublisher( ...
    '/daga/reroute/route', ...
    'std_msgs/Float64MultiArray', ...
    'DataFormat','struct');

statusPub = rospublisher( ...
    '/daga/reroute/matlab_status', ...
    'std_msgs/String', ...
    'DataFormat','struct');

reqSub = rossubscriber( ...
    '/daga/reroute/request', ...
    'std_msgs/Float64MultiArray', ...
    @requestCB, ...
    'DataFormat','struct'); %#ok<NASGU>

sendStatus(statusPub,'MATLAB_DAGA_READY');

fprintf(['DAGA ROS reroute server ready.\n' ...
         'Map                      : %d\n' ...
         'Yaw                      : %.3f deg\n' ...
         'Scale                    : %.6f\n' ...
         'Comparison visualization : %s\n' ...
         'Manual test obstacle     : %s\n' ...
         'Route clearance          : %.3f m\n'], ...
    MAP_ID,cal.yawDeg,cal.scaleFactor, ...
    string(VISUALIZE_COMPARISON), ...
    string(MANUAL_TEST_OBSTACLE), ...
    clearanceM);

while true
    pause(1);
end

%% ======================== REQUEST CALLBACK =============================

    function requestCB(~,msg)

        requestTimer = tic;   % timing only: request received -> route published

        d = double(msg.Data(:));

        if numel(d) < 5
            warning('Invalid reroute request: at least 5 values are required.');
            return;
        end

        requestId = round(d(1));

        currentLat = d(2);
        currentLon = d(3);

        requestedGoalLat = d(4);
        requestedGoalLon = d(5);

        %% -------- Current RTK-GPS -> current DAGA start ----------------

        rcF = daga_gps_to_grid_fixed( ...
            currentLat,currentLon,cfg,cal);

        startRC = round(rcF);

        startRC(1) = min(max(startRC(1),1),cfg.gridSize);
        startRC(2) = min(max(startRC(2),1),cfg.gridSize);

        startRC = snapToNearestFree( ...
            startRC,Gstatic,cfg.snapSearchRadiusCells);

        % Preserve the goal selected interactively for the initial mission.
        goalRC = selectedGoalRC;

        fprintf('\n====================================================\n');
        fprintf('REROUTE REQUEST %d\n',requestId);
        fprintf('Current GPS             : %.10f, %.10f\n', ...
            currentLat,currentLon);
        fprintf('Current grid            : [%d,%d]\n', ...
            startRC(1),startRC(2));
        fprintf('Original goal grid      : [%d,%d]\n', ...
            goalRC(1),goalRC(2));

        %% -------- Verify requested goal --------------------------------

        goalMismatch = gpsDistanceLocal( ...
            selectedGoalLat,selectedGoalLon, ...
            requestedGoalLat,requestedGoalLon);

        if goalMismatch > 1.0
            warning(['Requested goal differs from the interactively selected ' ...
                     'mission goal by %.2f m. The selected mission goal is used.'], ...
                     goalMismatch);
        end

        %% -------- Runtime occupancy map + temporary obstacle -----------

        Gplan = Gstatic;

        obsRC = [];
        obsLat = NaN;
        obsLon = NaN;
        obsRadius = NaN;

        obstacleSource = "none";

        if numel(d) >= 8 && ...
                isfinite(d(6)) && isfinite(d(7)) && isfinite(d(8))

            % Normal production/test request with obstacle GPS supplied.
            obsLat = d(6);
            obsLon = d(7);
            obsRadius = max(d(8),0.25);
            obstacleSource = "ROS request";

            [Gplan,obsRC] = daga_mark_dynamic_obstacle( ...
                Gstatic, ...
                obsLat, ...
                obsLon, ...
                obsRadius, ...
                cfg, ...
                cal, ...
                startRC, ...
                goalRC);

        elseif MANUAL_TEST_OBSTACLE

            % Software-only test: use a manually selected grid obstacle.
            testRC = round(TEST_OBSTACLE_RC(:)');

            if numel(testRC) ~= 2
                error('TEST_OBSTACLE_RC must be [row column].');
            end

            testRC(1) = min(max(testRC(1),1),cfg.gridSize);
            testRC(2) = min(max(testRC(2),1),cfg.gridSize);

            [testLat,testLon] = ...
                daga_grid_to_gps_fixed(testRC,cfg,cal);

            obsLat = testLat(1);
            obsLon = testLon(1);
            obsRadius = max(TEST_OBSTACLE_RADIUS_M,0.25);
            obstacleSource = "manual test grid";

            [Gplan,obsRC] = daga_mark_dynamic_obstacle( ...
                Gstatic, ...
                obsLat, ...
                obsLon, ...
                obsRadius, ...
                cfg, ...
                cal, ...
                startRC, ...
                goalRC);

        else

            warning(['No dynamic obstacle supplied. Replanning uses only ' ...
                     'the static map. The same blocked route may therefore ' ...
                     'be selected again.']);
        end

        if ~isempty(obsRC)
            fprintf('Obstacle source          : %s\n',obstacleSource);
            fprintf('Obstacle GPS   : %.10f, %.10f\n', ...
                obsLat,obsLon);
            fprintf('Obstacle grid  : [%d,%d]\n', ...
                obsRC(1),obsRC(2));
            fprintf('Obstacle radius          : %.2f m\n',obsRadius);
        end

        %% -------- DAGA rerouting: CURRENT position -> SAME goal --------

        sendStatus(statusPub,sprintf('PLANNING_%d',requestId));

        try

            plannerOpts = struct();
            % Each clearance keeps its own replay memory (e.g. _clear076cm).
            plannerOpts.replayFile = fullfile(MAP_OUTPUT_DIR, sprintf( ...
                'experience_replay_map%d_%d%s.mat', MAP_ID, cfg.gridSize, ...
                replaySuffix));
            plannerOpts.ants = 30;
            plannerOpts.acoIterations = 100;

            % Clearance: measured to the static walls (Gstatic) and to the
            % temporary obstacle as a circle; its blocked cells in Gplan are
            % never entered either.
            plannerOpts.clearanceM = clearanceM;
            plannerOpts.cellSizeM = cfg.rho;
            plannerOpts.clearanceGrid = Gstatic;
            if ~isempty(obsRC) && isfinite(obsLat) && isfinite(obsLon)
                obsRCf = daga_gps_to_grid_fixed(obsLat,obsLon,cfg,cal);
                plannerOpts.obstacleCircles = [obsRCf(1) obsRCf(2) obsRadius];
            end

            % Replay warm start (2026-12-22): only with rt.replayWarmStart = true.
            % The memory file is then read but not written, so a detour round a
            % temporary obstacle is not handed to later missions.
            if isfield(rt,'replayWarmStart') && isequal(rt.replayWarmStart,true)
                plannerOpts.replayWarmStart = true;
                plannerOpts.replaySave = false;
                fprintf('REPLAY WARM START        : ON (memory file read, not written)\n');
            else
                fprintf('REPLAY WARM START        : OFF\n');
            end

            planCallTimer = tic;   % timing only: whole DAGA_plan call
            [reroutePathRC,info] = DAGA_plan( ...
                Gplan,startRC,goalRC,plannerOpts);
            planCallSec = toc(planCallTimer);

        catch ME

            if strcmp(ME.identifier,'DAGA:noSafeRoute')
                warning(['NO SAFE ROUTE for request %d: no route from [%d,%d] to ' ...
                         '[%d,%d] keeps %.3f m from the walls and the obstacle. ' ...
                         'No route is sent.'], ...
                    requestId,startRC(1),startRC(2),goalRC(1),goalRC(2),clearanceM);
                sendStatus(statusPub,sprintf('FAILED_%d_NO_SAFE_ROUTE',requestId));
                return;
            end

            warning('DAGA failed for request %d: %s', ...
                requestId,ME.message);

            sendStatus(statusPub,sprintf('FAILED_%d',requestId));
            return;
        end

        if isempty(reroutePathRC)

            warning('DAGA returned an empty path for request %d.',requestId);

            sendStatus( ...
                statusPub, ...
                sprintf('FAILED_%d_EMPTY_PATH',requestId));

            return;
        end

        % DAGA's route is the final route (no clean-up step after DAGA).
        clr = info.clearance;
        fprintf('Route clearance check    : setting %.3f m, legs %s m, smallest %.3f m\n', ...
            clr.settingM,mat2str(round(clr.legGapM(:)'*1000)/1000), ...
            clr.smallestGapOutsideExceptionM);
        if ~isempty(clr.exceptionLegs)
            fprintf(['Start/goal exception     : legs %s leave/enter a start or goal ' ...
                     'cell that is closer than the setting\n'],mat2str(clr.exceptionLegs(:)'));
        end
        if ~clr.ok
            warning('Reroute %d breaks the %.3f m clearance. No route is sent.', ...
                requestId,clearanceM);
            sendStatus(statusPub,sprintf('FAILED_%d_CLEARANCE',requestId));
            return;
        end

        fprintf('DAGA replanning time     : %.3f s\n',info.runtimeSec);
        fprintf('REPLANNING TIME          : %.3f s (whole DAGA_plan call; planner core %.3f s)\n', ...
            planCallSec,info.runtimeSec);
        fprintf('Rerouted grid waypoints  : %d\n',size(reroutePathRC,1));

        %% -------- Rerouted grid path -> GPS ----------------------------

        [rerouteLat,rerouteLon,eastM,northM] = ...
            daga_grid_to_gps_fixed(reroutePathRC,cfg,cal);

        rerouteLat = rerouteLat(:);
        rerouteLon = rerouteLon(:);

        N = numel(rerouteLat);

        %% -------- Publish rerouted GPS mission FIRST -------------------
        % The rover waits in HOLD for this route, so it is sent before the
        % CSV/MAT save and the comparison figure (both follow below).

        payload = zeros(2 + 2*N,1);

        payload(1) = requestId;
        payload(2) = N;

        kk = 3;

        for i = 1:N
            payload(kk)   = rerouteLat(i);
            payload(kk+1) = rerouteLon(i);
            kk = kk + 2;
        end

        out = rosmessage(routePub);
        out.Data = payload;

        send(routePub,out);
        requestToRouteSec = toc(requestTimer);

        sendStatus( ...
            statusPub, ...
            sprintf('ROUTE_READY_%d_N_%d',requestId,N));

        fprintf('GPS route published      : %d waypoints\n',N);
        fprintf('Topic                    : /daga/reroute/route\n');
        fprintf('REQUEST -> ROUTE SENT    : %.3f s total (DAGA %.3f s + other %.3f s)\n', ...
            requestToRouteSec,planCallSec,requestToRouteSec-planCallSec);

        postRouteTimer = tic;   % timing only: save + figure after the route was sent

        %% -------- Save reroute data for experiment traceability --------

        saveRerouteData( ...
            MAP_OUTPUT_DIR, ...
            MAP_ID, ...
            requestId, ...
            reroutePathRC, ...
            rerouteLat, ...
            rerouteLon, ...
            eastM, ...
            northM, ...
            currentLat, ...
            currentLon, ...
            startRC, ...
            goalRC, ...
            obsRC, ...
            obsLat, ...
            obsLon, ...
            obsRadius, ...
            info);

        %% -------- Initial vs reroute comparison ------------------------

        if VISUALIZE_COMPARISON

            plotInitialVsRerouteComparison( ...
                Gstatic, ...
                Gplan, ...
                initialPathRC, ...
                initialLat, ...
                initialLon, ...
                reroutePathRC, ...
                rerouteLat, ...
                rerouteLon, ...
                initialStartRC, ...
                startRC, ...
                goalRC, ...
                currentLat, ...
                currentLon, ...
                obsRC, ...
                obsLat, ...
                obsLon, ...
                obsRadius, ...
                cfg, ...
                requestId, ...
                info.runtimeSec, ...
                rawImageFile, ...
                imageBounds, ...
                SAVE_COMPARISON_FIGURE, ...
                COMPARISON_FIGURE_DIR);
        end

        fprintf('SAVE + FIGURE TIME       : %.3f s (done after the route was sent)\n', ...
            toc(postRouteTimer));
        fprintf('====================================================\n');
    end
end

%% ======================================================================
% LOCAL FUNCTIONS
% =======================================================================

function rc = snapToNearestFree(rc0,G,maxR)
% SNAP TO NEAREST FREE CELL
% Occupancy convention: G=0 free, G=1 obstacle.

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

error('No nearby free cell found for the current robot position.');
end


function sendStatus(pub,text)
% Publish MATLAB rerouting status.

m = rosmessage(pub);
m.Data = char(text);
send(pub,m);
end


function d = gpsDistanceLocal(lat0,lon0,lat1,lon1)
% Approximate local WGS84 distance in metres.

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


function [rawImageFile,imageBounds] = getRawSatelliteSettings(cfg,mapId)
% Prefer settings in daga_map_config.m if they exist.
% Otherwise use the raw-image filenames and image bounds already used by
% the DAGA satellite-overlay scripts.
%
% imageBounds = [northLat, southLat, westLon, eastLon].

if isfield(cfg,'rawImageFile') && ~isempty(cfg.rawImageFile)
    rawImageFile = char(cfg.rawImageFile);
else
    rawFiles = { ...
        'map1_raw.png', ...
        'map2_raw.png', ...
        'map3_raw.png'};

    rawImageFile = rawFiles{mapId};
end

if isfield(cfg,'imageBounds') && numel(cfg.imageBounds) == 4

    imageBounds = double(cfg.imageBounds(:)');

else

    allBounds = [ ...
        23.877211111111, 23.876758333333, 90.320283333333, 90.320777777778; ...
        23.878627777778, 23.878163888889, 90.321238888889, 90.321722222222; ...
        23.879725000000, 23.879269444444, 90.321194444444, 90.321683333333];

    imageBounds = allBounds(mapId,:);
end
end


function saveRerouteData( ...
    outputDir,mapId,requestId,pathRC,lat,lon,eastM,northM, ...
    currentLat,currentLon,startRC,goalRC, ...
    obsRC,obsLat,obsLon,obsRadius,info)
% Save each reroute as CSV + MAT for experiment traceability.

N = size(pathRC,1);

rerouteCsv = fullfile(outputDir, sprintf( ...
    'Map%d_DAGA_Reroute_Request_%04d.csv', ...
    mapId,requestId));

T = table( ...
    (1:N)', ...
    pathRC(:,1), ...
    pathRC(:,2), ...
    eastM(:), ...
    northM(:), ...
    lat(:), ...
    lon(:), ...
    'VariableNames',{ ...
        'Waypoint', ...
        'GridRow', ...
        'GridColumn', ...
        'East_m', ...
        'North_m', ...
        'Latitude_deg', ...
        'Longitude_deg'});

writetable(T,rerouteCsv);

rerouteMat = fullfile(outputDir, sprintf( ...
    'Map%d_DAGA_Reroute_Request_%04d.mat', ...
    mapId,requestId));

reroutePathRC = pathRC; %#ok<NASGU>
rerouteLat = lat; %#ok<NASGU>
rerouteLon = lon; %#ok<NASGU>

save( ...
    rerouteMat, ...
    'reroutePathRC', ...
    'rerouteLat', ...
    'rerouteLon', ...
    'currentLat', ...
    'currentLon', ...
    'startRC', ...
    'goalRC', ...
    'obsRC', ...
    'obsLat', ...
    'obsLon', ...
    'obsRadius', ...
    'info');

fprintf('Reroute CSV saved        : %s\n',rerouteCsv);
fprintf('Reroute MAT saved        : %s\n',rerouteMat);
end


function plotInitialVsRerouteComparison( ...
    Gstatic,Gplan, ...
    initialPathRC,initialLat,initialLon, ...
    reroutePathRC,rerouteLat,rerouteLon, ...
    originalStartRC,currentStartRC,goalRC, ...
    currentLat,currentLon, ...
    obsRC,obsLat,obsLon,obsRadius, ...
    cfg,requestId,planningTimeSec, ...
    rawImageFile,imageBounds,saveFigure,figureDir)
% PLOT INITIAL VS REROUTE COMPARISON
%
% Left panel  : binary/grid map
% Right panel : raw satellite map

[nr,nc] = size(Gstatic);
rho = cfg.rho;

%% ---------------- Grid coordinates ------------------------------------

initX = (initialPathRC(:,2)-1)*rho;
initY = (nr-initialPathRC(:,1))*rho;

rerX = (reroutePathRC(:,2)-1)*rho;
rerY = (nr-reroutePathRC(:,1))*rho;

origStartX = (originalStartRC(2)-1)*rho;
origStartY = (nr-originalStartRC(1))*rho;

currStartX = (currentStartRC(2)-1)*rho;
currStartY = (nr-currentStartRC(1))*rho;

goalX = (goalRC(2)-1)*rho;
goalY = (nr-goalRC(1))*rho;

dynamicMask = (Gplan == 1) & (Gstatic == 0);
[dynRow,dynCol] = find(dynamicMask);

dynX = (dynCol-1)*rho;
dynY = (nr-dynRow)*rho;

if ~isempty(obsRC)
    obsX = (obsRC(2)-1)*rho;
    obsY = (nr-obsRC(1))*rho;
else
    obsX = NaN;
    obsY = NaN;
end

%% ---------------- Geographic reference points -------------------------

[origStartLat,origStartLon] = ...
    daga_grid_to_gps_fixed(originalStartRC,cfg,daga_compute_calibration(cfg));
origStartLat = origStartLat(1);
origStartLon = origStartLon(1);

[goalLat,goalLon] = ...
    daga_grid_to_gps_fixed(goalRC,cfg,daga_compute_calibration(cfg));
goalLat = goalLat(1);
goalLon = goalLon(1);

%% ---------------- Figure ----------------------------------------------

fig = figure( ...
    'Name',sprintf('Initial vs Reroute - Request %d',requestId), ...
    'NumberTitle','off', ...
    'Color','w', ...
    'Position',[80 80 1500 650]);

tl = tiledlayout(fig,1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% ===================== LEFT: BINARY / GRID MAP ========================

ax1 = nexttile(tl,1);

mapDisplay = flipud(1-Gstatic);

imagesc( ...
    ax1, ...
    (0:nc-1)*rho, ...
    (0:nr-1)*rho, ...
    mapDisplay);

set(ax1,'YDir','normal');
colormap(ax1,gray(256));

axis(ax1,'equal');
axis(ax1,'tight');

hold(ax1,'on');
grid(ax1,'on');
box(ax1,'on');

% Temporary obstacle region first so paths stay visually dominant.
if ~isempty(dynX)
    hDyn = scatter( ...
        ax1,dynX,dynY,75, ...
        'm','s','filled', ...
        'DisplayName','Obstacle region');
else
    hDyn = gobjects(0);
end

hInit = plot( ...
    ax1,initX,initY, ...
    'b--o', ...
    'LineWidth',2.0, ...
    'MarkerSize',3.5, ...
    'DisplayName','Initial DAGA path');

hRer = plot( ...
    ax1,rerX,rerY, ...
    'r-o', ...
    'LineWidth',2.5, ...
    'MarkerSize',4, ...
    'MarkerFaceColor','r', ...
    'DisplayName','Rerouted DAGA path');

hOrig = plot( ...
    ax1,origStartX,origStartY, ...
    'go', ...
    'MarkerSize',10, ...
    'MarkerFaceColor','g', ...
    'LineWidth',1.5, ...
    'DisplayName','Original start');

hCurr = plot( ...
    ax1,currStartX,currStartY, ...
    'co', ...
    'MarkerSize',11, ...
    'MarkerFaceColor','c', ...
    'LineWidth',1.5, ...
    'DisplayName','Current robot position');

hGoal = plot( ...
    ax1,goalX,goalY, ...
    'ys', ...
    'MarkerSize',11, ...
    'MarkerFaceColor','y', ...
    'MarkerEdgeColor','k', ...
    'LineWidth',1.5, ...
    'DisplayName','Original goal');

if ~isempty(obsRC)
    hObs = plot( ...
        ax1,obsX,obsY, ...
        'kx', ...
        'MarkerSize',14, ...
        'LineWidth',2.5, ...
        'DisplayName','Obstacle centre');
else
    hObs = gobjects(0);
end

xlabel(ax1,'Map X (m)');
ylabel(ax1,'Map Y (m)');
title(ax1,'Binary / Grid Map');

xlim(ax1,[-0.5*rho,(nc-0.5)*rho]);
ylim(ax1,[-0.5*rho,(nr-0.5)*rho]);

handles1 = [hDyn;hInit;hRer;hOrig;hCurr;hGoal;hObs];
handles1 = handles1(isgraphics(handles1));

legend(ax1,handles1,'Location','best');

%% ===================== RIGHT: RAW SATELLITE MAP =======================

ax2 = nexttile(tl,2);

northLat = imageBounds(1);
southLat = imageBounds(2);
westLon  = imageBounds(3);
eastLon  = imageBounds(4);

if isfile(rawImageFile)

    rawImage = imread(rawImageFile);

    imagesc( ...
        ax2, ...
        [westLon eastLon], ...
        [southLat northLat], ...
        flipud(rawImage));

    set(ax2,'YDir','normal');

else

    axis(ax2,[westLon eastLon southLat northLat]);
    set(ax2,'YDir','normal');

    text( ...
        ax2, ...
        mean([westLon eastLon]), ...
        mean([southLat northLat]), ...
        sprintf('Raw satellite image not found:\n%s',rawImageFile), ...
        'HorizontalAlignment','center', ...
        'FontWeight','bold');
end

hold(ax2,'on');
grid(ax2,'on');
box(ax2,'on');

hInit2 = plot( ...
    ax2,initialLon,initialLat, ...
    'b--o', ...
    'LineWidth',2.0, ...
    'MarkerSize',3.5, ...
    'DisplayName','Initial DAGA path');

hRer2 = plot( ...
    ax2,rerouteLon,rerouteLat, ...
    'r-o', ...
    'LineWidth',2.5, ...
    'MarkerSize',4, ...
    'MarkerFaceColor','r', ...
    'DisplayName','Rerouted DAGA path');

hOrig2 = plot( ...
    ax2,origStartLon,origStartLat, ...
    'go', ...
    'MarkerSize',10, ...
    'MarkerFaceColor','g', ...
    'LineWidth',1.5, ...
    'DisplayName','Original start');

hCurr2 = plot( ...
    ax2,currentLon,currentLat, ...
    'co', ...
    'MarkerSize',11, ...
    'MarkerFaceColor','c', ...
    'LineWidth',1.5, ...
    'DisplayName','Current robot position');

hGoal2 = plot( ...
    ax2,goalLon,goalLat, ...
    'ys', ...
    'MarkerSize',11, ...
    'MarkerFaceColor','y', ...
    'MarkerEdgeColor','k', ...
    'LineWidth',1.5, ...
    'DisplayName','Original goal');

if ~isempty(obsRC) && isfinite(obsLat) && isfinite(obsLon)

    hObs2 = plot( ...
        ax2,obsLon,obsLat, ...
        'kx', ...
        'MarkerSize',14, ...
        'LineWidth',2.5, ...
        'DisplayName','Obstacle centre');

    if isfinite(obsRadius) && obsRadius > 0
        [circleLat,circleLon] = ...
            localCircleGPS(obsLat,obsLon,obsRadius);

        plot( ...
            ax2,circleLon,circleLat, ...
            'm--', ...
            'LineWidth',1.6, ...
            'HandleVisibility','off');
    end

else

    hObs2 = gobjects(0);
end

xlabel(ax2,'Longitude (deg)');
ylabel(ax2,'Latitude (deg)');
title(ax2,'Raw Satellite Map');

xlim(ax2,[westLon eastLon]);
ylim(ax2,[southLat northLat]);

handles2 = [hInit2;hRer2;hOrig2;hCurr2;hGoal2;hObs2];
handles2 = handles2(isgraphics(handles2));

legend(ax2,handles2,'Location','best');

%% ---------------- Overall title ---------------------------------------

sgtitle(tl,{ ...
    sprintf('DAGA Initial Mission vs Event-Triggered Rerouting - Request %d', ...
        requestId), ...
    sprintf('Replanning time = %.3f s, reroute waypoints = %d', ...
        planningTimeSec,size(reroutePathRC,1))}, ...
    'FontWeight','bold');

%% ---------------- Save -------------------------------------------------

if saveFigure

    figureFile = fullfile( ...
        figureDir, ...
        sprintf('Map%d_Initial_vs_Reroute_Request_%04d.png', ...
            cfg.mapId,requestId));

    try
        exportgraphics(fig,figureFile,'Resolution',300);
    catch
        print(fig,figureFile,'-dpng','-r300');
    end

    fprintf('Comparison figure saved  : %s\n',figureFile);
end

drawnow;
end


function [latCircle,lonCircle] = localCircleGPS(lat0,lon0,radiusM)
% Convert a local circular obstacle radius to approximate WGS84 points.

theta = linspace(0,2*pi,100);

eastM = radiusM*cos(theta);
northM = radiusM*sin(theta);

a = 6378137.0;
f = 1/298.257223563;
e2 = f*(2-f);

lat0r = deg2rad(lat0);
ss = sin(lat0r);

Nphi = a/sqrt(1-e2*ss^2);
Mphi = a*(1-e2)/(1-e2*ss^2)^(3/2);

latCircle = lat0 + rad2deg(northM./Mphi);
lonCircle = lon0 + rad2deg(eastM./(Nphi*cos(lat0r)));
end
