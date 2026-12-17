function test_daga_route_clearance(nRuns)
% TEST_DAGA_ROUTE_CLEARANCE  Check DAGA_plan.m's obstacle clearance in MATLAB.
% No ROS needed. Nothing is sent to the robot and no experience-replay file
% is read or written.
%
%   test_daga_route_clearance       % 2 DAGA runs on the current map
%   test_daga_route_clearance(5)    % 5 runs
%
% Part 1  small made-up grids: corridor with a block, a door too narrow
%         for the clearance, a wider door, start beside a wall, clearance 0
%         refused, robot-diameter setting, daga_cell_clearance = DAGA's own
%         usable cells.
% Part 2  the real DAGA_plan.m on the map of rt.mapId, calibration start
%         cell -> calibration goal cell, with the clearance set in
%         daga_runtime_settings.m (rt.routeClearanceM etc.).
% Part 3  a reroute: a 1 m temporary obstacle halfway along the Part-2
%         route, the rover about 5 m before it.
%
% Every leg is measured here again by a separate, slow method (points every
% 5 mm along the leg), not by DAGA's own check.

if nargin<1, nRuns = 2; end
nFail = 0;

fprintf('\n===== PART 1: small grids =====\n');
o = struct('ants',10,'acoIterations',30,'rngSeed',1);

% Corridor 9 m wide (rows 2-10 of a 30 x 30 grid) with a 3 x 3 m block.
G = ones(30); G(2:10,:) = 0; G(5:7,14:16) = 1;
for clr = [0.3048 0.762 1.5]
    o.clearanceM = clr;
    [p,info] = DAGA_plan(G,[6 2],[6 29],o);
    gaps = legGaps(p,G,zeros(0,3),1);
    nFail = nFail + check(all(gaps >= clr-0.005) && info.clearance.ok, ...
        sprintf('corridor + block, clearance %.3f m: smallest leg gap %.3f m', clr, min(gaps)));
end

% Door in a wall: 1 m door too narrow for 2.5 ft, 3 m door wide enough.
G = zeros(11); G(:,6) = 1; G(6,6) = 0;
o.clearanceM = 0.762;
nFail = nFail + check(raisesId(@() DAGA_plan(G,[6 2],[6 10],o),'DAGA:noSafeRoute'), ...
    '1 m door, 2.5 ft: DAGA stops with DAGA:noSafeRoute');
G(5:7,6) = 0;
[p,info] = DAGA_plan(G,[6 2],[6 10],o);
gaps = legGaps(p,G,zeros(0,3),1);
nFail = nFail + check(all(gaps >= 0.762-0.005) && info.clearance.ok, ...
    sprintf('3 m door, 2.5 ft: smallest leg gap %.3f m', min(gaps)));

% Start right beside a wall: it may leave by the shortest way only.
G = zeros(10); G(:,1) = 1;
[p,info] = DAGA_plan(G,[5 2],[5 9],o);
gaps = legGaps(p,G,zeros(0,3),1);
okRest = all(gaps(setdiff(1:numel(gaps),info.clearance.exceptionLegs)) >= 0.762-0.005);
nFail = nFail + check(isequal(info.clearance.exceptionCells,[5 2]) && okRest, ...
    'start beside a wall: only its own leg is closer, the rest keeps 2.5 ft');

% Clearance 0 is refused; the robot-size setting works.
G = ones(30); G(2:10,:) = 0;
nFail = nFail + check(raisesId(@() DAGA_plan(G,[6 2],[6 29], ...
    struct('clearanceM',0)),'DAGA:badClearance'), 'clearance 0 is refused');
o2 = rmfield(o,'clearanceM'); o2.robotDiameterM = 0.85; o2.bodyGapM = 0.3048;
[~,info] = DAGA_plan(G,[6 2],[6 29],o2);
nFail = nFail + check(abs(info.clearance.settingM - (0.425+0.3048)) < 1e-9, ...
    sprintf('robot 0.85 m + 1 ft body gap -> clearance %.4f m', info.clearance.settingM));

% Goal-click helper uses the same rule as DAGA.
G = ones(30); G(2:10,:) = 0; G(5:7,14:16) = 1;
for clr = [0.457 0.762 1.0 1.5]
    o.clearanceM = clr;
    [~,info] = DAGA_plan(G,[6 2],[6 29],o);
    exc = false(size(G));
    for k = 1:size(info.clearance.exceptionCells,1)
        exc(info.clearance.exceptionCells(k,1),info.clearance.exceptionCells(k,2)) = true;
    end
    u = daga_cell_clearance(G,clr,1);
    nFail = nFail + check(isequal(u, info.clearance.usableMask & ~exc), ...
        sprintf('daga_cell_clearance = DAGA usable cells at %.3f m (%d cells)', clr, nnz(u)));
end

fprintf('\n===== PART 2: DAGA_plan.m on the real map =====\n');
rt = daga_runtime_settings();
[clr,src] = daga_route_clearance_setting(rt);
cfg = daga_map_config(rt.mapId);
G = daga_load_binary_map(cfg);
s = cfg.refGridRC; g = cfg.goalGridRC;
fprintf('Map %d, [%d,%d] -> [%d,%d], clearance %.3f m (%.2f ft) from %s\n', ...
    rt.mapId, s, g, clr, clr/0.3048, src);
opts = struct('ants',30,'acoIterations',100,'clearanceM',clr,'cellSizeM',cfg.rho);
lastRoute = [];
for k = 1:nRuns
    opts.rngSeed = k;
    try
        [p,info] = DAGA_plan(G,s,g,opts);
    catch ME
        fprintf('  run %d: %s\n', k, ME.message);
        nFail = nFail + check(false, 'DAGA_plan finished');
        continue;
    end
    gaps = legGaps(p,G,zeros(0,3),cfg.rho);
    rest = setdiff(1:numel(gaps), info.clearance.exceptionLegs);
    nFail = nFail + check(all(gaps(rest) >= clr-0.005) && info.clearance.ok && ...
        isequal(p(1,:),s) && isequal(p(end,:),g), ...
        sprintf('run %d: %d waypoints, %.1f m, %.1f s, smallest leg gap %.3f m', ...
        k, size(p,1), info.pathLengthGrid*cfg.rho, info.runtimeSec, min(gaps(rest))));
    lastRoute = p;
end

fprintf('\n===== PART 3: reroute round a 1 m temporary obstacle =====\n');
if isempty(lastRoute)
    fprintf('  skipped (no route from Part 2)\n');
else
    [obs,rover] = pointsOnRoute(lastRoute,5/cfg.rho);
    roverRC = round(rover);
    if G(roverRC(1),roverRC(2)) ~= 0, roverRC = lastRoute(1,:); end
    circle = [obs 1.0];                         % [row col radiusM]
    Gplan = G;                                  % as daga_mark_dynamic_obstacle
    rc = round(obs); rCells = max(1,ceil(1.0/cfg.rho));
    for r = max(1,rc(1)-rCells):min(size(G,1),rc(1)+rCells)
        for c = max(1,rc(2)-rCells):min(size(G,2),rc(2)+rCells)
            if hypot(r-rc(1),c-rc(2)) <= rCells, Gplan(r,c) = 1; end
        end
    end
    Gplan(roverRC(1),roverRC(2)) = 0; Gplan(g(1),g(2)) = 0;
    ro = opts; ro.rngSeed = 1; ro.clearanceGrid = G; ro.obstacleCircles = circle;
    fprintf('Obstacle at [%.1f,%.1f], rover at [%d,%d]\n', obs, roverRC);
    try
        [p,info] = DAGA_plan(Gplan,roverRC,g,ro);
        gaps = legGaps(p,G,[circle(1:2) circle(3)/cfg.rho],cfg.rho);
        rest = setdiff(1:numel(gaps), info.clearance.exceptionLegs);
        nFail = nFail + check(all(gaps(rest) >= clr-0.005) && info.clearance.ok, ...
            sprintf('reroute: %d waypoints, %.1f m, smallest gap to walls and obstacle %.3f m', ...
            size(p,1), info.pathLengthGrid*cfg.rho, min(gaps(rest))));
    catch ME
        if strcmp(ME.identifier,'DAGA:noSafeRoute')
            fprintf('  [INFO] no route keeps %.3f m here: the server would send FAILED_<id>_NO_SAFE_ROUTE\n', clr);
        else
            rethrow(ME);
        end
    end
end

fprintf('\n');
if nFail == 0
    fprintf('ALL CHECKS PASSED\n');
else
    fprintf('%d CHECK(S) FAILED\n', nFail);
end
end

%% ------------------------------------------------------------------------
function bad = check(cond,text)
if cond
    fprintf('  [PASS] %s\n', text); bad = 0;
else
    fprintf('  [FAIL] %s\n', text); bad = 1;
end
end

function tf = raisesId(fn,id)
tf = false;
try
    fn();
catch ME
    tf = strcmp(ME.identifier,id);
end
end

function gaps = legGaps(p,G,circles,cellSizeM)
% Smallest distance, metres, from each leg to the obstacle squares of G and
% the circles [row col radiusCells], from points every 5 mm along the leg.
[orow,ocol] = find(G ~= 0);
gaps = inf(size(p,1)-1,1);
for k = 1:size(p,1)-1
    L = hypot(p(k+1,1)-p(k,1), p(k+1,2)-p(k,2));
    t = linspace(0,1,max(2,ceil(L*cellSizeM/0.005)+1))';
    pr = p(k,1) + t*(p(k+1,1)-p(k,1));
    pc = p(k,2) + t*(p(k+1,2)-p(k,2));
    near = find(abs(orow - mean(pr)) <= L/2 + 20 & abs(ocol - mean(pc)) <= L/2 + 20);
    d = inf;
    for j = near(:)'
        d = min(d, min(hypot(max(abs(pr-orow(j))-0.5,0), max(abs(pc-ocol(j))-0.5,0))));
    end
    for j = 1:size(circles,1)
        d = min(d, min(hypot(pr-circles(j,1), pc-circles(j,2)) - circles(j,3)));
    end
    gaps(k) = d*cellSizeM;
end
end

function [mid,before] = pointsOnRoute(p,backCells)
% Point halfway along the route, and the point backCells before it.
seg = hypot(diff(p(:,1)),diff(p(:,2)));
cum = [0; cumsum(seg)];
mid = pointAt(p,seg,cum,cum(end)/2);
before = pointAt(p,seg,cum,max(cum(end)/2 - backCells, 0));
end

function q = pointAt(p,seg,cum,sv)
k = find(cum <= sv, 1, 'last'); k = min(k, numel(seg));
f = (sv - cum(k)) / max(seg(k), eps);
q = p(k,:) + f*(p(k+1,:)-p(k,:));
end
