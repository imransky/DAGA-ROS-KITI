function [pathOut,info] = daga_finalize_route(pathRC,G,cfg,rt,info)
% DAGA_FINALIZE_ROUTE  Clean the finished DAGA route before it goes to KITI.
%
%   [pathRC,info] = daga_finalize_route(pathRC,G,cfg,rt,info)
%
% Runs AFTER DAGA_plan. It is not a planner: it only works on the waypoints
% DAGA has already chosen. DAGA_plan.m, the map G and all DAGA parameters stay
% exactly as they are, so published DAGA simulation results are not affected.
%
% Step 1  Corner cuts. DAGA's own Stage-1 rule does not allow a diagonal step
%         past an obstacle corner. Where the final route still has such a step
%         (gap 0 m), the free side cell is put in between, so the route goes
%         round the corner from cell centre to cell centre.
% Step 2  Extra waypoints. A waypoint is dropped when the straight line between
%         the waypoints around it keeps a gap of at least rt.routeMinGapM to
%         every obstacle cell (or the gap DAGA's own piece had there, if that
%         is smaller, but never less than half a cell).
%
% Start and goal never change. There is no margin added to the map.
%
% Inputs
%   pathRC : N x 2 [row,column], output of DAGA_plan
%   G      : the SAME grid that was given to DAGA_plan (0 free, 1 obstacle).
%            For a reroute this is Gplan, with the temporary obstacle in it.
%   cfg    : daga_map_config (cfg.rho = metres per cell)
%   rt     : daga_runtime_settings. Optional fields:
%              rt.routeCleanup  true (default) / false = route exactly as DAGA
%              rt.routeMinGapM  0.60 (default) = half KITI width 0.28 m + 1 ft
%   info   : output of DAGA_plan. Added here, and saved with the route:
%              info.rawPathRC     route exactly as DAGA_plan returned it
%              info.routeCleanup  numbers before / after
%            info.numberOfWaypoints and info.pathLengthGrid stay DAGA's own.

enabled = true;
if isfield(rt,'routeCleanup'), enabled = logical(rt.routeCleanup); end
minGapM = 0.60;
if isfield(rt,'routeMinGapM'), minGapM = double(rt.routeMinGapM); end

pathOut = pathRC;
info.rawPathRC = pathRC;

if ~enabled
    fprintf('ROUTE CLEANUP       : OFF (rt.routeCleanup = false)\n');
    return;
end

try
    halfCell = 0.5;                          % gap of a cell centre beside a wall
    minGap = max(halfCell,minGapM/cfg.rho);  % in cells
    [newPath,unfixed] = goRoundCorners(pathRC,G);
    newPath = dropExtraWaypoints(newPath,G,minGap,halfCell);
    if any(newPath(1,:)~=pathRC(1,:)) || any(newPath(end,:)~=pathRC(end,:))
        error('start or goal changed');
    end

    rep.minGapSettingM   = minGapM;
    rep.waypointsBefore  = size(pathRC,1);
    rep.waypointsAfter   = size(newPath,1);
    [rep.smallestGapBeforeM,rep.cornerTouchesBefore] = routeGap(pathRC,G,cfg.rho);
    [rep.smallestGapAfterM, rep.cornerTouchesAfter]  = routeGap(newPath,G,cfg.rho);
    rep.lengthBeforeM    = routeLength(pathRC)*cfg.rho;
    rep.lengthAfterM     = routeLength(newPath)*cfg.rho;
catch ME
    warning('Route cleanup failed (%s). The DAGA route is used unchanged.',ME.message);
    return;
end

pathOut = newPath;
info.routeCleanup = rep;

fprintf('ROUTE CLEANUP       : waypoints %d -> %d, corner touches %d -> %d\n', ...
    rep.waypointsBefore,rep.waypointsAfter, ...
    rep.cornerTouchesBefore,rep.cornerTouchesAfter);
fprintf('                      smallest gap %.2f -> %.2f m, length %.2f -> %.2f m\n', ...
    rep.smallestGapBeforeM,rep.smallestGapAfterM, ...
    rep.lengthBeforeM,rep.lengthAfterM);
if unfixed>0
    warning('%d corner touch(es) have no free side cell and stay as DAGA made them.',unfixed);
end
end

%% ============================ Helpers ==================================
function [out,unfixed] = goRoundCorners(p,G)
% Put the free side cell into every diagonal one-cell step past a corner.
out = p(1,:);
unfixed = 0;
for k = 1:size(p,1)-1
    a = p(k,:);
    b = p(k+1,:);
    if all(abs(b-a)==1)
        side1 = [b(1) a(2)];
        side2 = [a(1) b(2)];
        blocked1 = G(side1(1),side1(2))~=0;
        blocked2 = G(side2(1),side2(2))~=0;
        if blocked1 && blocked2
            unfixed = unfixed+1;
        elseif blocked2
            out = [out; side1]; %#ok<AGROW>
        elseif blocked1
            out = [out; side2]; %#ok<AGROW>
        end
    end
    out = [out; b]; %#ok<AGROW>
end
end

function out = dropExtraWaypoints(p,G,minGap,halfCell)
% From each kept waypoint go straight to the farthest waypoint that the gap
% rule allows; everything in between is dropped.
n = size(p,1);
pieceGap = inf(1,max(n-1,1));
for k = 1:n-1
    pieceGap(k) = legGap(p(k,:),p(k+1,:),G);
end
out = p(1,:);
i = 1;
while i<n
    j = n;
    while j>i+1
        need = max(halfCell,min(minGap,min(pieceGap(i:j-1))));
        if legGap(p(i,:),p(j,:),G)>=need-1e-6
            break;
        end
        j = j-1;
    end
    out = [out; p(j,:)]; %#ok<AGROW>
    i = j;
end
end

function g = legGap(a,b,G)
% Smallest distance, in cells, from the straight leg a-b to the obstacle cells
% (full 1 x 1 squares). 0 = touches a corner, -1 = runs through an obstacle.
[nr,nc] = size(G);
pad = 3;
r1 = max(1,min(a(1),b(1))-pad);   r2 = min(nr,max(a(1),b(1))+pad);
c1 = max(1,min(a(2),b(2))-pad);   c2 = min(nc,max(a(2),b(2))+pad);
[rr,cc] = find(G(r1:r2,c1:c2)~=0);
g = inf;
if isempty(rr), return; end
rr = rr(:)+r1-1;
cc = cc(:)+c1-1;
h = 0.5;
d = b-a;

% Does the leg run through the inside of a square?
t0 = zeros(size(rr));
t1 = ones(size(rr));
hit = true(size(rr));
P = [-d(1) d(1) -d(2) d(2)];
Q = [a(1)-(rr-h), (rr+h)-a(1), a(2)-(cc-h), (cc+h)-a(2)];
for k = 1:4
    if P(k)==0
        hit = hit & Q(:,k)>1e-9;
    elseif P(k)<0
        t0 = max(t0,Q(:,k)/P(k));
    else
        t1 = min(t1,Q(:,k)/P(k));
    end
end
if any(hit & (t1-t0)>1e-6)
    g = -1;
    return;
end

% Leg ends to the squares.
g = min(g,min(hypot(max(abs(a(1)-rr)-h,0),max(abs(a(2)-cc)-h,0))));
g = min(g,min(hypot(max(abs(b(1)-rr)-h,0),max(abs(b(2)-cc)-h,0))));

% Corners of the squares to the leg.
L2 = sum(d.^2);
for sr = [-h h]
    for sc = [-h h]
        pr = rr+sr-a(1);
        pc = cc+sc-a(2);
        if L2>0
            t = min(1,max(0,(pr*d(1)+pc*d(2))/L2));
        else
            t = zeros(size(pr));
        end
        g = min(g,min(hypot(pr-t*d(1),pc-t*d(2))));
    end
end
end

function [gapM,touches] = routeGap(p,G,rho)
% Smallest gap in metres and number of legs that touch an obstacle.
g = inf;
touches = 0;
for k = 1:size(p,1)-1
    x = legGap(p(k,:),p(k+1,:),G);
    g = min(g,x);
    if x<0.05, touches = touches+1; end
end
gapM = max(g,0)*rho;
end

function L = routeLength(p)
L = 0;
for k = 1:size(p,1)-1
    L = L+hypot(p(k+1,1)-p(k,1),p(k+1,2)-p(k,2));
end
end
