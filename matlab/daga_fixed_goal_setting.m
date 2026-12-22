function goalRC = daga_fixed_goal_setting(rt,mapId,G,pickInfo)
% DAGA_FIXED_GOAL_SETTING  Goal cell from daga_runtime_settings.m, no click.
%
%   goalRC = daga_fixed_goal_setting(rt,mapId,G,pickInfo)
%
% Settings (daga_runtime_settings.m):
%   rt.useFixedGoal = false;      % default: click the GOAL on the map
%   rt.useFixedGoal = true;       % no GOAL click: goal taken from rt.fixedGoalRC
%   rt.fixedGoalRC  = [ 2 29 ;    % Map 1   [row col]
%                       2 31 ;    % Map 2
%                       3 22 ];   % Map 3
%
% Returns [] when rt.useFixedGoal is absent, empty or false: the mission
% script then asks for a GOAL click, as before.
% With true it returns row mapId of rt.fixedGoalRC after the same checks as
% a GOAL click: inside the map, a free cell, and at least the route
% clearance from every obstacle (pickInfo.usable, from daga_cell_clearance).
% If the value is missing or fails a check, this function stops with an
% error. It never falls back to a click and never moves the goal to
% another cell.
%
% pickInfo : struct with fields usable, gapM, clearanceM, as built in
%            DAGA_initial_mission_ros.m.

goalRC = [];
if ~isfield(rt,'useFixedGoal') || isempty(rt.useFixedGoal)
    return;
end
u = rt.useFixedGoal;
if ~(isscalar(u) && (islogical(u) || isnumeric(u)) && (u == 0 || u == 1))
    error('DAGA:fixedGoal','rt.useFixedGoal must be true or false.');
end
if ~u
    return;
end

if ~isfield(rt,'fixedGoalRC') || isempty(rt.fixedGoalRC)
    error('DAGA:fixedGoal',['rt.useFixedGoal is true, but rt.fixedGoalRC is not set. ' ...
        'Give one row [row col] per map in daga_runtime_settings.m.']);
end
F = rt.fixedGoalRC;
if ~isnumeric(F) || ndims(F) ~= 2 || size(F,2) ~= 2 || size(F,1) < mapId
    error('DAGA:fixedGoal',['rt.fixedGoalRC must have one row [row col] per map ' ...
        '(row 1 = Map 1, row 2 = Map 2, ...). It has no usable row for Map %d.'],mapId);
end
rc = double(F(mapId,:));
if any(~isfinite(rc)) || any(rc ~= round(rc))
    error('DAGA:fixedGoal', ...
        'rt.fixedGoalRC for Map %d must be two whole numbers [row col].',mapId);
end
row = rc(1);
col = rc(2);
nRows = size(G,1);
nCols = size(G,2);
if row < 1 || row > nRows || col < 1 || col > nCols
    error('DAGA:fixedGoal','Fixed GOAL [%d,%d] of Map %d is outside the %d x %d map.', ...
        row,col,mapId,nRows,nCols);
end
if G(row,col) ~= 0
    error('DAGA:fixedGoal', ...
        'Fixed GOAL [%d,%d] of Map %d is on an obstacle. Change rt.fixedGoalRC.', ...
        row,col,mapId);
end
if ~pickInfo.usable(row,col)
    error('DAGA:fixedGoal',['Fixed GOAL [%d,%d] of Map %d is only %.2f m from the nearest ' ...
        'obstacle, closer than the route clearance %.3f m. Change rt.fixedGoalRC.'], ...
        row,col,mapId,pickInfo.gapM(row,col),pickInfo.clearanceM);
end
goalRC = [row col];
end
