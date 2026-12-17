function [usable,centreGapM] = daga_cell_clearance(G,clearanceM,cellSizeM,clearanceGrid,obstacleCircles)
% DAGA_CELL_CLEARANCE  Cells a DAGA route may use with this clearance.
%
%   [usable,centreGapM] = daga_cell_clearance(G,clearanceM,cellSizeM)
%   [usable,centreGapM] = daga_cell_clearance(G,clearanceM,cellSizeM, ...
%                                             clearanceGrid,obstacleCircles)
%
% Same rule as inside DAGA_plan.m: a free cell is usable when its centre is
% at least clearanceM from every obstacle square (of clearanceGrid, default
% G) and every obstacle circle [row col radiusM]. Used by the initial-mission
% script to grey out goal cells that are too close to an obstacle.
%
% centreGapM : distance from every cell centre to the nearest obstacle, m.

if nargin < 3 || isempty(cellSizeM), cellSizeM = 1.0; end
if nargin < 4 || isempty(clearanceGrid), clearanceGrid = G; end
if nargin < 5 || isempty(obstacleCircles), obstacleCircles = zeros(0,3); end

n1 = size(G,1); n2 = size(G,2);
Gc = double(clearanceGrid) ~= 0;
[RR,CC] = ndgrid(1:n1,1:n2);
gap = inf(n1,n2);                          % in cells
[orow,ocol] = find(Gc);
for k = 1:numel(orow)
    gap = min(gap, hypot(max(abs(RR-orow(k))-0.5,0), max(abs(CC-ocol(k))-0.5,0)));
end
for k = 1:size(obstacleCircles,1)
    gap = min(gap, hypot(RR-obstacleCircles(k,1), CC-obstacleCircles(k,2)) ...
        - obstacleCircles(k,3)/cellSizeM);
end
usable = (double(G)==0) & (gap >= clearanceM/cellSizeM - 1e-9);
centreGapM = gap*cellSizeM;
end
