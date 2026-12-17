function [clearanceM,source,replaySuffix] = daga_route_clearance_setting(rt)
% DAGA_ROUTE_CLEARANCE_SETTING  Obstacle clearance for DAGA_plan, in metres.
%
%   [clearanceM,source,replaySuffix] = daga_route_clearance_setting(rt)
%
% Set ONE of these in daga_runtime_settings.m (both scripts read it):
%
%   rt.routeClearanceM = 0.762;   % distance from the route line (robot centre)
%                                 % to any obstacle, in metres. Any value
%                                 % above 0: 0.305 (1 ft) for a small robot,
%                                 % 0.457 (1.5 ft), 0.610 (2 ft),
%                                 % 0.762 (2.5 ft), 1.0, 1.5, 2.0 ... for a
%                                 % big robot or outdoors.
%   or, from the robot size (used when rt.routeClearanceM is absent or []):
%   rt.robotDiameterM = 0.85;     % robot diameter (KITI 0.64 x 0.56 m body
%                                 % -> about 0.85 m round it)
%   rt.robotBodyGapM  = 0.3048;   % wanted gap between the robot's EDGE and
%                                 % the obstacle (default 0)
%                                 % clearance = robotDiameterM/2 + robotBodyGapM
%
% Nothing set: 0.762 m (2.5 ft).
%
% replaySuffix names DAGA's experience-replay file for this clearance, e.g.
% '_clear076cm', so replay memory of different clearances never mixes.

if isfield(rt,'routeClearanceM') && ~isempty(rt.routeClearanceM)
    clearanceM = double(rt.routeClearanceM);
    source = 'rt.routeClearanceM';
elseif isfield(rt,'robotDiameterM') && ~isempty(rt.robotDiameterM)
    bodyGapM = 0;
    if isfield(rt,'robotBodyGapM') && ~isempty(rt.robotBodyGapM)
        bodyGapM = double(rt.robotBodyGapM);
    end
    clearanceM = double(rt.robotDiameterM)/2 + bodyGapM;
    source = sprintf('rt.robotDiameterM/2 + rt.robotBodyGapM = %.3f/2 + %.3f', ...
        double(rt.robotDiameterM), bodyGapM);
else
    clearanceM = 0.762;
    source = 'default (2.5 ft)';
end

if ~isscalar(clearanceM) || ~isfinite(clearanceM) || clearanceM <= 0
    error(['The route clearance must be a positive distance in metres ' ...
           '(rt.routeClearanceM, or rt.robotDiameterM/2 + rt.robotBodyGapM).']);
end

replaySuffix = sprintf('_clear%03dcm', round(clearanceM*100));
end
