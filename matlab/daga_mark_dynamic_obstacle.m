function [Gplan, obstacleRC] = daga_mark_dynamic_obstacle(G,obsLat,obsLon,radiusM,cfg,cal,startRC,goalRC)
% DAGA_MARK_DYNAMIC_OBSTACLE
% Add a temporary circular obstacle patch to the static map for THIS reroute.
% This is essential: changing only the start point may reproduce the same
% blocked route if the new obstacle is absent from the static occupancy map.

Gplan=G;
obstacleRCf=daga_gps_to_grid_fixed(obsLat,obsLon,cfg,cal);
obstacleRC=round(obstacleRCf);

radiusCells=max(1,ceil(radiusM/cfg.rho));
[nr,nc]=size(Gplan);

for r=max(1,obstacleRC(1)-radiusCells):min(nr,obstacleRC(1)+radiusCells)
    for c=max(1,obstacleRC(2)-radiusCells):min(nc,obstacleRC(2)+radiusCells)
        if hypot(r-obstacleRC(1),c-obstacleRC(2))<=radiusCells
            Gplan(r,c)=1;
        end
    end
end

% Never block current start or final goal.
Gplan(startRC(1),startRC(2))=0;
Gplan(goalRC(1),goalRC(2))=0;
end
