function cfg = daga_map_config(mapId)
% DAGA_MAP_CONFIG  Single source of truth for map/georeferencing settings.
%
% Calibration reference points remain fixed for each physical map. Mission
% start/goal are selected interactively by DAGA_initial_mission_ros.m.
%
% Current experiment convention:
%   physical map   = 50 m x 50 m
%   occupancy grid = 50 x 50
%   nominal rho    = 1.0 m/cell
%   G=0 free, G=1 obstacle
%
% imageBounds are used only to georeference the raw satellite image:
%   [northLat, southLat, westLon, eastLon]

cfg.mapId = mapId;
cfg.gridSize = 50;
cfg.mapWidthM = 50.0;
cfg.mapHeightM = 50.0;
cfg.rho = cfg.mapWidthM/cfg.gridSize;

projectRoot = fileparts(mfilename('fullpath'));
mapDir = fullfile(projectRoot,'map');



switch mapId
    case 1
        cfg.mapFile = fullfile(mapDir,'map1.png');
        cfg.refGridRC  = [49 11];
        cfg.goalGridRC = [2 29]; % calibration-era goal only; not mission goal
        cfg.refGps  = [23.876776053 90.320386733];
        cfg.goalGps = [23.877200407 90.320563464];
        cfg.rawImageFile = fullfile(mapDir,'map1_raw.png');
        cfg.imageBounds = [ ...
            23.877213950000, ... % northLat
            23.876762510000, ... % southLat
            90.320283640000, ... % westLon
            90.320774560000  ... % eastLon
        ];


    case 2
        cfg.mapFile = fullfile(mapDir,'map2.png');
        cfg.refGridRC  = [44 13];
        cfg.goalGridRC = [2 32]; % calibration-era goal only; not mission goal
        cfg.refGps  = [23.878238888889 90.321352777778];
        cfg.goalGps = [23.878605555556 90.321552777778];
        cfg.rawImageFile = fullfile(mapDir,'map2_raw.png');
        cfg.imageBounds = [ ...
            23.878627777778, ... % northLat
            23.878163888889, ... % southLat
            90.321238888889, ... % westLon
            90.321722222222  ... % eastLon
        ];

    case 3
        cfg.mapFile = fullfile(mapDir,'map3.png');
        cfg.refGridRC  = [42 23];
        cfg.goalGridRC = [2 24]; % calibration-era goal only; not mission goal
        cfg.refGps  = [23.879355555556 90.321402777778];
        cfg.goalGps = [23.879700000000 90.321419444444];
        cfg.rawImageFile = fullfile(mapDir,'map3_raw.png');
        cfg.imageBounds = [ ...
            23.879725000000, ... % northLat
            23.879269444444, ... % southLat
            90.321194444444, ... % westLon
            90.321683333333  ... % eastLon
        ];

    otherwise
        error('mapId must be 1, 2, or 3.');
end

cfg.useScaleCalibration = true;
cfg.minimumWaypointSpacingM = 0.0;
cfg.dynamicObstacleRadiusM = 1.0;
cfg.snapSearchRadiusCells = 3;

if abs(cfg.rho-1.0) > 1e-12
    warning('Current experiment expects 1.0 m/cell; cfg.rho=%.3f.',cfg.rho);
end
end
