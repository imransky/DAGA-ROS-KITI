function [lat,lon,eastM,northM] = daga_grid_to_gps_fixed(pathRC,cfg,cal)
% DAGA_GRID_TO_GPS_FIXED  Convert any path using the SAME fixed map calibration.
%
% pathRC(:,1)=row, pathRC(:,2)=column.
% The reference remains cfg.refGridRC/cfg.refGps even during rerouting.

validateattributes(pathRC,{'numeric'},{'2d','ncols',2,'nonempty','finite'});

row=double(pathRC(:,1));
col=double(pathRC(:,2));

baseE=(row-cfg.refGridRC(1))*cfg.rho;
baseN=(col-cfg.refGridRC(2))*cfg.rho;

t=deg2rad(cal.yawDeg);
eastM = cal.scaleFactor.*(baseE*cos(t)-baseN*sin(t));
northM= cal.scaleFactor.*(baseE*sin(t)+baseN*cos(t));

[lat,lon]=localENUToWGS84(cfg.refGps(1),cfg.refGps(2),eastM,northM);

% Keep exact original goal anchor when route terminates there.
if all(round(pathRC(end,:))==cfg.goalGridRC)
    lat(end)=cfg.goalGps(1);
    lon(end)=cfg.goalGps(2);
end
end

function [latDeg,lonDeg] = localENUToWGS84(lat0Deg,lon0Deg,E,N)
a=6378137.0; f=1/298.257223563; e2=f*(2-f);
lat0=deg2rad(lat0Deg); s=sin(lat0);
Nphi=a/sqrt(1-e2*s^2);
Mphi=a*(1-e2)/(1-e2*s^2)^(3/2);
latDeg=lat0Deg+rad2deg(N./Mphi);
lonDeg=lon0Deg+rad2deg(E./(Nphi*cos(lat0)));
end
