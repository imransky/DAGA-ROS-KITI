function rcFloat = daga_gps_to_grid_fixed(lat,lon,cfg,cal)
% DAGA_GPS_TO_GRID_FIXED  Inverse fixed map transform.
% Used to turn the robot's CURRENT RTK-GPS position into a reroute start cell.

[E,N]=wgs84ToLocalENU(cfg.refGps(1),cfg.refGps(2),lat,lon);
t=deg2rad(cal.yawDeg);

baseE=( E*cos(t)+N*sin(t))/cal.scaleFactor;
baseN=(-E*sin(t)+N*cos(t))/cal.scaleFactor;

rcFloat=[cfg.refGridRC(1)+baseE/cfg.rho, ...
         cfg.refGridRC(2)+baseN/cfg.rho];
end

function [eastM,northM] = wgs84ToLocalENU(lat0Deg,lon0Deg,latDeg,lonDeg)
a=6378137.0; f=1/298.257223563; e2=f*(2-f);
lat0=deg2rad(lat0Deg); s=sin(lat0);
Nphi=a/sqrt(1-e2*s^2);
Mphi=a*(1-e2)/(1-e2*s^2)^(3/2);
northM=deg2rad(latDeg-lat0Deg).*Mphi;
eastM=deg2rad(lonDeg-lon0Deg).*Nphi.*cos(lat0);
end
