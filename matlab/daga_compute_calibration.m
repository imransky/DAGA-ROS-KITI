function cal = daga_compute_calibration(cfg)
% DAGA_COMPUTE_CALIBRATION  Fixed map similarity transform.
% Compute once from the ORIGINAL map reference start/goal pair.

baseE = (cfg.goalGridRC(1)-cfg.refGridRC(1))*cfg.rho;
baseN = (cfg.goalGridRC(2)-cfg.refGridRC(2))*cfg.rho;

[measE,measN] = wgs84ToLocalENU(cfg.refGps(1),cfg.refGps(2), ...
                                cfg.goalGps(1),cfg.goalGps(2));

cal.yawDeg = wrapTo180Local(atan2d(measN,measE)-atan2d(baseN,baseE));

if cfg.useScaleCalibration
    cal.scaleFactor = hypot(measE,measN)/hypot(baseE,baseN);
else
    cal.scaleFactor = 1.0;
end

cal.effectiveResolutionM = cfg.rho*cal.scaleFactor;
end

function [eastM,northM] = wgs84ToLocalENU(lat0Deg,lon0Deg,latDeg,lonDeg)
a=6378137.0; f=1/298.257223563; e2=f*(2-f);
lat0=deg2rad(lat0Deg); s=sin(lat0);
Nphi=a/sqrt(1-e2*s^2);
Mphi=a*(1-e2)/(1-e2*s^2)^(3/2);
northM=deg2rad(latDeg-lat0Deg).*Mphi;
eastM=deg2rad(lonDeg-lon0Deg).*Nphi.*cos(lat0);
end

function a=wrapTo180Local(a)
a=mod(a+180,360)-180;
end
