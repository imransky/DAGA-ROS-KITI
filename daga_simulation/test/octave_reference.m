% octave_reference.m - run the ORIGINAL DAGA v2.2 MATLAB helpers (unchanged)
% in GNU Octave / MATLAB to produce reference grid->GPS values for
% coordinate_check.py --reference.
% Usage (from the DAGA project root):
%   octave --no-gui --eval "addpath('<pkg>/test'); octave_reference('<out.json>')"
function octave_reference(outFile)
pts = {[49 14; 2 31; 25 28; 28 45], [44 13; 2 32; 24 28; 30 40], [42 23; 2 24; 26 23; 30 30]};
fid = fopen(outFile,'w'); fprintf(fid,'{');
for m = 1:3
  cfg = daga_map_config(m); cal = daga_compute_calibration(cfg);
  out = zeros(size(pts{m},1),2);
  for k = 1:size(pts{m},1)
    [la,lo] = daga_grid_to_gps_fixed(pts{m}(k,:),cfg,cal); out(k,:) = [la lo];
  end
  rc = daga_gps_to_grid_fixed(out(:,1),out(:,2),cfg,cal);
  if m>1, fprintf(fid,','); end
  fprintf(fid,'"%d":{"yaw":%.12f,"scale":%.12f,"lat":[%s],"lon":[%s],"rc_back":[%s]}',m,cal.yawDeg,cal.scaleFactor, ...
    strjoin(arrayfun(@(v) sprintf('%.12f',v),out(:,1)','UniformOutput',false),','), ...
    strjoin(arrayfun(@(v) sprintf('%.12f',v),out(:,2)','UniformOutput',false),','), ...
    strjoin(arrayfun(@(v) sprintf('%.9f',v),rc(:)','UniformOutput',false),','));
end
fprintf(fid,'}\n'); fclose(fid);
end
