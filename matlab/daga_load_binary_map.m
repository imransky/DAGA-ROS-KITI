function G = daga_load_binary_map(cfg)
% DAGA_LOAD_BINARY_MAP  Load black/white PNG into DAGA occupancy grid.
% Convention: white/free -> 0, black/obstacle -> 1.
% Matches latest verified 50x50 single-run preprocessing.

if ~isfield(cfg,'mapFile') || ~isfield(cfg,'gridSize')
    error('cfg must contain mapFile and gridSize.');
end
if ~isfile(cfg.mapFile)
    error('Binary map image not found: %s',cfg.mapFile);
end

I=imread(cfg.mapFile);
if ndims(I)==3
    I=I(:,:,1);
end
if islogical(I)
    freeMask=I;
else
    freeMask=I>=128;
end
if size(freeMask,1)~=cfg.gridSize || size(freeMask,2)~=cfg.gridSize
    freeMask=imresize(freeMask,[cfg.gridSize cfg.gridSize],'nearest');
end
freeMask=logical(freeMask);
G=double(~freeMask);
if size(G,1)~=size(G,2)
    error('DAGA requires a square occupancy grid.');
end
end
