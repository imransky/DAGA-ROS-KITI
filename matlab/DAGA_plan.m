function [pathRC,info] = DAGA_plan(G,startRC,goalRC,opts)
% DAGA_PLAN  Callable planner extracted from DAGA_grid.m for ROS integration.
%
%   [pathRC,info] = DAGA_plan(G,startRC,goalRC)
%   [pathRC,info] = DAGA_plan(G,startRC,goalRC,opts)
%
% Inputs
%   G        : n x n, 0 free / 1 obstacle
%   startRC  : [row,column] CURRENT start (for reroute, robot's current cell)
%   goalRC   : [row,column] SAME original mission goal
%   opts     : optional struct
%
% Output
%   pathRC   : sparse final DAGA waypoints, N x 2 [row,column]
%   info     : runtime/convergence information, info.clearance
%              info.routeSource (2026-12-22, reporting only): where the
%                returned route came from
%                  'ga'              shortest of the per-generation fittest
%                                    GA routes (the normal case)
%                  'ga_next'         the final clearance check replaced it
%                                    by another recorded GA route
%                  'stage1'          the GA recorded no route: the Stage-1
%                                    best route is returned as it is
%                  'stage1_smoothed' the final clearance check fell back to
%                                    the smoothed Stage-1 best route
%              info.usedStage1Fallback  true for 'stage1', 'stage1_smoothed'
%              info.gaPopulationFallback true when no Stage-1 route lay in
%                the length band and the one closest to the mean was taken
%
% This function removes all GUI, file I/O and GPS conversion from DAGA_grid.m.
% Those responsibilities are handled by the initial-mission script and ROS
% reroute server. The planner therefore works with arbitrary runtime starts.
%
% OBSTACLE CLEARANCE (2026-12-17)
% Every leg of the DAGA route keeps at least a set distance from every
% obstacle, measured from the route line (robot centre), and never touches an
% obstacle corner. The rule lives in DAGA's own steps; Q-learning, ACO and GA
% and all their parameters are unchanged:
%   Stage 1 (Q-learning/ACO): an ant's move is allowed only when its line keeps
%           the clearance (the diagonal no-corner rule is kept as it was). A
%           blocked move keeps the ant in place with reward -1, as before.
%   Stage 2 (GA): the mutation repair inserts only usable cells, and its result
%           is accepted only when every new step keeps the clearance (before,
%           it checked only the inserted cell, so a step could touch a corner);
%           the smoothing drops a waypoint only when the new straight line
%           keeps the clearance (before: when the rectangle between was free).
%   Selection, crossover and the fitness (length + smoothness) are unchanged.
%
% Clearance setting (metres, route line to obstacle):
%   opts.clearanceM      e.g. 0.457 (1.5 ft), 0.610 (2 ft), 0.762 (2.5 ft).
%                        Default 0.762. Any distance above 0 can be set, for
%                        example 0.305 (1 ft) for a small robot, or 1.0, 1.5,
%                        2.0 or more for a big robot or outdoors.
%   or from the robot size, used when opts.clearanceM is not given:
%   opts.robotDiameterM  robot diameter (KITI: 0.85 m round its 0.64 x 0.56 m
%                        body), with opts.bodyGapM (default 0) = wanted gap
%                        between the robot's edge and the obstacle:
%                        clearance = robotDiameterM/2 + bodyGapM
%   opts.cellSizeM       metres per cell (cfg.rho), default 1.0
% Reroute:
%   opts.clearanceGrid   cells the clearance is measured to (default G). The
%                        reroute server passes the static map, so that the
%                        temporary obstacle is measured as a circle:
%   opts.obstacleCircles M x 3 [row col radiusM] temporary obstacles
%                        (row/col as daga_gps_to_grid_fixed gives them).
%   Blocked cells of G are never entered or touched in any case.
% If the start or the goal itself is closer than the clearance to an obstacle,
% the route leaves it by the shortest way (start/goal exception, listed in
% info.clearance.exceptionCells). If no route keeps the clearance, DAGA stops
% at once with error identifier 'DAGA:noSafeRoute'.
% The experience-replay file remembers the clearance it was made with; a file
% made with another clearance is not used (DAGA starts fresh).
%
% REPLAY WARM START (proposal of 2026-12-22, OFF by default)
% As the planner is, the loaded replay memory is first replayed after the
% first Stage-1 iteration, when that iteration has already overwritten it.
% With the option on, the experience of the earlier call is used from the
% first ant on:
%   opts.replayWarmStart       false (default): nothing changes, the planner
%                              runs step for step as before.
%                              true: (1) every loaded transition is checked
%                              against the present problem: its next cell and
%                              reward are worked out again with the planner's
%                              own move rule (present map, clearance, goal and
%                              temporary obstacle); transitions whose state is
%                              not a usable cell now, or is the present goal,
%                              are left out. (2) If a checked transition
%                              enters the present goal, the loaded memory is
%                              replayed opts.replayWarmStartSweeps times
%                              before the first ant moves, with the same
%                              Q-update as the replay at the end of an
%                              iteration. Without such a transition there is
%                              nothing to pass on, and no replay is done.
%   opts.replayWarmStartSweeps number of replays before the first ant, default 2.
%                              More is not better: when Stage 1 converges too
%                              fast, nearly every Stage-1 route falls into the
%                              length band of the GA start population, and the
%                              GA stage then takes longer than Stage 1 saved
%                              (seen with 3 replays; see info.gaStartPopulation).
%   opts.replayCheckLoaded     true: step (1) alone, without step (2).
%                              Default false; always done with replayWarmStart.
%   opts.replaySave            true (default): the memory is written back to
%                              opts.replayFile after planning, as before.
%                              false: the file is read but not written (meant
%                              for a reroute call, so that a detour round a
%                              temporary obstacle is not handed to later
%                              missions).
%   info.replayWarmStart       what was done (reporting only): enabled,
%                              checked, loadedRows, rowsChanged, rowsDropped,
%                              goalRows, sweeps, seconds
%   info.replaySaved           true when the memory file was written
%   info.gaStartPopulation     number of Stage-1 routes the GA started from
%                              (reporting only)

if nargin<4, opts=struct(); end

G=double(G);
n=size(G,1);
if size(G,2)~=n, error('DAGA requires square G.'); end
validateRC(startRC,n,'startRC');
validateRC(goalRC,n,'goalRC');
if G(startRC(1),startRC(2))~=0, error('startRC is on an obstacle.'); end
if G(goalRC(1),goalRC(2))~=0, error('goalRC is on an obstacle.'); end

% Defaults consistent with the current 50x50 DAGA_grid configuration.
if n<=15
    m=30; aa=10; bb=20; Q=15;
elseif n<=30
    m=30; aa=20; bb=15; Q=30;
elseif n<=60
    m=30; aa=15; bb=10; Q=100;
elseif n<=120
    m=50; aa=200; bb=10; Q=200;
else
    m=60; aa=250; bb=10; Q=250;
end
if n<=60, NC_max=100; else, NC_max=200; end
if n<=30, max_generation=100; else, max_generation=200; end

m=getOpt(opts,'ants',m);
aa=getOpt(opts,'populationDistanceThreshold',aa);
bb=getOpt(opts,'convergenceCount',bb);
Q=getOpt(opts,'pheromoneQ',Q);
NC_max=getOpt(opts,'acoIterations',NC_max);
max_generation=getOpt(opts,'gaIterations',max_generation);
gamma=getOpt(opts,'gamma',0.9);
epsilon=getOpt(opts,'epsilon',0.1);
learning_rate=getOpt(opts,'learningRate',0.05);
Rho=getOpt(opts,'rho',0.1);
p_crossover=getOpt(opts,'crossoverProbability',0.2);
p_mutation=getOpt(opts,'mutationProbability',0.05);
weight_length=getOpt(opts,'weightLength',40);
weight_smooth=getOpt(opts,'weightSmooth',1);
max_memory_size=getOpt(opts,'maxMemorySize',10000);
maxStepsPerAnt=getOpt(opts,'maxStepsPerAnt',10*n*n);
seed=getOpt(opts,'rngSeed',[]);
if ~isempty(seed), rng(seed); end

startRC=round(startRC(:).');
goalRC=round(goalRC(:).');
s=sub2ind([n n],startRC(1),startRC(2));
position_e=sub2ind([n n],goalRC(1),goalRC(2));

% Obstacle clearance: usable cells and allowed moves, worked out once.
[clearanceM,clearanceSource]=clearanceSetting(opts);
cellSizeM=getOpt(opts,'cellSizeM',1.0);
safe=buildSafety(G,startRC,goalRC,clearanceM/cellSizeM,opts,n,cellSizeM);
if ~safe.reachable
    error('DAGA:noSafeRoute', ...
        'No route from [%d,%d] to [%d,%d] keeps %.3f m from the obstacles.', ...
        startRC(1),startRC(2),goalRC(1),goalRC(2),clearanceM);
end
lineSafe('reset',[],safe,n);

% Persistent map-specific experience replay (v2.1 sync).
% The caller should pass opts.replayFile, e.g.
%   experience_replay_map1_50.mat
% First execution starts fresh; subsequent executions reuse the same-map
% replay memory. Q_table remains run-specific and is rebuilt each call.
replayFile=getOpt(opts,'replayFile','');
experience_replay=zeros(0,4);
if ~isempty(replayFile) && isfile(replayFile)
    Sreplay=load(replayFile);
    if isfield(Sreplay,'experience_replay') && ~(isfield(Sreplay,'replayClearanceM') && ...
            abs(double(Sreplay.replayClearanceM)-clearanceM)<1e-9)
        fprintf(['Experience replay in %s was made with another clearance. ' ...
            'Starting fresh.\n'],replayFile);
    elseif isfield(Sreplay,'experience_replay')
        experience_replay=double(Sreplay.experience_replay);
        if isempty(experience_replay)
            experience_replay=zeros(0,4);
        elseif size(experience_replay,2)~=4
            error('Invalid replay-memory format in %s. Expected N-by-4.',replayFile);
        end
        fprintf('Loaded experience replay from %s (%d transitions)\n', ...
            replayFile,size(experience_replay,1));
    end
else
    if ~isempty(replayFile)
        fprintf('No existing experience replay file found for this map. Starting fresh.\n');
    end
end
Q_table=zeros(n*n,8);

% Goal-distance heuristic (kept from DAGA_grid.m).
D=inf(n,n);
for r=1:n
    for c=1:n
        if G(r,c)==0
            D(r,c)=hypot(r-goalRC(1),c-goalRC(2));
        end
    end
end
D(goalRC(1),goalRC(2))=0.05;
Eta=1./D;
Tau=10.*Eta;

routes=cell(NC_max,m);
PL=zeros(NC_max,m);
NC=1;
min_PL_NC_ant=inf;
best_path=[];
consecutiveSamePathCount=0;
previousBestPathLength=inf;

plannerTimer=tic;

% Replay warm start (proposal 2026-12-22). Off by default: with
% opts.replayWarmStart and opts.replayCheckLoaded false nothing here runs.
replayWarmStart=isequal(getOpt(opts,'replayWarmStart',false),true);
replayCheckLoaded=replayWarmStart || isequal(getOpt(opts,'replayCheckLoaded',false),true);
replayWarmSweeps=round(double(getOpt(opts,'replayWarmStartSweeps',2)));
warm=struct('enabled',replayWarmStart,'checked',replayCheckLoaded, ...
    'loadedRows',size(experience_replay,1),'rowsChanged',0,'rowsDropped',0, ...
    'goalRows',0,'sweeps',0,'seconds',0);
if replayCheckLoaded && ~isempty(experience_replay)
    warmTimer=tic;
    [experience_replay,warm]=checkLoadedReplay(experience_replay,safe,position_e,n,warm);
    if replayWarmStart && warm.goalRows>0 && replayWarmSweeps>0
        for sweep=1:replayWarmSweeps
            for k=1:size(experience_replay,1)
                state=experience_replay(k,1);
                action=experience_replay(k,2);
                reward=experience_replay(k,3);
                next_state=experience_replay(k,4);
                Q_table(state,action)=Q_table(state,action)+ ...
                    learning_rate*(reward+gamma*max(Q_table(next_state,:))-Q_table(state,action));
            end
        end
        warm.sweeps=replayWarmSweeps;
    end
    warm.seconds=toc(warmTimer);
    fprintf(['Replay warm start: %d loaded, %d changed, %d left out, %d enter the goal, ' ...
        '%d replays before the first ant\n'],warm.loadedRows,warm.rowsChanged, ...
        warm.rowsDropped,warm.goalRows,warm.sweeps);
end

%% ---------------- Stage 1: Q-learning / ACO-style loop ----------------
while NC<=NC_max
    for ant=1:m
        current_position=s;
        path=current_position;
        PL_NC_ant=0;
        stepCount=0;

        while current_position~=position_e && stepCount<maxStepsPerAnt
            stepCount=stepCount+1;

            if rand<epsilon
                action=randi([1 8]);
            else
                [~,action]=max(Q_table(current_position,:));
            end

            [next_position,reward]=takeAction(current_position,action,safe,position_e);

            Q_table(current_position,action)=Q_table(current_position,action)+ ...
                learning_rate*(reward+gamma*max(Q_table(next_position,:))-Q_table(current_position,action));

            expRow=[current_position action reward next_position];
            if size(experience_replay,1)<max_memory_size
                experience_replay=[experience_replay;expRow]; %#ok<AGROW>
            else
                experience_replay(randi(max_memory_size),:)=expRow;
            end

            path=[path next_position]; %#ok<AGROW>
            PL_NC_ant=PL_NC_ant+1;
            current_position=next_position;
        end

        routes{NC,ant}=path;
        if path(end)==position_e
            PL(NC,ant)=PL_NC_ant;

            if PL_NC_ant<min_PL_NC_ant
                min_PL_NC_ant=PL_NC_ant;
                best_path=path;
            end

            for k=1:length(path)-1
                Tau(path(k))=Tau(path(k))+Q/max(PL_NC_ant,eps);
            end
        else
            PL(NC,ant)=0;
        end
    end

    Tau=(1-Rho)*Tau;

    % Replay Q-updates, matching the original implementation.
    for k=1:size(experience_replay,1)
        state=experience_replay(k,1);
        action=experience_replay(k,2);
        reward=experience_replay(k,3);
        next_state=experience_replay(k,4);
        Q_table(state,action)=Q_table(state,action)+ ...
            learning_rate*(reward+gamma*max(Q_table(next_state,:))-Q_table(state,action));
    end

    if min_PL_NC_ant==previousBestPathLength
        consecutiveSamePathCount=consecutiveSamePathCount+1;
    else
        consecutiveSamePathCount=0;
    end

    if consecutiveSamePathCount>=bb
        break;
    end

    previousBestPathLength=min_PL_NC_ant;
    NC=NC+1;
end

if isempty(best_path)
    error('DAGA Stage 1 did not find a route from current start to goal.');
end

%% ---------------- Stage 2: GA refinement -------------------------------
validPL=PL(PL>0);
if isempty(validPL)
    error('No valid Stage-1 population available for GA refinement.');
end
average_length=mean(validPL);
new_population={}; z=1;
for gen=1:size(PL,1)
    for ant=1:m
        if PL(gen,ant)>0 && abs(PL(gen,ant)-average_length)<aa
            new_population{z}=routes{gen,ant}; %#ok<AGROW>
            z=z+1;
        end
    end
end

gaPopulationFallback=isempty(new_population);   % reporting only (info)
if isempty(new_population)
    % Robust fallback: choose the valid route closest to average length.
    bestDiff=inf; closest=[];
    for gen=1:size(PL,1)
        for ant=1:m
            if PL(gen,ant)>0
                d=abs(PL(gen,ant)-average_length);
                if d<bestDiff
                    bestDiff=d; closest=routes{gen,ant};
                end
            end
        end
    end
    new_population={closest};
end
gaStartPopulation=numel(new_population);        % reporting only (info)

path_value=calculation_path_value(new_population,n);
[~,idx]=sort(path_value);
new_population=new_population(idx);

min_path_value=nan(1,max_generation);
min_path=cell(1,max_generation);

for gen=1:max_generation
    path_value=calculation_path_value(new_population,n);
    smooth_value=calculation_smooth_value(new_population,n);
    fit_value=(weight_length./max(path_value,1e-9))+ ...
              (weight_smooth./max(smooth_value,1e-9));

    new_population_1=selection(new_population,fit_value);
    new_population_1=crossover(new_population_1,p_crossover);
    new_population_1=mutation(new_population_1,p_mutation,safe,n);
    new_population_1=GenerateSmoothPath(new_population_1,safe,n);

    % Remove empty chromosomes that can be produced by mutation repair.
    new_population_1=new_population_1(~cellfun(@isempty,new_population_1));
    if isempty(new_population_1)
        break;
    end
    new_population=new_population_1;

    path_value=calculation_path_value(new_population,n);
    smooth_value=calculation_smooth_value(new_population,n);
    fit_value=(weight_length./max(path_value,1e-9))+ ...
              (weight_smooth./max(smooth_value,1e-9));
    [~,ma]=max(fit_value);
    min_path_value(gen)=path_value(ma);
    min_path{gen}=new_population{ma};
end

validGen=find(~cellfun(@isempty,min_path));
if isempty(validGen)
    finalLinear=best_path;
    routeSource='stage1';             % reporting only (info.routeSource)
else
    [~,localIdx]=min(min_path_value(validGen));
    bestGen=validGen(localIdx);
    finalLinear=min_path{bestGen};
    routeSource='ga';
end

% Final check of the clearance. By construction it always holds; if it ever
% did not, the next-best generation route (then the smoothed Stage-1 best
% route, whose steps were all checked) is used instead.
if ~routeKeepsClearance(finalLinear,safe,n)
    [~,order]=sort(min_path_value(validGen));
    finalLinear=GenerateSmoothPath({best_path},safe,n);
    finalLinear=finalLinear{1};
    routeSource='stage1_smoothed';
    for k=order(:)'
        if routeKeepsClearance(min_path{validGen(k)},safe,n)
            finalLinear=min_path{validGen(k)};
            routeSource='ga_next';
            break;
        end
    end
end

finalLinear=finalLinear(:);
[r,c]=ind2sub([n n],finalLinear);
pathRC=[r c];
pathRC=removeConsecutiveDuplicates(pathRC);

% Ensure exact requested endpoints.
if any(pathRC(1,:)~=startRC), pathRC=[startRC;pathRC]; end
if any(pathRC(end,:)~=goalRC), pathRC=[pathRC;goalRC]; end

info.runtimeSec=toc(plannerTimer);
info.stage1Iterations=NC;
info.gaIterations=max_generation;
info.routeSource=routeSource;
info.usedStage1Fallback=any(strcmp(routeSource,{'stage1','stage1_smoothed'}));
info.gaPopulationFallback=gaPopulationFallback;
info.gaStartPopulation=gaStartPopulation;
info.numberOfWaypoints=size(pathRC,1);
info.pathLengthGrid=pathLength(pathRC);
info.Q_table=Q_table;
info.Tau=Tau;
info.replayTransitions=size(experience_replay,1);
info.replayFile=replayFile;
info.replayWarmStart=warm;
info.clearance=clearanceReport(pathRC,safe,n,clearanceM,clearanceSource,cellSizeM);

replaySave=~isequal(getOpt(opts,'replaySave',true),false);
info.replaySaved=false;
if ~isempty(replayFile) && replaySave
    replayClearanceM=clearanceM; %#ok<NASGU>
    save(replayFile,'experience_replay','replayClearanceM');
    fprintf('Updated experience replay saved to %s (%d transitions)\n', ...
        replayFile,size(experience_replay,1));
    info.replaySaved=true;
elseif ~isempty(replayFile)
    fprintf('Experience replay file left as it was (opts.replaySave = false): %s\n',replayFile);
end
end

%% ============================ Helpers ==================================
function v=getOpt(s,name,default)
if isfield(s,name), v=s.(name); else, v=default; end
end

function validateRC(rc,n,name)
if ~isnumeric(rc) || numel(rc)~=2 || any(~isfinite(rc))
    error('%s must be finite [row,column].',name);
end
rc=round(rc(:).');
if any(rc<1) || rc(1)>n || rc(2)>n
    error('%s lies outside 1..%d.',name,n);
end
end

function [next_position,reward]=takeAction(current_position,action,safe,goalPos)
% Same moves and rewards as before. A move is made only when it keeps the
% clearance (safe.moveOK, worked out once in buildSafety); otherwise the ant
% stays where it is with reward -1, as it did for a wall or a corner.
if safe.moveOK(current_position,action)
    next_position=safe.nextCell(current_position,action);
    if next_position==goalPos
        reward=100;
    else
        reward=-0.1;
    end
else
    next_position=current_position;
    reward=-1;
end
end

function [mem,warm]=checkLoadedReplay(mem,safe,goalPos,n,warm)
% Replay warm start, step (1): the loaded transitions are brought in line
% with the present problem. Next cell and reward of every transition are
% worked out again with takeAction (the move rule the ants use); transitions
% whose state is not a usable cell now, or is the present goal, are left out.
st=mem(:,1); ac=mem(:,2);
keep=st>=1 & st<=n*n & st==round(st) & ac>=1 & ac<=8 & ac==round(ac);
usable=safe.usable(:);
keep(keep)=usable(st(keep)) & st(keep)~=goalPos;
changed=0;
for k=find(keep).'
    [nx,rw]=takeAction(mem(k,1),mem(k,2),safe,goalPos);
    if nx~=mem(k,4) || rw~=mem(k,3)
        changed=changed+1;
        mem(k,3)=rw; mem(k,4)=nx;
    end
end
warm.rowsDropped=sum(~keep);
mem=mem(keep,:);
warm.rowsChanged=changed;
warm.goalRows=sum(mem(:,3)==100);
end

function path_value=calculation_path_value(pop,n)
path_value=zeros(1,numel(pop));
for i=1:numel(pop)
    p=unwrapCell(pop{i});
    for j=1:numel(p)-1
        path_value(i)=path_value(i)+distanceLinear(p(j),p(j+1),n);
    end
end
end

function smooth_value=calculation_smooth_value(pop,n)
% Corrected integration form: n is the GRID SIZE, not population count.
smooth_value=zeros(1,numel(pop));
for i=1:numel(pop)
    p=unwrapCell(pop{i});
    for j=3:numel(p)
        c=distanceLinear(p(j-2),p(j-1),n);
        a=distanceLinear(p(j-1),p(j),n);
        b=distanceLinear(p(j),p(j-2),n);
        den=2*a*c;
        if den<=eps, continue; end
        cosang=max(-1,min(1,(a^2+c^2-b^2)/den));
        angle=acos(cosang);
        if angle<pi/2
            smooth_value(i)=smooth_value(i)+500;
        elseif abs(angle-pi/2)<1e-12
            smooth_value(i)=smooth_value(i)+20;
        else
            smooth_value(i)=smooth_value(i)+4;
        end
    end
    if smooth_value(i)==0, smooth_value(i)=1e-9; end
end
end

function out=crossover(pop,p)
n=numel(pop); out=cell(1,n);
for i=1:2:n-1
    p1=unwrapCell(pop{i}); p2=unwrapCell(pop{i+1});
    [lia,lib]=ismember(p1,p2); same=find(lia);
    if rand<p && numel(same)>2
        rr=randi([2 numel(same)-1]);
        i1=same(rr); i2=lib(i1);
        out{i}=[p1(1:i1) p2(i2+1:end)];
        out{i+1}=[p2(1:i2) p1(i1+1:end)];
    else
        out{i}=p1; out{i+1}=p2;
    end
end
if mod(n,2)==1, out{n}=unwrapCell(pop{n}); end
end

function out=mutation(pop,p,safe,n)
% The repair inserts only usable cells (safe.Gnode), and the repaired piece is
% kept only when every one of its steps keeps the clearance.
out=cell(size(pop));
for i=1:numel(pop)
    gene=unwrapCell(pop{i}); m=numel(gene);
    if rand<p && m>=4
        pts=sort(randi([2 m-1],1,2));
        repaired=generate_continuous_path([gene(pts(1)) gene(pts(2))],safe.Gnode,n);
        if ~isempty(repaired) && stepsKeepClearance(repaired,safe,n)
            out{i}=[gene(1:pts(1)-1) repaired gene(pts(2)+1:end)];
        else
            out{i}=gene;
        end
    else
        out{i}=gene;
    end
end
end

function p=generate_continuous_path(gene,G,n)
% Original midpoint insertion/repair logic from DAGA_grid.m.
i=1;
p=gene;
length_gene=numel(p);
max_iteration=0;
while i<length_gene
    [r_now,c_now]=position2rc(p(i),n);
    [r_next,c_next]=position2rc(p(i+1),n);

    while max(abs(r_now-r_next),abs(c_now-c_next))>1
        r_inset=floor((r_now+r_next)/2);
        c_inset=floor((c_now+c_next)/2);

        if G(r_inset,c_inset)==0
            number_inset=r_inset+(c_inset-1)*n;
            p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
            max_iteration=max_iteration+1;
        else
            if (c_inset>1) && (G(r_inset,c_inset-1)==0) && ...
                    ((r_inset+(c_inset-2)*n)~=p(i)) && ...
                    ((r_inset+(c_inset-2)*n)~=p(i+1))
                c_inset=c_inset-1;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (c_inset<n) && (G(r_inset,c_inset+1)==0) && ...
                    ((r_inset+c_inset*n)~=p(i)) && ...
                    ((r_inset+c_inset*n)~=p(i+1))
                c_inset=c_inset+1;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (r_inset>1) && (G(r_inset-1,c_inset)==0) && ...
                    ((r_inset-1+(c_inset-1)*n)~=p(i)) && ...
                    ((r_inset-1+(c_inset-1)*n)~=p(i+1))
                r_inset=r_inset-1;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (r_inset<n) && (G(r_inset+1,c_inset)==0) && ...
                    ((r_inset+1+(c_inset-1)*n)~=p(i)) && ...
                    ((r_inset+1+(c_inset-1)*n)~=p(i+1))
                r_inset=r_inset+1;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (c_inset>2) && (G(r_inset,c_inset-2)==0) && ...
                    ((r_inset+(c_inset-3)*n)~=p(i)) && ...
                    ((r_inset+(c_inset-3)*n)~=p(i+1))
                c_inset=c_inset-2;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (c_inset<n-1) && (G(r_inset,c_inset+2)==0) && ...
                    ((r_inset+(c_inset+1)*n)~=p(i)) && ...
                    ((r_inset+(c_inset+1)*n)~=p(i+1))
                c_inset=c_inset+2;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (r_inset>2) && (G(r_inset-2,c_inset)==0) && ...
                    ((r_inset-2+(c_inset-1)*n)~=p(i)) && ...
                    ((r_inset-2+(c_inset-1)*n)~=p(i+1))
                r_inset=r_inset-2;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            elseif (r_inset<n-1) && (G(r_inset+2,c_inset)==0) && ...
                    ((r_inset+2+(c_inset-1)*n)~=p(i)) && ...
                    ((r_inset+2+(c_inset-1)*n)~=p(i+1))
                r_inset=r_inset+2;
                number_inset=r_inset+(c_inset-1)*n;
                p=[p(1:i),number_inset,p(i+1:end)]; %#ok<AGROW>
                max_iteration=max_iteration+1;
            else
                p=[];
                break;
            end
        end

        r_next=r_inset;
        c_next=c_inset;
        if max_iteration>500
            p=[];
            break;
        end
    end

    if isempty(p), break; end
    length_gene=numel(p);
    i=i+1;
end

if numel(p)>100
    p=[];
end
end

function out=GenerateSmoothPath(pop,safe,n)
% A waypoint is dropped when the straight line between its neighbours keeps
% the clearance (before: when the rectangle between them was free).
out=cell(size(pop));
for i=1:numel(pop)
    p=unwrapCell(pop{i});
    if numel(p)<3, out{i}=p; continue; end
    j=1;
    while j<=numel(p)-2
        if lineSafe(p(j),p(j+2),safe,n)
            p(j+1)=[];
        else
            j=j+1;
        end
    end
    out{i}=p;
end
end

%% ===================== Obstacle clearance helpers =====================
function [clearanceM,source]=clearanceSetting(opts)
% Clearance in metres: opts.clearanceM, else robot diameter/2 + body gap,
% else 0.762 m (2.5 ft).
if isfield(opts,'clearanceM') && ~isempty(opts.clearanceM)
    clearanceM=double(opts.clearanceM); source='clearanceM';
elseif isfield(opts,'robotDiameterM') && ~isempty(opts.robotDiameterM)
    clearanceM=double(opts.robotDiameterM)/2+getOpt(opts,'bodyGapM',0);
    source='robotDiameterM/2 + bodyGapM';
else
    clearanceM=0.762; source='default 0.762 m (2.5 ft)';
end
if ~isfinite(clearanceM) || clearanceM<=0
    error('DAGA:badClearance', ...
        'The clearance must be a positive distance in metres (for example 0.762).');
end
end

function safe=buildSafety(G,startRC,goalRC,need,opts,n,cellSizeM)
% Usable cells, start/goal exception and allowed moves of every cell.
safe.G=G;
safe.need=need;                    % in cells (clearance / cell size)
Gc=double(getOpt(opts,'clearanceGrid',G)~=0);
if ~isequal(size(Gc),size(G)), error('opts.clearanceGrid must be the size of G.'); end
safe.Gc=Gc;
circles=getOpt(opts,'obstacleCircles',zeros(0,3));
if isempty(circles), circles=zeros(0,3); end
circles=double(circles);
circles(:,3)=circles(:,3)/cellSizeM;   % radius in cells
safe.circles=circles;

% Gap of every cell centre to the nearest obstacle (cells).
gap=cellCentreGap(Gc,circles,n);
safe.centreGapCells=gap;
usable=(G==0) & (gap>=safe.need-1e-9);

% Start/goal exception: the shortest 4-connected way out to a usable cell.
isExc=false(n,n);
for rc=[startRC;goalRC]'
    if usable(rc(1),rc(2)), continue; end
    way=wayOut(rc',G,usable,n);
    for k=1:size(way,1)
        isExc(way(k,1),way(k,2))=true;
    end
end
usable=usable|isExc;
safe.usable=usable;
safe.isExc=isExc;
safe.Gnode=double(~usable);

% Allowed moves (same 8 actions and order as before).
dR=[-1 1 0 0 -1 -1 1 1];
dC=[0 0 -1 1 -1 1 -1 1];
safe.nextCell=zeros(n*n,8);
safe.moveOK=false(n*n,8);
for idx=1:n*n
    [r,c]=ind2sub([n n],idx);
    if ~usable(r,c), continue; end
    for a=1:8
        r2=r+dR(a); c2=c+dC(a);
        if r2<1 || r2>n || c2<1 || c2>n, continue; end
        safe.nextCell(idx,a)=sub2ind([n n],r2,c2);
        if ~usable(r2,c2), continue; end
        if a>4 && (G(r2,c)~=0 || G(r,c2)~=0), continue; end   % no corner cutting
        if isExc(r,c) || isExc(r2,c2)
            safe.moveOK(idx,a)=true;
        else
            safe.moveOK(idx,a)=segGap(r,c,r2,c2,safe)>=safe.need-1e-9;
        end
    end
end

% Can the goal be reached at all with these moves?
seen=false(n*n,1);
q=zeros(n*n,1); head=1; tail=1;
s=sub2ind([n n],startRC(1),startRC(2));
q(1)=s; seen(s)=true;
while head<=tail
    cur=q(head); head=head+1;
    for a=1:8
        if safe.moveOK(cur,a)
            nx=safe.nextCell(cur,a);
            if ~seen(nx)
                seen(nx)=true; tail=tail+1; q(tail)=nx;
            end
        end
    end
end
safe.reachable=seen(sub2ind([n n],goalRC(1),goalRC(2)));
end

function gap=cellCentreGap(Gc,circles,n)
% Distance in cells from every cell centre to the nearest obstacle square
% of Gc or obstacle circle.
gap=inf(n,n);
[RR,CC]=ndgrid(1:n,1:n);
[orow,ocol]=find(Gc~=0);
for k=1:numel(orow)
    gap=min(gap,hypot(max(abs(RR-orow(k))-0.5,0),max(abs(CC-ocol(k))-0.5,0)));
end
for k=1:size(circles,1)
    gap=min(gap,hypot(RR-circles(k,1),CC-circles(k,2))-circles(k,3));
end
end

function way=wayOut(rc,G,usable,n)
% Cells on the shortest 4-connected way over free cells from rc to the
% nearest usable cell (that cell itself not included).
prev=zeros(n,n); seen=false(n,n);
q=zeros(n*n,2); head=1; tail=1;
q(1,:)=rc; seen(rc(1),rc(2))=true;
found=[];
mv=[-1 0;1 0;0 -1;0 1];
while head<=tail
    r=q(head,1); c=q(head,2); head=head+1;
    if usable(r,c), found=[r c]; break; end
    for m=1:4
        r2=r+mv(m,1); c2=c+mv(m,2);
        if r2<1 || r2>n || c2<1 || c2>n || seen(r2,c2) || G(r2,c2)~=0, continue; end
        seen(r2,c2)=true; prev(r2,c2)=sub2ind([n n],r,c);
        tail=tail+1; q(tail,:)=[r2 c2];
    end
end
if isempty(found), way=rc; return; end
way=zeros(0,2);
cur=prev(found(1),found(2));
while cur~=0
    [r,c]=ind2sub([n n],cur);
    way=[r c;way]; %#ok<AGROW>
    cur=prev(r,c);
end
end

function g=segGap(r1,c1,r2,c2,safe)
% Smallest distance, in cells, from the line between two cell centres to the
% obstacle squares of safe.Gc and the obstacle circles. Negative = crosses.
g=squareGap([r1 c1],[r2 c2],safe.Gc,ceil(safe.need)+2);
d=[r2-r1 c2-c1];
L2=sum(d.^2);
for k=1:size(safe.circles,1)
    pr=safe.circles(k,1)-r1; pc=safe.circles(k,2)-c1;
    if L2>0, t=min(1,max(0,(pr*d(1)+pc*d(2))/L2)); else, t=0; end
    g=min(g,hypot(pr-t*d(1),pc-t*d(2))-safe.circles(k,3));
end
end

function g=squareGap(a,b,G,pad)
% Smallest distance, in cells, from the line a-b to the obstacle squares of G
% near it. 0 = touches a corner, -1 = runs through an obstacle.
[nr,nc]=size(G);
r1=max(1,min(a(1),b(1))-pad); r2=min(nr,max(a(1),b(1))+pad);
c1=max(1,min(a(2),b(2))-pad); c2=min(nc,max(a(2),b(2))+pad);
[rr,cc]=find(G(r1:r2,c1:c2)~=0);
g=inf;
if isempty(rr), return; end
rr=rr(:)+r1-1; cc=cc(:)+c1-1;
h=0.5; d=b-a;
t0=zeros(size(rr)); t1=ones(size(rr)); hit=true(size(rr));
P=[-d(1) d(1) -d(2) d(2)];
Q=[a(1)-(rr-h), (rr+h)-a(1), a(2)-(cc-h), (cc+h)-a(2)];
for k=1:4
    if P(k)==0
        hit=hit & Q(:,k)>1e-9;
    elseif P(k)<0
        t0=max(t0,Q(:,k)/P(k));
    else
        t1=min(t1,Q(:,k)/P(k));
    end
end
if any(hit & (t1-t0)>1e-6), g=-1; return; end
g=min(g,min(hypot(max(abs(a(1)-rr)-h,0),max(abs(a(2)-cc)-h,0))));
g=min(g,min(hypot(max(abs(b(1)-rr)-h,0),max(abs(b(2)-cc)-h,0))));
L2=sum(d.^2);
for sr=[-h h]
    for sc=[-h h]
        pr=rr+sr-a(1); pc=cc+sc-a(2);
        if L2>0, t=min(1,max(0,(pr*d(1)+pc*d(2))/L2)); else, t=zeros(size(pr)); end
        g=min(g,min(hypot(pr-t*d(1),pc-t*d(2))));
    end
end
end

function ok=lineSafe(a,b,safe,n)
% Does the straight line between cells a and b (linear indices) keep the
% clearance and stay off every blocked cell of G? Not across a start/goal
% exception cell. Results are kept for the rest of this DAGA_plan call.
persistent cache useCache
if ischar(a)                       % 'reset' at the start of each DAGA_plan call
    useCache=n*n<=6400;
    if useCache, cache=zeros(n*n,n*n,'int8'); else, cache=[]; end
    ok=true; return;
end
if a==b, ok=true; return; end
if useCache && cache(a,b)~=0, ok=cache(a,b)>0; return; end
[r1,c1]=ind2sub([n n],a); [r2,c2]=ind2sub([n n],b);
ok=~safe.isExc(r1,c1) && ~safe.isExc(r2,c2) && safe.usable(r1,c1) && safe.usable(r2,c2) && ...
    squareGap([r1 c1],[r2 c2],safe.G,1)>1e-6 && segGap(r1,c1,r2,c2,safe)>=safe.need-1e-9;
if useCache
    cache(a,b)=2*int8(ok)-1; cache(b,a)=cache(a,b);
end
end

function ok=stepsKeepClearance(p,safe,n)
% Every step of a repaired piece (neighbouring cells) is an allowed move.
act=[5 1 6; 3 0 4; 7 2 8];
ok=true;
for k=1:numel(p)-1
    if p(k)==p(k+1), continue; end
    [r1,c1]=ind2sub([n n],p(k)); [r2,c2]=ind2sub([n n],p(k+1));
    dr=r2-r1; dc=c2-c1;
    if max(abs(dr),abs(dc))>1 || ~safe.moveOK(p(k),act(dr+2,dc+2))
        ok=false; return;
    end
end
end

function ok=routeKeepsClearance(p,safe,n)
% Every leg of a route is an allowed move or a line that keeps the clearance.
p=unwrapCell(p);
ok=~isempty(p);
act=[5 1 6; 3 0 4; 7 2 8];
for k=1:numel(p)-1
    if p(k)==p(k+1), continue; end
    [r1,c1]=ind2sub([n n],p(k)); [r2,c2]=ind2sub([n n],p(k+1));
    dr=r2-r1; dc=c2-c1;
    if max(abs(dr),abs(dc))<=1
        ok=safe.moveOK(p(k),act(dr+2,dc+2));
    else
        ok=lineSafe(p(k),p(k+1),safe,n);
    end
    if ~ok, return; end
end
end

function rep=clearanceReport(pathRC,safe,n,clearanceM,source,cellSizeM)
% Gap of every leg of the final route, in metres.
nLeg=max(size(pathRC,1)-1,0);
legGapM=inf(nLeg,1);
isExcLeg=false(nLeg,1);
for k=1:nLeg
    legGapM(k)=max(segGap(pathRC(k,1),pathRC(k,2),pathRC(k+1,1),pathRC(k+1,2),safe),0)*cellSizeM;
    isExcLeg(k)=safe.isExc(pathRC(k,1),pathRC(k,2)) || safe.isExc(pathRC(k+1,1),pathRC(k+1,2));
end
[er,ec]=find(safe.isExc);
rep.settingM=clearanceM;
rep.source=source;
rep.cellSizeM=cellSizeM;
rep.legGapM=legGapM;
rep.smallestGapM=min([legGapM;inf]);
rep.smallestGapOutsideExceptionM=min([legGapM(~isExcLeg);inf]);
rep.exceptionCells=[er ec];
rep.exceptionLegs=find(isExcLeg);
rep.ok=all(legGapM(~isExcLeg)>=clearanceM-1e-6);
rep.usableCells=nnz(safe.usable);
rep.usableMask=safe.usable;
end

function out=selection(pop,fit)
n=numel(pop); fit(~isfinite(fit))=0;
if sum(fit)<=0, out=pop; return; end
cum=cumsum(fit/sum(fit)); draws=sort(rand(1,n));
out=cell(1,n); j=1;
for i=1:n
    while j<n && draws(i)>cum(j), j=j+1; end
    out{i}=pop{j};
end
end

function d=distanceLinear(a,b,n)
[r1,c1]=position2rc(a,n); [r2,c2]=position2rc(b,n);
d=hypot(r1-r2,c1-c2);
end

function [r,c]=position2rc(pos,n)
[r,c]=ind2sub([n n],pos);
end

function x=unwrapCell(x)
while iscell(x) && isscalar(x), x=x{1}; end
x=x(:).';
end

function L=pathLength(path)
if size(path,1)<2, L=0; else, L=sum(vecnorm(diff(path,1,1),2,2)); end
end

function p=removeConsecutiveDuplicates(p)
if size(p,1)>1
    keep=[true;any(diff(p,1,1)~=0,2)]; p=p(keep,:);
end
end
