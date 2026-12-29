function [path,wh,d,state,stats] = energyRoute(m,pose,c,expectedSlip,state)
%ENERGYROUTE Incremental shortest paths on (cell, incoming direction).
% Pass state back for a changed map or pose. wh includes optional riskWh.
% The predicted physical consumption for the selected path is stats.energyWh.
if nargin<4 || isempty(expectedSlip), expectedSlip=.035; end
if nargin<5, state=[]; end
[h,w]=size(m.blocked); n=h*w;
assert(c.turnLimit>0 && c.speed>0 && isfinite(c.turnLimit) && isfinite(c.speed));
assert(isscalar(expectedSlip) && expectedSlip>=0 && expectedSlip<1);
assert(c.body+c.rock+c.margin<=1,'SELENE:clearance','Footprint exceeds grid spacing');
blocked=m.blocked;
if isfield(m,'detourBuffer'), blocked=blocked | m.detourBuffer; end
risk=zeros(h,w);
if isfield(m,'riskPenalty')
    risk=m.riskPenalty;
    assert(isequal(size(risk),[h w]) && all(risk(:)>=0 & isfinite(risk(:))), ...
        'SELENE:risk','Expected a finite nonnegative Wh penalty per cell');
end
assert(isequal(size(m.penalty),[h w],size(m.z)) && all(m.penalty(:)>=0 & ...
    isfinite(m.penalty(:)) & isfinite(m.z(:))),'SELENE:terrain','Invalid energy map');
goal=sub2ind([h w],m.goal(2)+1,m.goal(1)+1);
reused=~isempty(state) && isequal(state.shape,[h w]) && state.goal==goal;
if ~reused
    % Directions E, N, W, S. Out-of-bounds edges point to self with Inf cost.
    cellId=(1:n)'; x=floor((cellId-1)/h); y=mod(cellId-1,h);
    nb=cellId+[h 1 -h -1].*[x<w-1 y<h-1 x>0 y>0];
    state=struct('shape',[h w],'goal',goal,'nb',nb,'next',nb+n*(0:3), ...
        'prev',nb(:,[3 4 1 2]),'g',inf(n,4));
end

% One metre of translation. Convert the two slipping wheels' lost travel
% to ground distance. During each turn pay for idle time and yaw work.
cruise=min(c.speed,c.maxWheel*c.radius);
speed=cruise*(1-expectedSlip);
motion=(c.idleW/speed+6+2*c.slipW*expectedSlip/(1-expectedSlip))/3600;
% Time lost relative to cruising through a stop and a return to speed.
stopSeconds=.5*cruise/c.radius*(1/c.wheelAccel+1/c.brakeAccel);
stopWh=c.idleW*stopSeconds/3600;
[corner,cornerSeconds]=turnCost([pi/2 pi],c);
corner=corner+stopWh;
nb=state.nb;
edge=motion+(8*m.penalty(nb)+9*max(0,m.z(nb)-m.z(:)))/3600+risk(nb);
edge(blocked(:) | blocked(nb) | nb==(1:n)')=inf;

if reused
    dirty=any(edge~=state.edge,2);
    if any(corner~=state.corner), dirty(:)=true; end
    dirty(goal)=dirty(goal) || state.goalBlocked~=blocked(goal);
else
    dirty=false(n,1); dirty(goal)=true;
end
[state.g,expanded]=repair(state.g,state.next,state.prev,edge,corner,goal,blocked(goal),dirty);
state.edge=edge; state.corner=corner; state.goalBlocked=blocked(goal);
path=zeros(0,2); wh=inf; d=inf;
stats=struct('expanded',expanded,'reused',reused,'seconds',inf,'energyWh',inf, ...
    'riskWh',0,'directEntry',false);

% Connect the continuous pose to the nearest lattice point. The waypoint
% controller skips targets within 0.21 m, retaining the current heading.
a=round(pose(1:2));
if any(a<0) || any(a>=[w h]) || any(~isfinite(pose(1:3))), return; end
u=1+a(2)+h*a(1);
if blocked(u) || blocked(goal), return; end
offset=a-pose(1:2);
lead=norm(offset);
heading=pose(3); leadAngle=0; leadStop=0;
direct=lead>0 && u~=goal && isfield(c,'directEntry') && c.directEntry;
if lead>0
    [oy,ox]=find(m.blocked);
    clearance=c.body+c.rock+c.margin;
    if isfield(c,'connectorClearance'), clearance=max(clearance,c.connectorClearance); end
    if ~direct && segmentClearance(pose,a,[ox-1 oy-1],clearance)<0, return; end
    if ~direct && lead>=.21
        heading=atan2(offset(2),offset(1));
        leadAngle=abs(mod(heading-pose(3)+pi,2*pi)-pi);
        leadStop=1;
    end
end
[leadTurnWh,leadTurnSeconds]=turnCost(leadAngle,c);
leadWh=lead*(motion+8*m.penalty(u)/3600)+leadTurnWh+leadStop*stopWh;
if u==goal
    path=a; d=lead; wh=leadWh;
    stats.seconds=lead/speed+leadTurnSeconds+leadStop*stopSeconds;
    stats.energyWh=wh;
    return
end
dirs=[0 pi/2 pi -pi/2];
angles=abs(mod(dirs-heading+pi,2*pi)-pi);
[initialWh,initialSeconds]=turnCost(angles,c);
g=state.g;
% The first leg includes one launch and final stop, irrespective of heading.
[cost,j]=min(edge(u,:)+g(state.next(u,:))+initialWh+stopWh);
if ~isfinite(cost), return; end
wh=leadWh+cost;
turnSeconds=leadTurnSeconds+initialSeconds(j); segments=leadStop+1;
turnWh=leadTurnWh+initialWh(j);
path=zeros(4*n+1,2); path(1,:)=a; count=1; steps=0;
penalty=[0 corner];
firstLegWh=0;
while u~=goal
    if count==1, firstLegWh=firstLegWh+edge(u,j)-risk(nb(u,j)); end
    u=nb(u,j); steps=steps+1;
    stats.riskWh=stats.riskWh+risk(u);
    if u==goal, break; end
    % Absolute difference of the four direction indices, wrapped at pi.
    delta=abs((1:4)-j);
    bends=min(delta,4-delta);
    [~,k]=min(edge(u,:)+g(state.next(u,:))+penalty(1+bends));
    assert(g(state.next(u,k))<g(u,j),'SELENE:route','Invalid directional cost descent');
    if j~=k
        count=count+1;
        path(count,:)=[floor((u-1)/h) mod(u-1,h)];
        turnSeconds=turnSeconds+cornerSeconds(bends(k));
        turnWh=turnWh+corner(bends(k))-stopWh;
        segments=segments+1;
    end
    j=k;
end
path(count+1,:)=m.goal;
path=path(1:count+1,:);
d=lead+steps;
if direct
    % The continuous shortcut is optional. If its swept disc is unsafe,
    % search from the heading after approaching the anchor instead.
    if segmentClearance(pose,path(2,:),[ox-1 oy-1],clearance)<0
        c.directEntry=false;
        [path,wh,d,state,stats]=v4.energyRoute(m,pose,c,expectedSlip,state);
        stats.expanded=expanded; stats.reused=reused;
        return
    end
    % Reprice the actual first length at the grid leg's mean Wh per metre.
    % Keep discrete risk charges and recompute all changes of heading.
    gridLength=norm(path(2,:)-a);
    path(1,:)=pose(1:2);
    legs=diff(path,1,1);
    directLength=norm(legs(1,:));
    headings=[pose(3);atan2(legs(:,2),legs(:,1))];
    angles=abs(mod(diff(headings)+pi,2*pi)-pi);
    [actualWh,seconds]=turnCost(angles,c);
    wh=cost+firstLegWh*(directLength/gridLength-1)+sum(actualWh)-turnWh;
    d=steps+directLength-gridLength;
    turnSeconds=sum(seconds);
    stats.directEntry=true;
end
stats.seconds=d/speed+turnSeconds+segments*stopSeconds;
stats.energyWh=wh-stats.riskWh;
end

function [wh,seconds]=turnCost(angle,c)
% followRoute allows forward travel in the final 0.60 rad of a turn.
% Integrate the fraction of cruise speed lost, avoiding a double charge
% for idle power while turning and translating at the same time.
u=min(angle,.60);
seconds=(angle-u+u.^3/(3*.60^2))/c.turnLimit;
wh=(c.idleW*seconds+c.turnW*angle)/3600;
end

function [g,expanded]=repair(g,next,prev,edge,corner,goal,goalBlocked,dirty)
% Dynamic reverse Bellman search. Invalidate stale underestimates first.
% Then propagate decreases from all changed rows, including invalidations.
% Each round only visits predecessors of labels that just changed.
expanded=0;
if ~any(dirty), return; end
for invalidate=[true false]
    active=find(dirty);
    while ~isempty(active)
        q=edge(active,:)+g(next(active,:));
        leftRight=min(q(:,[2 3 4 1]),q(:,[4 1 2 3]))+corner(1);
        rhs=min(min(q,leftRight),q(:,[3 4 1 2])+corner(2));
        if ~goalBlocked, rhs(active==goal,:)=0; end
        old=g(active,:);
        if invalidate
            changed=old<rhs;
            old(changed)=inf;
        else
            changed=old>rhs;
            old(changed)=rhs(changed);
        end
        if ~any(changed,'all'), break; end
        g(active,:)=old;
        expanded=expanded+nnz(changed);
        if invalidate, dirty(active(any(changed,2)))=true; end
        from=prev(active,:);
        active=unique(from(changed));
    end
end
end
