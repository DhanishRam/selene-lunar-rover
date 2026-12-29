function [p,u,replanned]=control(p,pose,z,age,ok,drift,slip,panel,t,c,margin)
%CONTROL Onboard only. Keep every observation, brake for a threatened route,
% and repair it using the cached directional cost-to-go once at rest.
u=[0 0];replanned=false;
if max(abs(z(1:2)))>=.013
    p.stillSince=-inf;
elseif ~isfinite(p.stillSince)
    p.stillSince=t;
end
stopped=isfinite(p.stillSince)&&t-p.stillSince>=.09;
if ~isempty(p.stopping)
    if stopped,p.mode=p.stopping;end
    return
end
if ~isempty(panel)
    p.map=addPanel(p.map,panel);
    path=[pose(1:2);p.route(p.index:end,:)];
    radius=max(1.45,c.body+c.rock+margin);
    for j=2:size(path,1)
        if segmentClearance(path(j-1,:),path(j,:),panel,radius)<0
            p.pending=true;break
        end
    end
end
if drift,p.drift=p.drift+c.dt;else,p.drift=0;end
if brakeRequired(z,c)
    p=halt(p,stopped,'range brake');return
end
if p.drift>.35
    p=halt(p,stopped,'gyro disagreement');return
end
remaining=norm(pose(1:2)-p.map.goal);
if isempty(p.route),p=halt(p,stopped,'no route');return;end
budget=z(9)-c.capacity*c.reserve-c.stopWh;
if budget<remaining*(6+c.idleW/c.speed)/3600 || (p.launch && budget<p.wh)
    p=halt(p,stopped,'energy reserve');return
end
p.launch=false;
% Guard the planning envelope when motion uncertainty grows past the
% separation reserved by a two-metre grid corridor.
if age>=c.lostStop || margin+c.body+c.rock>2 || strcmp(p.mode,'relocalise')
    if ~strcmp(p.mode,'relocalise'),p.wait=t;p.stable=0;p.lastStable=-inf;end
    if ok && age<c.lostSlow && margin+c.body+c.rock<2
        % Count corrections in acquisition order. Using age at delivery
        % between packets would reset this count even for constant delay.
        if t-age-p.lastStable>c.lostSlow,p.stable=0;end
        p.lastStable=t-age;
        p.stable=p.stable+1;
    elseif age>=c.lostStop
        p.stable=0;
    end
    if p.stable<2
        p.mode='relocalise';p.reason='await two consistent fixes';
        if t-p.wait>=c.maxWait,p=halt(p,stopped,'fix timeout');end
        return
    end
    p.mode='drive';p.reason='consistent fixes';
end
if p.pending
    p.mode='brake';p.reason='obstruction sensed';
    if ~stopped,return;end
    if p.retries>=c.maxReplans,p=halt(p,true,'retry limit');return;end
    p.retries=p.retries+1;
    p=v4.plan(p,pose,c,margin,slip,t);replanned=true;
    if isempty(p.route),p=halt(p,true,'no route');return;end
    if p.wh>budget,p=halt(p,true,'detour unaffordable');return;end
    p.mode='replan';p.reason='clear detour';return
end
if t-p.energyCheck>=1 && budget<.006*remaining
    probe=v4.plan(p,pose,c,margin,slip,t);p.energyCheck=t;
    if probe.wh>budget,p=halt(p,stopped,'energy reserve');return;end
end
if remaining<=.23
    p.mode='brake';p.reason='goal stop';
    if stopped,p.mode='arrive';p.reason='stopped at estimate';end
    return
end
while p.index<size(p.route,1) && norm(p.route(p.index,:)-pose(1:2))<.21
    p.index=p.index+1;
end
speed=c.speed;p.mode='drive';p.reason='waypoint';
if age>=c.lostSlow || slip || drift
    speed=min(speed,.48);p.mode='slow';
    if drift,p.reason='gyro residual';elseif age>=c.lostSlow,p.reason='fix overdue';else,p.reason='slip alert';end
end
% Clearance measured to the forward beam surface. Cap the speed so the
% reaction distance and subsequent braking fit outside the current margin.
accel=c.brakeAccel*c.radius; reaction=c.dt+c.controlPeriod;
cap=sqrt((accel*reaction)^2+2*accel*max(0,z(8)-margin))-accel*reaction;
if cap<speed
    speed=cap;p.mode='slow';p.reason='uncertainty clearance';
end
vw=followRoute(p.route(p.index,:),pose,speed);
u=wheelController(vw(1),max(-c.turnLimit,min(c.turnLimit,vw(2))),c);
end

function p=halt(p,stopped,reason)
p.stopping='abort';p.mode='brake';p.reason=reason;
if stopped,p.mode='abort';end
end
