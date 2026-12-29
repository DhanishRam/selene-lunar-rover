function [p,u,replanned]=controlTick(p,pose,z,age,ok,drift,slip,panel,t,c)
% Policy inputs are navigation estimates, observed geometry and sensor data.
% A/B share the protective stops. C also slows and attempts reacquisition.
u=[0 0]; replanned=false; advanced=strcmp(c.method,'C');
if max(abs(z(1:2)))>=.013
    p.stillSince=-inf;
elseif ~isfinite(p.stillSince)
    p.stillSince=t;
end
stopped=isfinite(p.stillSince) && t-p.stillSince>=.09;
if ~isempty(panel)
    p.map=addPanel(p.map,panel);p.pending=true;
end
if drift,p.drift=p.drift+c.dt;else,p.drift=0;end
if ~isempty(p.stopping)
    if stopped,p.mode=p.stopping;end
    return
end
if brakeRequired(z,c)
    p=halt(p,stopped,'range brake');return;
end
if p.drift>.35
    p=halt(p,stopped,'gyro disagreement');return
end
remaining=norm(pose(1:2)-p.map.goal);
if isempty(p.route)
    p=halt(p,stopped,'no route');return;
end
% Guaranteed lower bound first, then an exact route budget on new plans
% or when the gauge can no longer fund the conservative remaining estimate.
budget=z(9)-c.capacity*c.reserve-c.stopWh;
if budget < remaining*(6+c.idleW/c.speed)/3600
    p=halt(p,stopped,'energy reserve');return;
end
if t-p.energyCheck>=1 && budget<.006*remaining && ~p.pending
    [~,needed]=energyRoute(p.map,pose,c,.035+.22*slip);
    p.energyCheck=t;
    if needed>budget,p=halt(p,stopped,'energy reserve');return;end
end
if p.lastPlan==0
    if budget<p.wh,p=halt(p,stopped,'energy reserve'); return; end
    p.lastPlan=t;
end
if age>=c.lostStop || strcmp(p.mode,'relocalise')
    if ~advanced,p=halt(p,stopped,'landmarks lost');return;end
    if ~strcmp(p.mode,'relocalise'),p.wait=t;p.stable=0;end
    if ok,p.stable=p.stable+1;elseif age>=1.5,p.stable=0;end
    if p.stable<2
        p.mode='relocalise';p.reason='await two consistent fixes';
        if t-p.wait>=c.maxWait,p=halt(p,stopped,'fix timeout');end
        return;
    end
    p.mode='drive';p.reason='consistent fixes';
end
if p.pending
    p.mode='brake'; p.reason='obstruction sensed';
    if ~stopped,return;end
    if p.retries>=c.maxReplans,p=halt(p,true,'retry limit');return;end
    p.retries=p.retries+1;
    [p.route,p.wh,p.length]=energyRoute(p.map,pose,c,.035+.22*slip);
    replanned=true; p.lastPlan=t; p.index=1; p.pending=false;
    if isempty(p.route),p=halt(p,true,'no route');return;end
    if p.wh>budget,p=halt(p,true,'detour unaffordable');return;end
    p.mode='replan';p.reason='clear detour';return;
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
if advanced && (age>=c.lostSlow||slip||drift)
    speed=.48;p.mode='slow';
    if drift,p.reason='gyro residual';elseif age>=c.lostSlow,p.reason='fix overdue';else,p.reason='slip alert';end
end
vw=followRoute(p.route(p.index,:),pose,speed);
u=wheelController(vw(1),vw(2),c);
end
function p=halt(p,stopped,why)
p.stopping='abort'; p.mode='brake';p.reason=why;
if stopped,p.mode='abort';end
end
