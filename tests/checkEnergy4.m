function checkEnergy4()
%CHECKENERGY4 Cross-check cached directional repairs with fresh Dijkstra.
c=seleneConfig(); c.turnLimit=.30; slip=.035;
m=fixture(); pose=[m.start 0];
[p,w,d,s,t]=v4.energyRoute(m,pose,c,slip,[]);
assert(isequal(p,[m.start;m.goal]) && d==7 && ~t.reused && t.expanded>0);
assert(abs(w-oracle(m,pose,c,slip))<1e-11);
[q,e,~,s,u]=v4.energyRoute(m,pose,c,slip,s);
assert(isequal(p,q) && w==e && u.reused && u.expanded==0);
% Independently integrate the steering law across the partial-turn cutoff.
for angle=[0 .01 .17 .59 .60 .61 pi/2 pi]
    [~,rotated,~,s,u]=v4.energyRoute(m,[m.start angle],c,slip,s);
    extra=(integral(@(x) (x/.6).^2,0,min(.6,angle))+max(0,angle-.6))/c.turnLimit;
    assert(u.expanded==0 && abs(u.seconds-t.seconds-extra)<1e-10);
    assert(abs(rotated-w-(c.idleW*extra+c.turnW*angle)/3600)<1e-11);
    assert(rotated>=w && (angle==0 || rotated>w));
end

% Slower turns make the straight, expensive cell preferable to a bypass.
m.penalty(4,5)=12;
[p,~,~,s]=v4.energyRoute(m,pose,c,slip,s);
assert(size(p,1)==2);
fast=c; fast.turnLimit=1.25;
[q,e,~,s]=v4.energyRoute(m,pose,fast,slip,s);
assert(size(q,1)>2 && abs(e-oracle(m,pose,fast,slip))<1e-11);
m.penalty(4,5)=0; m.riskPenalty(4,5)=.001;
[~,e,~,s,t]=v4.energyRoute(m,pose,c,slip,s);
assert(abs(e-w-.001)<1e-11 && abs(t.energyWh-w)<1e-11 && t.riskWh==.001);

% Move the start, discover a wall in stages, disconnect and restore.
pose=[2 3 0];
for first=[4 3 1 3 8]
    m.blocked(:)=false; m.blocked(first:end,5)=true;
    [p,e,~,s,t]=v4.energyRoute(m,pose,c,slip,s);
    ref=oracle(m,pose,c,slip);
    assert(t.reused && t.expanded>0 && (e==ref || abs(e-ref)<1e-11));
    assert(isempty(p)==(first==1) && isinf(t.seconds)==(first==1));
end
[p,e,d,s,t]=v4.energyRoute(m,[m.goal 0],c,slip,s);
assert(isequal(p,m.goal) && e==0 && d==0 && t.seconds==0 && t.expanded==0);
m.blocked(4,9)=true;
[p,e,~,s]=v4.energyRoute(m,pose,c,slip,s);
assert(isempty(p) && e==inf);
m.blocked(4,9)=false;

% Change several kinds of edge cost at once, including decreases.
stream=RandStream('mt19937ar','Seed',603);
for i=1:48
    idx=randi(stream,numel(m.z),1,4);
    m.blocked(idx(1))=~m.blocked(idx(1));
    m.detourBuffer(idx(2))=~m.detourBuffer(idx(2));
    m.z(idx(3))=rand(stream)*2-1;
    m.penalty(idx(4))=rand(stream)*4;
    m.riskPenalty(idx(4))=rand(stream)*.01;
    pose=[randi(stream,10)-1 randi(stream,7)-1 rand(stream)*2*pi-pi];
    if mod(i,10)==0, slip=.3*rand(stream); end
    [p,e,d,s,t]=v4.energyRoute(m,pose,c,slip,s);
    ref=oracle(m,pose,c,slip);
    assert(t.reused && (e==ref || abs(e-ref)<1e-11),'Dijkstra mismatch at edit %d',i);
    if isinf(ref)
        assert(isempty(p) && isinf(d) && isinf(t.seconds));
    else
        checkPath(p,e,d,t,m,pose,c,slip);
    end
end

% A clear direct first leg avoids turning back to the rounded waypoint.
% Increasing the requested clearance makes the shortcut unavailable.
m=fixture(); pose=[1.1 3.45 0]; c.directEntry=true;
m.blocked(6,4)=true;
[p,e,d,s,t]=v4.energyRoute(m,pose,c,slip);
assert(t.directEntry && isequal(p,[pose(1:2);m.goal]) && isfinite(e));
assert(abs(d-norm(m.goal-pose(1:2)))<1e-10);
c.connectorClearance=1.8;
[p,~,~,s,t]=v4.energyRoute(m,pose,c,slip,s);
assert(~t.directEntry && isequal(p(1,:),m.start) && t.reused && t.expanded==0);
c.connectorClearance=3;
[p,e,~,~,t]=v4.energyRoute(m,pose,c,slip,s);
assert(isempty(p) && isinf(e) && isinf(t.seconds));

% A real varied map, with the same first-panel edit for both searches.
% These complete panels are a planner fixture, independent of rover scans.
c=selene3Config(6111,'obstacle','rule','varied');
[m,hazards]=variableTerrain(c);
m.riskPenalty=zeros(size(m.z)); m.detourBuffer=false(size(m.z));
pose=[m.start 0];
[~,~,~,s]=v4.energyRoute(m,pose,c,.035);
m=addPanel(m,hazards.panels{1});
[p,e,d,s,t]=v4.energyRoute(m,pose,c,.035,s);
[pf,ef,df,~,tf]=v4.energyRoute(m,pose,c,.035);
assert(t.reused && t.expanded<tf.expanded && isequal(p,pf) && e==ef && d==df);
assert(abs(e-oracle(m,pose,c,.035))<1e-11);
checkPath(p,e,d,t,m,pose,c,.035);
[~,~,~,~,again]=v4.energyRoute(m,pose,c,.035,s);
assert(again.expanded==0);
end

function m=fixture()
m.blocked=false(7,10); m.detourBuffer=m.blocked;
m.z=zeros(7,10); m.penalty=m.z; m.riskPenalty=m.z;
m.start=[1 3]; m.goal=[8 3];
end

function wh=oracle(m,pose,c,slip)
% Independent forward graph, explicit edge per arrival and departure pair.
blocked=m.blocked|m.detourBuffer; [h,w]=size(blocked); n=h*w;
a=sub2ind([h w],pose(2)+1,pose(1)+1);
b=sub2ind([h w],m.goal(2)+1,m.goal(1)+1);
if blocked(a) || blocked(b), wh=inf; return; end
if a==b, wh=0; return; end
source=4*n+1; target=source+1;
theta=[0 pi/2 pi -pi/2]; speed=min(c.speed,c.radius*c.maxWheel);
pause=speed/(2*c.radius)*(1/c.wheelAccel+1/c.brakeAccel);
turn=@(a) c.turnW*a+c.idleW*(a-.4)/c.turnLimit;
E=cell(4,5);
for j=1:4
    [y,x]=find(~blocked);
    xx=x+round(cos(theta(j))); yy=y+round(sin(theta(j)));
    valid=xx>=1 & xx<=w & yy>=1 & yy<=h;
    u=sub2ind([h w],y(valid),x(valid));
    v=sub2ind([h w],yy(valid),xx(valid));
    u=u(~blocked(v)); v=v(~blocked(v));
    dt=1/(speed*(1-slip));
    move=dt*(c.idleW+2*c.slipW*speed*slip)+6+8*m.penalty(v)+ ...
        9*max(0,m.z(v)-m.z(u))+3600*m.riskPenalty(v);
    dest=v+(j-1)*n;
    for k=1:4
        angle=acos(cos(theta(j)-theta(k)));
        cost=move+(j~=k)*(turn(angle)+pause*c.idleW);
        E{j,k}=[u+(k-1)*n dest cost];
    end
    if any(u==a)
        angle=acos(cos(theta(j)-pose(3)));
        startTurn=turn(angle);
        if angle<.60, startTurn=c.turnW*angle+c.idleW*angle^3/(1.08*c.turnLimit); end
        E{j,5}=[source dest(u==a) move(u==a)+startTurn+pause*c.idleW];
    end
end
E=[vertcat(E{:}); b+(0:3)'*n repmat(target,4,1) zeros(4,1)];
G=digraph(E(:,1),E(:,2),E(:,3),target);
[~,joules]=shortestpath(G,source,target,'Method','positive');
wh=joules/3600;
end

function checkPath(p,e,d,t,m,pose,c,slip)
assert(isequal(p(1,:),pose(1:2)) && isequal(p(end,:),m.goal));
leg=diff(p,1,1);
assert(all(sum(leg~=0,2)==1) && sum(abs(leg),'all')==d);
theta=[pose(3);atan2(leg(:,2),leg(:,1))];
angle=abs(mod(diff(theta)+pi,2*pi)-pi);
yaw=sum(angle);
motionLoss=angle-.4;
motionLoss(angle<.60)=angle(angle<.60).^3/1.08;
stops=size(leg,1);
seconds=d/(c.speed*(1-slip))+sum(motionLoss)/c.turnLimit+ ...
    stops*c.speed/(2*c.radius)*(1/c.wheelAccel+1/c.brakeAccel);
assert(abs(t.seconds-seconds)<1e-10);
joules=seconds*c.idleW+yaw*c.turnW+2*d*c.slipW*slip/(1-slip);
risk=0;
for j=1:stops
    xy=p(j,:)+(0:norm(leg(j,:)))'*sign(leg(j,:));
    id=sub2ind(size(m.z),xy(:,2)+1,xy(:,1)+1);
    assert(~any(m.blocked(id) | m.detourBuffer(id)));
    joules=joules+sum(6+8*m.penalty(id(2:end))+9*max(0,diff(m.z(id))));
    risk=risk+sum(m.riskPenalty(id(2:end)));
end
assert(abs(e-(joules/3600+risk))<1e-11 && abs(t.energyWh-joules/3600)<1e-11);
end
