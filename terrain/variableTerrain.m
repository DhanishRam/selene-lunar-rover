function [m,hid]=variableTerrain(c)
%VARIABLETERRAIN Synthetic traverse with two successive hidden blockages.
% Keep the world independent of method, detector, fault schedule and budget.
% Screen geometry with the same reference planner for every candidate.
s=RandStream('mt19937ar','Seed',c.seed);
ref=seleneConfig(c.seed);
ref.slopeLimit=c.slopeLimit;
ref.deadline=165; ref.capacity=.75;
for trial=1:80
    m=survey(s,ref);
    [ok,panels]=crossings(s,m,ref);
    if ok,break;end
end
assert(ok,'SELENE:terrain','No feasible crossing on seed %d',c.seed)
hid.traction=.004+.023*rand(s,size(m.X))+.02*min(m.slope,1);
patchStart=m.start(1)+3+rand(s);
hid.patch=[patchStart patchStart+4+rand(s)];
hid.severity=.32+.13*rand(s);
hid.panels=panels; hid.panel=panels{1};
hid.wall=[repmat(hid.panel(1,1),25,1) (0:24)'];
end

function m=survey(s,c)
[X,Y]=meshgrid(0:36,0:24);
m.start=[randi(s,[2 5]) randi(s,[7 17])];
m.goal=[randi(s,[31 34]) randi(s,[7 17])];
% Undulations and craters with raised rims. Larger impacts near the edges
% leave a broad crossing through the middle with variable local gradients.
z=.16*sin(X/4+6*rand(s))+.19*cos((Y+.4*X)/4+6*rand(s))+.043*randn(s,size(X));
for i=1:15
    r=1.3+3.2*rand(s); a=36*rand(s); b=24*rand(s);
    rho=hypot(X-a,Y-b)/r;
    depth=.35+.65*min(1,abs(b-12)/10);
    z=z+depth*r*(.12*exp(-((rho-1)/.24).^2)-.34*max(0,1-rho.^2));
end
[gx,gy]=gradient(z); slope=hypot(gx,gy);
% A boulder field between the two crossings, with scattered outcrops.
u=17+4*rand(s); v=mean([m.start(2) m.goal(2)])+8*rand(s)-4;
rock=hypot((X-u)/1.8,(Y-v)/(1+2*rand(s)))<1;
rock=rock|rand(s,size(X))<.12*max(0,(abs(Y-12)-6)/6);
% Clear the landing and collection areas of rocks.
rock(hypot(X-m.start(1),Y-m.start(2))<3|hypot(X-m.goal(1),Y-m.goal(2))<3)=false;
m.blocked=rock|slope>=c.slopeLimit|X==0|Y==0|X==36|Y==24;
m.X=X; m.Y=Y; m.z=z; m.slope=slope; m.rocks=rock; m.seed=c.seed;
% Charge extra for driving beside known hazards, including crater rims.
near=conv2(double(m.blocked),ones(3),'same')>0;
m.penalty=.9*slope+.17*rand(s,size(X))+3*near;
m.landmarks=[(1:5:36)' 1.5+2*rand(s,8,1);(1:5:36)' 20+2*rand(s,8,1)];
end

function [ok,panels]=crossings(s,m,c)
ok=false; panels=cell(1,2);
pose=[m.start 0]; map=m;
x=[randi(s,[12 14]) randi(s,[24 26])];
for i=1:3
    [path,wh,d]=energyRoute(map,pose,c);
    if isempty(path)||~room(path,map,wh,d,c),return;end
    if i==1 && path(2,1)-path(1,1)<5,return;end
    if i==3,ok=true;return;end
    % Intercept an eastbound leg, then plan from its first in-range cell.
    k=find(path(1:end-1,1)<x(i) & path(2:end,1)>=x(i),1);
    if isempty(k),return;end
    half=randi(s,[1 3]); centre=path(k,2)+randi(s,[-1 1]);
    y=(centre-half:centre+half)';
    if y(1)<3||y(end)>21,return;end
    panel=[repmat(x(i),numel(y),1) y];
    if segmentClearance(panel(1,:),panel(end,:),obstacles(m),2)<0,return;end
    panels{i}=panel;
    pose=approach(path,panel,c.lookout);
    if isempty(pose),return;end
    map=addPanel(m,vertcat(panels{1:i}));
    % Independently check the complete traverse with this knowledge at launch.
    [whole,wh,d]=energyRoute(map,[m.start 0],c);
    if isempty(whole)||~room(whole,map,wh,d,c),return;end
end
end

function pose=approach(path,panel,range)
pose=[];
for j=2:size(path,1)
    delta=path(j,:)-path(j-1,:);
    leg=path(j-1,:)+(0:norm(delta))'*sign(delta);
    k=find(any((leg(:,1)-panel(:,1)').^2+(leg(:,2)-panel(:,2)').^2<=range^2,2),1);
    if ~isempty(k)
        pose=[leg(k,:) atan2(delta(2),delta(1))]; return
    end
end
end

function ok=room(path,map,wh,d,c)
% Use the campaign's travel/turn allowance and leave time for two scans.
t=d/.75+3*size(path,1)+18;
ok=t<c.deadline && wh+(t-d/c.speed)*c.idleW/3600+c.stopWh<(1-c.reserve)*c.capacity;
points=obstacles(map);
for j=2:size(path,1)
    if segmentClearance(path(j-1,:),path(j,:),points,2)<0,ok=false;return;end
end
end
