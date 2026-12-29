function [path,wh,lengthM]=energyRoute(m,pose,c,expectedSlip)
% Dijkstra on (cell,incoming direction). The fourth dimension of the cost
% is implicit in the positive-weight edge list. No diagonal shortcuts.
if nargin<4,expectedSlip=.035;end
path=zeros(0,2); wh=inf; lengthM=inf;
[h,w]=size(m.blocked); n=h*w;
a=round(pose(1:2)); b=m.goal;
if any(a<[1 1])||any(a>[w-2 h-2])||m.blocked(a(2)+1,a(1)+1),return;end
inflated=c.body+c.rock+c.margin;
if segmentClearance(pose,a,obstacles(m),inflated)<0,return;end
if inflated>1,error('SELENE:clearance','Grid requires finer footprint checks');end
% Each cardinal grid segment has at least 1 m clearance to all other centres.
A=1+a(2)+a(1)*h; B=1+b(2)+b(1)*h;
if A==B,path=a;wh=norm(a-pose(1:2))*.01;lengthM=norm(a-pose(1:2));return;end
dirs=[0 pi/2 pi -pi/2]; offsets=[h 1 -h -1];
% Reserve an extra grid lane for steering and estimation errors next to
% the newly registered wall. Original terrain retains metric inflation.
blocked=m.blocked;
if isfield(m,'detourBuffer'),blocked=blocked|m.detourBuffer;end
if blocked(A)||blocked(B),return;end
free=find(~blocked); turn=(c.idleW/1.25+c.turnW)/3600;
v=c.speed*(1-min(.6,max(0,expectedSlip)));
edges=cell(4,1);
for j=1:4
    f=free(~blocked(free+offsets(j))); to=f+offsets(j);
    move=(c.idleW/v+6+8*m.penalty(to)+9*max(0,m.z(to)-m.z(f))+2*c.slipW*expectedSlip)/3600;
    da=abs(mod(dirs(j)-dirs+pi,2*pi)-pi);
    src=f+(0:3)*n; dst=repmat(to+(j-1)*n,1,4); weight=move+turn*da;
    edges{j}=[src(:) dst(:) weight(:)];
end
start=4*n+1; finish=start+1;
sides=(0:3)'*n;
E=[vertcat(edges{:}); repmat(start,4,1),A+sides,turn*abs(mod(pose(3)-dirs'+pi,2*pi)-pi);...
    B+sides,repmat(finish,4,1),zeros(4,1)];
G=digraph(E(:,1),E(:,2),E(:,3));
[idx,wh]=shortestpath(G,start,finish,'Method','positive');
if isempty(idx),return;end
idx=mod(idx(2:end-1)'-1,n)+1;
pts=[m.X(idx) m.Y(idx)];
keep=[true;any(diff(pts,2,1)~=0,2);true]; path=pts(keep,:);
lengthM=numel(idx)-1+norm(a-pose(1:2));
wh=wh+norm(a-pose(1:2))*.01+.004*(size(path,1)-2);
end
