function p=plan(p,pose,c,margin,slip,t)
% Exclude both surveyed hazards and all observed panel cells. Reserve a
% tracking corridor at grid corners and enlarge it with EKF uncertainty.
radius=max(1.45,c.body+c.rock+margin);
m=p.map;
n=ceil(radius);
[x,y]=meshgrid(-n:n);
m.detourBuffer=conv2(double(m.blocked),double(x.^2+y.^2<radius^2),'same')>0;
c.directEntry=true;c.connectorClearance=c.body+c.rock+margin;
[p.route,~,p.length,p.cache,stats]=v4.energyRoute(m,pose,c,.035+.22*slip,p.cache);
p.wh=stats.energyWh;
stats.time=t;stats.margin=margin;
if isempty(p.search),p.search=stats;else,p.search(end+1)=stats;end
p.index=1;p.pending=false;p.lastPlan=t;
end
