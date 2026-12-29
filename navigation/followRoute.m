function vw=followRoute(route,pose,speed)
if isempty(route), vw=[0 0];return;end
d=route(1,:)-pose(1:2);
angle=atan2(d(2),d(1))-pose(3); angle=atan2(sin(angle),cos(angle));
v=min(speed,1.48*hypot(d(1),d(2)))*max(0,1-(angle/.60)^2);
vw=[v max(-1.5,min(1.5,3.5*angle))];
end
