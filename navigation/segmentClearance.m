function [gap,nearest]=segmentClearance(a,b,points,radius)
% Exact minimum distance from swept disc to stationary circular obstacles.
if isempty(points),gap=inf; nearest=0;return;end
dx=b(1)-a(1); dy=b(2)-a(2);
x=points(:,1)-a(1); y=points(:,2)-a(2);
t=max(0,min(1,(dx*x+dy*y)/max(eps,dx*dx+dy*dy)));
[d,nearest]=min((x-t*dx).^2+(y-t*dy).^2);
gap=sqrt(d)-radius;
end
