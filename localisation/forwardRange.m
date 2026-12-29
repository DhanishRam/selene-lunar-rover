function range=forwardRange(s,points,radius,gap)
% Simulated short-range proximity sensor plus footprint-width forward beam.
if gap>8,range=8;return;end
if gap<.065,range=0;return;end
x=points(:,1)-s(1);y=points(:,2)-s(2);
along=x*cos(s(3))+y*sin(s(3)); side=y*cos(s(3))-x*sin(s(3));
sel=along>0 & abs(side)<radius;
range=min([8;along(sel)-sqrt(radius^2-side(sel).^2)]);
end
