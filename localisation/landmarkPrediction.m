function [z,H]=landmarkPrediction(x,point)
dx=point(1)-x(1);dy=point(2)-x(2);
q=dx^2+dy^2; r=sqrt(q);
if r<1e-5,z=[];H=[];return;end
z=[r;mod(atan2(dy,dx)-x(3)+pi,2*pi)-pi];
H=[-dx/r -dy/r 0 0;dy/q -dx/q -1 0];
end
