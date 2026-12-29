function u = wheelController(v,w,c)
%WHEELCONTROLLER Map m/s and rad/s to left and right shaft rates, rad/s.
% Scale both speeds together so saturation preserves requested curvature.
halfDifference = 0.5*c.track*w;
u = [v-halfDifference, v+halfDifference]/c.radius;
u = u/max(1,max(abs(u))/c.maxWheel);
end
