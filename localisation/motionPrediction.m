function [x,F]=motionPrediction(x,v,gyro,dt)
a=(gyro-x(4))*dt; mid=x(3)+a/2; dx=v*dt*cos(mid);dy=v*dt*sin(mid);
x(1)=x(1)+dx; x(2)=x(2)+dy; x(3)=mod(x(3)+a+pi,2*pi)-pi;
F=[1 0 -dy .5*dy*dt;0 1 dx -.5*dx*dt;0 0 1 -dt;0 0 0 1];
end
