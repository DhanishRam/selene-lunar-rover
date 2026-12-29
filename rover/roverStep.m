function [s2,power] = roverStep(s,u,slip,resistance,c)
%ROVERSTEP Advance [x y heading omegaL omegaR Wh] by one fixed time step.
% Wheel targets and true slip fractions are left/right row pairs.
% Resistance is in newtons. Power is the load (W) for this interval.
previous = s(4:5);
target = max(-c.maxWheel,min(c.maxWheel,u));
% A reversal brakes to rest before the motor can accelerate in reverse.
target(previous.*target < 0 | s(6) <= 0) = 0;
braking = abs(target) < abs(previous);
limit = c.dt*(c.wheelAccel + (c.brakeAccel-c.wheelAccel)*braking);
wheel = previous + max(-limit,min(limit,target-previous));

rim = c.radius*wheel;
ground = rim.*(1-slip);
v = (ground(1)+ground(2))/2;
yaw = (ground(2)-ground(1))/c.track;
turn = yaw*c.dt;
mid = s(3) + turn/2;
xy = s(1:2) + v*c.dt*[cos(mid), sin(mid)];
heading = mod(s(3)+turn+pi,2*pi)-pi;

power = c.idleW + resistance*abs(v) + c.turnW*abs(yaw) ...
    + c.slipW*sum(abs(rim.*slip));
energy = max(0,min(c.capacity,s(6)-power*c.dt/3600));
s2 = [xy, heading, wheel, energy];
end
