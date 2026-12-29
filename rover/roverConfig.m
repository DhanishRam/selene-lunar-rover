function c = roverConfig()
%ROVERCONFIG Synthetic drive parameters shared by simulation and planning.
c.dt = 0.05;          % s
c.radius = 0.14;      % wheel radius, m
c.track = 0.58;       % distance between wheel contact lines, m
c.maxWheel = 8;       % rad/s
c.wheelAccel = 9;     % rad/s^2
c.brakeAccel = 16;    % rad/s^2
c.idleW = 8;          % W
c.turnW = 1.1;        % W per rad/s
c.slipW = 4;          % W per m/s of lost wheel travel
c.capacity = 0.48;    % Wh
end
