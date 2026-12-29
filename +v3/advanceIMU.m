function [velocity,deficit]=advanceIMU(velocity,z,dt)
% Integrate *measured* longitudinal acceleration since the last stop.
% A zero-velocity update is permitted only when both encoders indicate rest.
velocity=velocity+dt*z(4);
if abs(z(1))<.02 && abs(z(2))<.02,velocity=0;end
rim=(z(1)+z(2))*.5;
deficit=0;
if abs(rim)>.15
    deficit=max(-1,min(1,1-velocity/rim));
end
end
