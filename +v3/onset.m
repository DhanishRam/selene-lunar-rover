function alarm=onset(z,dt)
% Compare the observed change in encoder speed and integrated acceleration
% over exactly the same tick. A stop can dilute the tree's window mean.
% Evaluate the older quarter-second only, allowing a second sample of
% braking to enter the current observation window before raising the alarm.
alarm=false;
if size(z,1)<3,return;end
v=.5*(z(:,1)+z(:,2)); n=floor((numel(v)-1)/2);
change=diff(v(1:n+1))-z(2:n+1,4)*dt;
moving=v(1:n)>.15;
alarm=any(moving & change>.20*v(1:n));
end
