function f=slipFeatures(z,commands,age,residual,c)
% Causal half-second window. The missing flag distinguishes absent data.
v=(z(:,1)+z(:,2))*.5;
inertial=sum(z(:,4))*c.dt;
f=[mean(abs(v)),mean(abs(commands(:,1)+commands(:,2)))*c.radius/2,...
    mean(abs(z(:,4))),mean(abs((z(:,2)-z(:,1))/c.track-z(:,3))),age,...
    residual,double(~isfinite(residual)),v(end)-v(1)-inertial];
if f(7),f(6)=0;end
end
