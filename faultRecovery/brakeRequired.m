function flag=brakeRequired(z,c)
v=max(0,.5*(z(1)+z(2)));
flag=z(8)<=v*v/(2*c.brakeAccel*c.radius)+v*(c.dt+c.controlPeriod)+.08;
end
