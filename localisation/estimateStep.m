function [x,P,odo,accepted,drift,correction]=estimateStep(x,P,odo,z,L,c)
v=(z(1)+z(2))/2; rate=(z(2)-z(1))/c.track;
a=rate*c.dt; mid=odo(3)+a*.5;
odo=odo+[v*c.dt*cos(mid),v*c.dt*sin(mid),a]; odo(3)=mod(odo(3)+pi,2*pi)-pi;
drift=abs(z(3)-x(4)-rate)>.18;
gyro=z(3);
if drift,gyro=rate+x(4);end
[x,F]=motionPrediction(x,v,gyro,c.dt);
% Wheel uncertainty scales with travel, and increases under yaw disagreement.
q=(.009+.225*abs(v)+.4*abs(gyro-x(4)-rate))^2*c.dt;
P=F*P*F'; P(1)=P(1)+q;P(6)=P(6)+q;
P(11)=P(11)+c.dt*(.002^2+.002*drift); P(16)=P(16)+c.dt*2e-7;
accepted=false;correction=nan;
if z(5)>0
    old=x;
    [x,P,accepted]=correctFix(x,P,z(6:7)',L(z(5),:));
    if accepted,correction=(old(1)-x(1))*cos(x(3))+(old(2)-x(2))*sin(x(3));end
end
end
