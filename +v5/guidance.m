function [u,reason]=guidance(u,pose,m,c,tilt,scan)
%GUIDANCE Only pose estimate, surveyed normals, IMU tilt and range observations.
reason='';
if any(~isfinite([pose(:);tilt(:);scan(:)]))
    u=[0 0];reason='bad sensor packet';return
end
i=round(pose(2))+1;j=round(pose(1))+1;
if i<1 || i>size(m.z,1) || j<1 || j>size(m.z,2) || m.blocked(i,j)
    u=[0 0];reason='outside safe survey';return
end
% Assumed CG height and support half dimensions from the neutral URDF.
reserve=min([.29 .40]-.28314*abs(tan(tilt)));
if reserve<=.07 || any(abs(tilt)>=deg2rad(23))
    u=[0 0];reason='tilt limit';return
end
if min(scan(14:18))<.48
    u=[0 0];reason='scan stop';return
end
if ~c.gradeAware,return;end
grade=max([abs(tilt) atan(m.slope(i,j))]);
cap=max(.22,c.speed/(1+2.1*grade));
u=u-min(max(0,mean(u)-cap/c.radius),max(0,mean(u)));
end
