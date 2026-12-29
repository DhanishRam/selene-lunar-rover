function [x,P,odo]=initialEstimate(m)
x=[m.start 0 0]'; P=diag([.035 .035 .006 .012].^2); odo=x(1:3)';
end
