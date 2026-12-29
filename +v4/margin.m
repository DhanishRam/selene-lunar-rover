function clearance=margin(P,c)
% The larger eigenvalue gives the major axis of the planar 95% ellipse.
lambda=.5*(P(1,1)+P(2,2)+hypot(P(1,1)-P(2,2),2*P(1,2)));
clearance=c.margin+sqrt(max(0,lambda)*(-2*log(.05)));
end
