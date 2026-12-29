function [a,lag]=disturbances(c,a)
% Simulator-only impairments. Delays apply to complete landmark packets.
v=c.v3;
validateattributes(v.fixDelay,{'double'},{'scalar','real','finite','nonnegative'});
validateattributes(v.gyroDrift,{'double'},{'scalar','real','finite'});
validateattributes(v.wheelRatio,{'double'},{'scalar','real','finite','positive'});
lag=round(v.fixDelay/c.dt);
assert(abs(lag*c.dt-v.fixDelay)<1e-9,'SELENE:delay','Use whole ticks for the sensor delay.');
t=(1:numel(a.hidden))'*c.dt;
if ~isempty(v.blackout)
    validateattributes(v.blackout,{'double'},{'ncols',2,'real','finite','nonnegative'});
    assert(all(v.blackout(:,1)<v.blackout(:,2)),'SELENE:blackout','Each loss interval needs a later end.');
    for i=1:size(v.blackout,1)
        a.hidden=a.hidden | (t>=v.blackout(i,1) & t<v.blackout(i,2));
    end
end
a.bias=a.bias+v.gyroDrift*t;
end
