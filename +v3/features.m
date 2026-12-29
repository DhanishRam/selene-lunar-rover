function x=features(z,deficits,correction,track)
% Inputs end at the current tick. Only sensor readings and an EKF residual.
missing=~isfinite(correction);
if missing,correction=0;end
yaw=(z(:,2)-z(:,1))/track;
x=[mean(deficits) mean(abs(yaw-z(:,3))) mean(abs(z(:,4))) correction double(missing)];
end
