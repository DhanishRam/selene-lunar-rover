function [probability, alert, features] = spinPredict(observations, model)
%SPINPREDICT Offline inference from one 20 Hz drive, initially at rest.
% Each row is [leftMps rightMps gyroRadps accelMps2 fixTick correctionM].
% A fix is either absent (0, 0) or accepted on this one-based tick.
% One output per complete non-overlapping group of ten rows.
arguments
    observations (:,6) double {mustBeFinite,mustBeReal}
    model (1,1) struct
end
names = ["speed","low_speed","imu_deficit","fused_deficit","fused_spin", ...
    "fused_spin_std","wheel_accel","body_accel","accel_error","turn_rate", ...
    "yaw_error","fix_rate","fix_age"];
assert(isequal(string(model.features(:))', names), 'SELENE:spinSchema','Wrong feature order.');
mu = reshape(model.mean,1,[]);
scale = reshape(model.scale,1,[]);
weights = model.weights(:);
assert(all([numel(mu),numel(scale),numel(weights)]==13) && all(scale>0) ...
    && isscalar(model.intercept) && isscalar(model.threshold) ...
    && model.threshold>=0 && model.threshold<=1 ...
    && all(isfinite([mu scale weights' model.intercept model.threshold])), ...
    'SELENE:spinModel','Invalid model.');
n = size(observations,1);
fix = observations(:,5);
assert(all((fix==0 & observations(:,6)==0) | fix==(1:n)'), ...
    'SELENE:spinTime','Missing or delayed fix.');
dt = .05;
rim = mean(observations(:,1:2),2);
gyro = observations(:,3);
accel = observations(:,4);
wheel = diff([0; rim])/dt;
lastFix = 0;
rate = 0;
velocity = [0 0];
drift = 0;
deficit = zeros(n,2);
features = zeros(floor(n/10),13);
for k = 1:n
    velocity = velocity + dt*accel(k);
    if max(abs(observations(k,1:2))) < .02
        velocity(:) = 0;
    end
    drift = drift + (velocity(2)-rim(k))*dt;
    if fix(k)~=0
        if lastFix>0
            interval = (k-lastFix)*dt;
            rate = observations(k,6)/interval;
            delta = (observations(k,6)-drift)/interval;
            velocity(2) = velocity(2)+.35*max(-.15,min(.15,delta));
        end
        drift = 0;
        lastFix = k;
    end
    if abs(rim(k))>.15
        deficit(k,:) = max(-1,min(1,1-velocity/rim(k)));
    end
    if mod(k,10)==0
        j = k-9:k;
        speed = mean(rim(j));
        spin = max(0,deficit(j,2));
        yaw = (observations(j,2)-observations(j,1))/.58;
        features(k/10,:) = [speed double(speed<=.15) mean(deficit(j,:),1) ...
            mean(spin) std(spin,1) mean(abs(wheel(j))) mean(abs(accel(j))) ...
            mean(abs(wheel(j)-accel(j))) mean(abs(gyro(j))) ...
            mean(abs(yaw-gyro(j))) rate min(2,(k-lastFix)*dt)];
    end
end
z = ((features-mu)./scale)*weights + model.intercept;
assert(all(isfinite(z)),'SELENE:spinNumeric','Invalid inference.');
probability = 1./(1+exp(-z));
alert = probability>=model.threshold;
end
