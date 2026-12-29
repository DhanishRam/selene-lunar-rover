function [ekf,odo]=replayEstimates(m,obs,c)
[c,m]=onboardInputs(c,m);
[x,P,w]=initialEstimate(m); ekf=zeros(size(obs,1),4); odo=ekf(:,1:3);
for k=1:size(obs,1)
    [x,P,w]=estimateStep(x,P,w,obs(k,:),m.landmarks,c);
    ekf(k,:)=x'; odo(k,:)=w;
end
end
