function [summary,rows]=checkEstimate4()
%CHECKESTIMATE4 Compare filters on identical delayed observations, offline.
checkPackets();
seeds=6301:6312;
delays=[0 .1 .25 .5 1];
r=zeros(numel(seeds)*numel(delays),10);
row=0;
for seed=seeds
    % Record once. Neither replay filter changes this rover's actions.
    q=runMission(selene3Config(seed,'combined','rule','varied'));
    [c,m]=onboardInputs(q.config,q.map);
    for delay=delays
        lag=round(delay/c.dt);
        assert(abs(delay-lag*c.dt)<1e-10)
        [a,b,count]=compare(q.obs,m,c,lag);
        naive=sum((a-q.truth(:,1:2)).^2,2);
        timed=sum((b-q.truth(:,1:2)).^2,2);
        row=row+1;
        r(row,:)=[seed delay numel(naive) count sqrt(mean(naive)) sqrt(mean(timed)) ...
            sqrt(max(naive)) sqrt(max(timed))];
    end
end
fields={'seed','delayS','ticks','packets','naiveAccepted','timedAccepted',...
    'naiveRMSE','timedRMSE','naiveMaxM','timedMaxM'};
rows=array2table(r,'VariableNames',fields);
s=zeros(numel(delays),10);
for i=1:numel(delays)
    a=r(r(:,2)==delays(i),:);
    % Equal weight per mission. No pooling of ticks across recordings.
    s(i,:)=[delays(i) size(a,1) sum(a(:,3:6),1) sqrt(mean(a(:,7:8).^2,1)) max(a(:,9:10),[],1)];
end
summary=array2table(s,'VariableNames',[{'delayS','missions'} fields(3:end)]);
assert(summary.naiveRMSE(1)==summary.timedRMSE(1))
assert(all(summary.timedRMSE(2:end)<summary.naiveRMSE(2:end)))
end

function [naive,timed,count]=compare(obs,m,c,lag)
N=size(obs,1); naive=zeros(N,2);timed=naive;count=[0 0 0];
[a,A,u]=initialEstimate(m);x=a;P=A;w=u;h=[];
for k=1:N
    z=obs(k,:);
    if k<=lag,z(5:7)=[0 nan nan];else,z(5:7)=obs(k-lag,5:7);end
    stamp=(k-lag)*(z(5)>0);
    [a,A,u,used,driftA,corrA]=estimateStep(a,A,u,z,m.landmarks,c);
    [x,P,w,ok,drift,corr,h]=v4.estimate(x,P,w,z,m.landmarks,c,h,k,stamp);
    if lag==0
        assert(isequaln([a;A(:);used;driftA;corrA],[x;P(:);ok;drift;corr]))
    end
    assert(isequal(u,w)&&max(abs(P-P'),[],'all')<1e-10)
    [~,failure]=chol(P);
    assert(failure==0&&all(isfinite(x)))
    naive(k,:)=a(1:2)';timed(k,:)=x(1:2)';
    count=count+[stamp>0 used ok];
end
end

function checkPackets()
% Overlapping delays beyond one landmark period, including the ring edge.
c=seleneConfig(6301); m.start=[3 7]; L=[11 10];
N=124; rate=.1/c.track;
motion=repmat([.45 .55 rate 0 0 nan nan 8 c.capacity],N,1);
motion(67,3)=rate+.4;
source=motion;
[x,P,w]=initialEstimate(m); ideal=x; h=[];
for k=1:N
    ideal=motionPrediction(ideal,.5,rate,c.dt);
    p=landmarkPrediction(ideal,L);
    source(k,5:7)=[1 p(1)+.05 p(2)+.002];
end
stamps=[20 40 60 80];arrivals=[60 67 85 120];last=0;
for k=1:N
    z=motion(k,:);stamp=0;status='none';
    hit=find(k==arrivals,1);
    if ~isempty(hit)
        stamp=stamps(hit);status='accepted';last=stamp;
    else
        switch k
            case 61,stamp=20;status='stale';
            case 62,stamp=30;status='rejected';
            case 63,stamp=30;status='duplicate';
            case 64,stamp=65;status='future';
            case 65,stamp=31;status='invalid';
            case 66,stamp=32;status='invalid';
            case 68,stamp=35;status='outOfOrder';
            case 69,stamp=40;status='duplicate';
            case 70,stamp=70;status='rejected';
            case 71,status='invalid';
        end
    end
    if stamp>0,z(5:7)=source(stamp,5:7);end
    if k==62||k==70,z(6)=1e4;end
    if k==65,z(5)=2;end
    if k==66,z(7)=nan;end
    if k==71,z(5:7)=source(71,5:7);end
    [a,A,u,~,driftA]=estimateStep(x,P,w,motion(k,:),L,c);
    [x,P,w,ok,drift,corr,h]=v4.estimate(x,P,w,z,L,c,h,k,stamp);
    assert(strcmp(h.status,status)&&h.lastAccepted==last&&numel(h.seen)==41)
    assert(ok==~isempty(hit))
    if ok
        % Independent chronological reference using only delivered packets.
        ref=motion(1:k,:);
        ref(stamps(1:hit),5:7)=source(stamps(1:hit),5:7);
        [a,A,u]=initialEstimate(m);
        for j=1:k
            [a,A,u,accepted,driftA,correction]=estimateStep(a,A,u,ref(j,:),L,c);
            if j==stamp,assert(accepted&&corr==correction);end
        end
    else
        assert(isnan(corr))
    end
    assert(isequal([a;A(:);u';driftA],[x;P(:);w';drift]))
end
end
