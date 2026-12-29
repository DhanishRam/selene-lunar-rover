function checkCore(id)
root=fileparts(fileparts(mfilename('fullpath')));
c=seleneConfig(); [m,h]=seededTerrain(c);
if id<=6,t=readtable(fullfile(root,'data','SELENE-terrain.csv'));end
if id>=11&&id<=18,r=referenceRoutes();a=loadReference();end
if id>=41&&id<=50,[x,P,w]=initialEstimate(m);end
if id>=71&&id<=73
    M=[runList('development');runList('validation');runList('final');runList('extension')];
end
switch id
case 1
    a=loadReference(t);assert(isequal(size(a.blocked),[41 61]) && height(t)==2501);
case 2
    a=loadReference(flipud(t));ix=sub2ind(size(a.penalty),t.y_m+1,t.x_m+1);
    assert(isequal(a.penalty(ix),t.terrain_penalty) && isequal(a.blocked(ix),logical(t.blocked)));
case 3
    t(2,:)=t(1,:);reject(@()loadReference(t),'SELENE:duplicate');
case 4
    reject(@()loadReference(t(2:end,:)),'SELENE:size');
case 5
    for v=[-1 NaN Inf],t.terrain_penalty(5)=v;reject(@()loadReference(t),'SELENE:cost');end
case 6
    t.blocked(t.x_m==2&t.y_m==20)=1;reject(@()loadReference(t),'SELENE:endpoint');
case 7
    [a,b]=seededTerrain(c);assert(isequal(a,m)&&isequal(b,h));
case 8
    other=seededTerrain(seleneConfig(902));assert(~isequal(m.z,other.z)&&~isequal(m.blocked,other.blocked));
case 9
    [gx,gy]=gradient(m.z);assert(isequal(hypot(gx,gy),m.slope)&&any(m.slope(:)>=c.slopeLimit));
    assert(all(m.blocked(m.slope>=c.slopeLimit)));
case 10
    point=[5 5];assert(segmentClearance([4 4.1],[6 4.1],point,c.rock+c.body)>0);
    assert(segmentClearance([4 4.1],[6 4.1],point,c.rock+c.body+c.margin)<0);
case 11
    assert(r.distance==70&&size(r.short,1)==71);
case 12
    assert(size(r.weighted,1)==97 && r.repriced>r.cost);
case 13
    assert(round(r.cost,3)==108.045);
case 14
    for p={r.short,r.weighted}
        v=p{1};assert(all(sum(abs(diff(v)),2)==1)&&isequal(v(1,:),a.start)&&isequal(v(end,:),a.goal));
        assert(~any(a.blocked(sub2ind(size(a.blocked),v(:,2)+1,v(:,1)+1))));
    end
case 15
    [~,d]=gridRoute(a.blocked,ones(size(a.blocked)),a.start,a.goal,false);
    assert(d==r.distance&&abs(r.cost-r.dijkstra)<1e-9);
case 16
    [p,d]=gridRoute(a.blocked,1+3*a.penalty,a.start,a.start,true);assert(d==0&&isequal(p,a.start));
case 17
    v=r.detour;assert(isequal(v(1,:),[30 40])&&isequal(v(end,:),a.goal)&&size(v,1)==73&&...
        round(r.remaining,3)==114.942&&~any(v(:,1)==32&v(:,2)>=21));
case 18
    assert(isempty(r.none)&&isinf(r.infinity)&&all(r.command==0));
case 19
    assert(segmentClearance([0 0],[1 1],[0 1],c.body+c.rock)<0);
    [p,~]=energyRoute(addPanel(m,h.panel),[17 m.start(2) 0],c);
    for k=2:size(p,1),assert(segmentClearance(p(k-1,:),p(k,:),h.panel,c.body+c.rock+c.margin)>0);end
case 20
    [~,a]=energyRoute(m,[m.start 0],c);[~,b]=energyRoute(m,[m.start pi],c);assert(b>a);
case 29
    assert(segmentClearance([0 0],[3 0],[1.4 .2],.3)<0);
case 35
    assert(strcmp(scoreStop('arrive',0,1,.10,true,false,c),'success'));
    assert(~strcmp(scoreStop('arrive',0,1,.09999,true,false,c),'success'));
case 36
    s=[1 1 0 5 5 .4]; s2=roverStep(s,[5 5],[.4 .4],6,c);
    z=observeRover(s2,0,0,3,false,[],zeros(1,9),c);assert(z(1)*c.dt>s2(1)-s(1));
case 37
    z=observeRover([0 0 0 0 0 .3],0,.021,3,false,[],zeros(1,9),c);assert(z(3)==.021);
case 38
    q=runMission(seleneConfig(901,'loss'));assert(all(q.obs(q.t>=7&q.t<15,5)==0)&&q.obs(q.t==15,5)>0);
case 39
    a=sensorNoise(72,500);b=sensorNoise(72,700);
    assert(isequal(a,b(1:500,:))&&~isequal(a(:,1),a(:,2)));
case 40
    assert(isempty(intersect(fieldnames(m),fieldnames(h))));
    c.events=struct('time',12,'kind','slip','value',.5);
    c.canary=h; c.model=struct('version',1,'canary',c.events);
    probe=m; probe.canary=c.events;
    for field=fieldnames(h)',probe.(field{1})=h.(field{1});end
    [settings,survey]=onboardInputs(c,probe);
    hidden={'seed','noiseSeed','condition','events','key','rep','revision','canary'};
    assert(~any(isfield(settings,hidden)) && ~any(isfield(survey,hidden)));
    assert(~any(isfield(survey,fieldnames(h))) && isequal(settings.model,struct('version',1)));
    a=runMission(c);assert(isequaln(a.config,c)&&isequaln(a.map,m));
    b=runMission();assert(isequaln(a.obs(1:239,:),b.obs(1:239,:)) && isequal(a.commands(1:240,:),b.commands(1:240,:)));
    assert(size(a.obs,2)==9&&nargin('controlTick')==10);
case 41
    assert(isequal(w,[m.start 0])&&isequal(x,[w 0]')&&all(eig(P)>0));
case 42
    [x,P,ok]=correctFix(x,P,m.start'+.05,[]);assert(ok&&norm(x(1:2)-m.start'-.05)<sqrt(2)*.05);
    for k=1:20,[x,P,w]=estimateStep(x,P,w,[1 1 0 0 0 nan nan 8 .4],[],c);end
    assert(abs(w(1)-m.start(1)-1)<1e-10&&abs(x(3))<eps);
case 43
    x(3)=pi-.001;x=motionPrediction(x,0,.1,.05);assert(abs(x(3)+pi-.004)<1e-10);
    assert(isempty(landmarkPrediction(x,x(1:2)')));
case 44
    x=[4;5;.47;.01]; u=@(z)motionPrediction(z,.54,.31,.05);v=@(z)landmarkPrediction(z,[1 7]);
    [~,F]=u(x);[~,H]=v(x);assert(norm(finiteDiff(u,x)-F)<1e-6&&norm(finiteDiff(v,x)-H)<1e-6);
case {45,46}
    q=runMission();
    for k=1:numel(q.t)
        [x,P,w]=estimateStep(x,P,w,q.obs(k,:),m.landmarks,c);
        if id==45,assert(norm(P-P')<1e-10);else,assert(min(eig(P))>=-1e-11);end
    end
case 47
    q=runMission(seleneConfig(901,'loss'));a=q.cov(q.t==6,1);b=q.cov(q.t==14,1);assert(b>a);
case 48
    [new,V,ok]=correctFix(x,P,[500;1],m.landmarks(1,:));assert(~ok&&isequal(x,new)&&isequal(P,V));
case 49
    q=runMission(seleneConfig(901,'loss'));assert(q.cov(q.t==16,1)<q.cov(q.t==14,1));
case 50
    q=runMission();[a,b]=replayEstimates(m,q.obs,c);assert(isequal(a,q.ekf)&&isequal(b,q.wheel));
case 51
    q=runMission(seleneConfig(901,'slip'));assert(any(q.flags(:,1))&&any(strcmp({q.events.reason},'slip alert')));
case 52
    q=runMission(seleneConfig(901,'drift'));assert(any(q.flags(:,3))&&strcmp(q.summary.reason,'gyro disagreement')&&q.summary.residual==0);
case 53
    q=runMission(seleneConfig(901,'blackout'));assert(any(strcmp(q.mode,'relocalise'))&&strcmp(q.summary.reason,'fix timeout'));
case 54
    q=runMission(seleneConfig(901,'loss'));assert(all(strcmp(q.mode(q.t>=15&q.t<16),'relocalise'))&&strcmp(q.summary.outcome,'success'));
case 55
    q=runMission(seleneConfig(901,'obstacle'));assert(q.summary.replans==1&&q.summary.gap>0&&strcmp(q.summary.outcome,'success'));
case 56
    q=runMission(seleneConfig(901,'wall'));assert(strcmp(q.summary.reason,'no route') && isempty(q.plans(end).path)&&q.summary.residual==0);
case 57
    q=runMission(seleneConfig(901,'battery'));assert(strcmp(q.summary.reason,'energy reserve')&&q.summary.charge>.10);
case 58
    q=runMission();assert(q.summary.slipped&&q.summary.dropout&&q.summary.obstacle&&strcmp(q.summary.outcome,'success'));
case 59
    c.maxReplans=0;q=runMission(c);assert(strcmp(q.summary.reason,'retry limit')&&q.summary.replans==0);
case 60
    p=startPolicy(m,c); z=[.8 .8 0 0 0 nan nan .12 .01];
    [p,u]=controlTick(p,[m.start 0],z,7,false,true,true,h.panel,3,c);
    assert(strcmp(p.reason,'range brake')&&all(u==0));
    z(8)=5;[~,u]=controlTick(p,[m.start 0],z,0,true,false,false,[],4,c);assert(all(u==0));
case 71
    assert(height(M)==3400&&numel(unique(M.key))==3400);
case 72
    assert(numel(unique(M.seed))==48&&height(unique(M(:,{'seed','split'})))==48);
case 73
    [g,pair]=findgroups(M.pair); assert(numel(pair)==1200);
    assert(all(splitapply(@(v)numel(unique(v)),M.noise,g)==1));
case 74
    b=tempname;[~,a]=runCampaign('pilot',3,b);[T,v]=runCampaign('pilot',inf,b);
    assert(a.new==3&&v.new==7&&v.skipped==3&&height(T)==10);
case 75
    b=tempname;runCampaign('pilot',1,b);[~,v]=runCampaign('pilot',0,b);
    assert(v.new==0&&v.skipped==1);
case 76
    assert(strcmp(scoreStop('arrive',1,c.deadline,.1,true,false,c),'success'));
    assert(strcmp(scoreStop('arrive',1.01,5,.8,true,false,c),'offTarget'));
    assert(strcmp(scoreStop('arrive',.5,5,.8,false,false,c),'offTarget'));
case 77
    assert(strcmp(scoreStop('drive',.5,c.deadline,.5,false,false,c),'timeout'));
case 78
    assert(strcmp(scoreStop('arrive',0,1,1,true,true,c),'collision'));
case 79
    assert(abs(equalRMSE([1 9])-sqrt(5))<1e-12&&isnan(equalRMSE([1 NaN])));
case 80
    b=tempname; T=runCampaign('pilot',inf,b);a=savedSummary(runList('pilot'),fullfile(b,'records'));
    assert(isequaln(T,a)&&height(a)==10);
otherwise,error('Unknown check %d',id)
end
end
function reject(action,identifier)
try,action();catch e,assert(strcmp(e.identifier,identifier));return;end
error('Expected rejection %s',identifier)
end
function J=finiteDiff(f,x)
D=1e-6*eye(numel(x)); J=zeros(numel(f(x)),numel(x));
for i=1:numel(x),J(:,i)=(f(x+D(:,i))-f(x-D(:,i)))/2e-6;end
end
