function checkNavigation4()
%CHECKNAVIGATION4 Reproduce all of the v3 timeouts and close passes in v4.
root=fileparts(fileparts(mfilename('fullpath')));
old=readtable(fullfile(root,'documentation','evidence','varied.csv'),'TextType','string');
test=old(old.outcome=="timeout"|old.minGap<.16,:);
assert(height(test)==7 && sum(test.outcome=="timeout")==5);
for row=1:height(test)
    r=test(row,:);
    c=v4.trial(4,r.seed,r.condition,r.detector);
    baseline=v4.trial(3,r.seed,r.condition,r.detector);
    assert(isequaln(rmfield(c,{'v4','revision'}),rmfield(baseline,'revision')));
    q=runMission(c);b=q.summary;
    assert(strcmp(b.outcome,'success') && b.time<=165 && b.charge>=c.reserve);
    assert(b.gap>=c.margin && ~b.fallback && ~b.restarts && b.residual<.01);
    assert(~q.search(1).reused && numel(q.search)==1+b.replans && b.replans>0);
    assert(all([q.search(2:end).reused]) && any([q.search(2:end).directEntry]));
    assert(all(isfinite([q.search.energyWh]))&&all([q.search.seconds]>0));
    assert(all(q.margin>=c.margin) && max(q.margin)>min(q.margin));
    assert(abs(sum(q.power)*c.dt/3600-(c.startWh-q.obs(end,9)))<1e-10);
    if r.condition=="delayed"
        indices=find(q.obs(:,5)>0);
        assert(all(q.fixStamp(indices)==indices-2));
        assert(all(q.fixStamp(q.obs(:,5)==0)==0));
    end
    assert(isempty(q.plans(1).panel));
    known=zeros(0,2);
    for plan=q.plans(2:end)
        k=round(plan.time/c.dt);
        added=setdiff(plan.panel,known,'rows');
        assert(all(ismember(known,plan.panel,'rows')));
        assert(all(sum((added-q.truth(k,1:2)).^2,2)<=c.lookout^2+1e-9));
        known=plan.panel;
    end
end

% A future operator event must not change earlier estimates or controls.
c=selene4Config(6111,'obstacle','tree');
q=runMission(c);assert(isequaln(q,runMission(c)));
c.events=struct('time',6,'kind','battery','value',.14);r=runMission(c);
assert(isequaln(q.estimate(1:119,:),r.estimate(1:119,:)) && ...
    isequal(q.commands(1:120,:),r.commands(1:120,:)) && strcmp(r.summary.outcome,'abort'));
[settings,survey]=onboardInputs(c,q.map);
assert(~any(isfield(settings,{'seed','v3','v4','events','condition','noiseSeed'})));
assert(~any(isfield(survey,{'panels','traction','seed','patch'})));
c=selene4Config(6107,'loss','tree');c.v3.fixDelay=1;
q=runMission(c);assert(strcmp(q.summary.outcome,'success')&&any(strcmp(q.mode,'relocalise')));
c.v3.fixDelay=2.1;q=runMission(c);
assert(~any(q.fixAccepted)&&strcmp(q.summary.reason,'fix timeout'));
c=selene4Config(6111,'combined');c.deadline=4;
q=runMission(c);
assert(strcmp(q.summary.outcome,'timeout')&&q.summary.residual<.01&&~any(q.commands(end,:)));

% A larger position covariance must enlarge the buffer, reduce commanded
% speed near a hazard and eventually force a stop to await reliable fixes.
c=selene4Config(6111,'nominal');[cfg,m]=onboardInputs(c,variableTerrain(c));
[x,P]=initialEstimate(m);pose=x(1:3)';p=v4.start(m,cfg,P);
z=[0 0 0 0 0 nan nan .82 cfg.startWh];
low=v4.margin(P,cfg);high=v4.margin(36*P,cfg);
[~,u]=v4.control(p,pose,z,0,false,false,false,[],.05,cfg,low);
[~,v]=v4.control(p,pose,z,0,false,false,false,[],.05,cfg,high);
assert(high>low && mean(v)<mean(u) && mean(v)>0);
[st,stop]=v4.control(p,pose,z,0,false,false,false,[],.05,cfg,v4.margin(400*P,cfg));
assert(all(stop==0)&&strcmp(st.mode,'relocalise'));

cases=["wall" "battery" "drift" "blackout" "compound"];
reasons=["no route" "energy reserve" "gyro disagreement" "fix timeout" "no route"];
for i=1:numel(cases)
    for detector=["rule" "tree"]
        q=runMission(selene4Config(6111,cases(i),detector));
        b=q.summary;
        assert(strcmp(b.outcome,'abort')&&strcmp(b.reason,reasons(i)));
        assert(b.gap>=c.margin && b.restarts==0 && b.residual<.01 && ~b.fallback);
        idx=find(strcmp({q.events.reason},b.reason),1);
        k=round(q.events(idx).time/q.config.dt);
        assert(all(q.commands(k+1:end,:)==0,'all'));
    end
end
end
