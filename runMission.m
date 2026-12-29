function out=runMission(c)
%RUNMISSION Deterministic headless simulation. One row per post-motion tick.
if exist('seleneConfig','file')~=2,setupSelene();end
if nargin==0,c=seleneConfig();end
assert(ismember(c.method,{'A','B','C'})&&ismember(c.detector,{'rule','tree'}),'Unknown policy');
assert(ismember(c.condition,{'nominal','slip','loss','obstacle','combined','wall','blackout','drift','compound','battery'}),'Unknown scenario');
isV3=isfield(c,'v3');
isV4=isfield(c,'v4') && c.v4;
if isV4
    assert(isV3 && strcmp(c.method,'C') && isfield(c,'turnLimit'),...
        'SELENE:profile','Use selene4Config for the v4 recovery controller.');
end
varied=isV3 && strcmp(c.v3.terrain,'varied');
isV5=isfield(c,'v5') && c.v5;
six=isV5 && strcmp(c.plant,'six');
if isV5 && ~strcmp(c.site,'synthetic')
    [m,hid]=v5.lunarTerrain(c);
elseif varied
    [m,hid]=variableTerrain(c);
else
    [m,hid]=seededTerrain(c);
end
if isV5
    % Surface gradients are part of the prior survey. Traction is simulator-only.
    if ~isfield(m,'normals')
        [gx,gy]=gradient(m.z);
        m.normals=cat(3,-gx,-gy,ones(size(gx)))./sqrt(1+gx.^2+gy.^2);
        m.slopeDeg=atand(m.slope);m.hazard=2*double(m.blocked);
    end
    if c.gradeAware
        m.riskPenalty=(27.2*1.62/.78)*m.slope.^2/3600;
    end
    if six && isfield(m,'missing')
        % Never let a placeholder elevation enter a wheel support calculation.
        m.blocked=m.blocked | conv2(double(m.missing),ones(3),'same')>0;
    end
    stream=RandStream('mt19937ar','Seed',c.noiseSeed+13);
    auxNoise=randn(stream,round(c.deadline/c.dt),34);
    body=[];knownObs=zeros(0,2);frames=cell(round(c.deadline/c.dt),1);
    if six,physical=v5.roverInitial([m.start 0]);end
end
schedule=missionSchedule(c,round(c.deadline/c.dt));
lag=0;
if isV3,[schedule,lag]=v3.disturbances(c,schedule);end
N=numel(schedule.hidden); noise=sensorNoise(c.noiseSeed,N);
% A known time budget reserves enough ticks to brake from either speed limit.
brakeTick=inf;
if isV3,brakeTick=N-ceil(c.maxWheel/(c.brakeAccel*c.dt));end
if six,brakeTick=min(brakeTick,N-ceil(3/c.dt));end
fixStride=round(c.fixPeriod/c.dt); ctrlStride=round(c.controlPeriod/c.dt);
sampleStride=round(.25/c.dt); width=round(.5/c.dt);
rawConfig=c; rawMap=m; [c,m]=onboardInputs(c,m);
s=[m.start 0 0 0 c.startWh]; [x,P,w]=initialEstimate(m);
if isV4
    p=v4.start(m,c,P);history=[];
    margin=zeros(N,1);stamp=zeros(N,1);accepted=false(N,1);
else
    p=startPolicy(m,c);
end
points=obstacles(m); panel=zeros(0,2); seen=false; deployed=false;
scanning=varied && ismember(rawConfig.condition,{'obstacle','combined'});
if scanning
    targets=vertcat(hid.panels{:});points=[points;targets];
    known=false(size(targets,1),1);deployed=true;
end
if lag>0,packets=repmat([0 nan nan],N,1);end
newTree=strcmp(c.detector,'tree')&&v3.valid(c.model);
legacyTree=strcmp(c.detector,'tree') && isstruct(c.model) && isscalar(c.model) && ...
    isfield(c.model,'version') && isequal(c.model.version,1) && modelAvailable(c.model);
useML=newTree || legacyTree;
guarded=newTree && isfield(c,'onsetGuard') && c.onsetGuard;
trackIMU=newTree || isV3;
velocity=0; ratio=.968;
if isV3,ratio=rawConfig.v3.wheelRatio;end
fallback=strcmp(c.detector,'tree')&&~useML;
truth=zeros(N,6); estimated=zeros(N,3); filter=zeros(N,4); wheel=zeros(N,3);
obs=zeros(N,9); commands=zeros(N,2); sigma=zeros(N,3); active=false(N,4);
power=zeros(N,1); lost=zeros(N,1); gaps=zeros(N,1); mode=cell(N,1);
features=zeros(floor(N/sampleStride),8); label=false(size(features,1),1); alarm=label;
if trackIMU,deficits=zeros(N,1);sensorFeatures=zeros(size(features,1),numel(v3.names()));end
u=[0 0]; v0=0; bias=.006;lastFix=0;residual=nan;alert=false;held=0;count=0;
contact=false;restarts=0;lastState='';lastReason='';r=c.body+c.rock;
events=struct('time',{},'mode',{},'reason',{},'evidence',{},'previous',{});
plans=struct('time',0,'path',p.route,'panel',zeros(0,2),'wh',p.wh,'length',p.length);
if isV5 && isempty(p.route)
    % A rejected deployment has no simulated contact, sensor sample or path.
    out=struct('map',rawMap,'config',rawConfig,'t',[],'truth',zeros(0,6),...
        'plans',plans,'events',events,'search',p.search,'frames',{{}},...
        'summary',struct('outcome','noLaunch','reason','no admissible route',...
        'time',0,'ticks',0,'gap',nan,'charge',c.startWh/c.capacity,'replans',0));
    return
end
for k=1:N
    t=k*c.dt; old=s;
    if isV5 && ~isempty(rawConfig.poll)
        action=rawConfig.poll();
        switch action
            case 'stop'
                p.stopping='abort';p.mode='brake';p.reason='operator stop';u=[0 0];
            case 'blackout',schedule.hidden(k:end)=true;
            case 'slip',schedule.slip(k:end)=.55;
            case 'battery',schedule.charge(k:end)=.14;
            case 'gyro',schedule.bias(k:end)=.24;
            case 'obstacle',schedule.add(k)=true;
        end
    end
    if ~deployed && (schedule.panel(k)>0||schedule.add(k))
        panel=hid.panel;
        if schedule.panel(k)==2,panel=hid.wall;end
        if schedule.add(k) && schedule.panel(k)~=2
            panel=zeros(9,2);
            panel(:,1)=min(35,round(s(1))+5);
            panel(:,2)=max(1,min(23,round(s(2))+(-4:4)'));
        end
        points=[points;panel];deployed=true; %#ok<AGROW>
    end
    s(6)=min(s(6),c.capacity*schedule.charge(k));
    idx=round(s(2))+1+round(s(1))*size(m.z,1);
    slip=hid.traction(idx); extra=schedule.slip(k);
    if schedule.patch && s(1)>=hid.patch(1)&&s(1)<=hid.patch(2),extra=max(extra,hid.severity);end
    slips=min(.95,[slip+extra,slip+extra*ratio]);
    j=1+round(s(2)+sin(s(3)))+size(m.z,1)*round(s(1)+cos(s(3)));
    force=6+8*m.penalty(idx)+9*max(0,m.z(j)-m.z(idx));
    if six
        physical(9)=s(6);
        vcmd=mean(u)*c.radius;wcmd=diff(u)*c.radius/c.track;
        [physical,body]=v5.roverStep(physical,m.z,[vcmd wcmd],c.dt,max(.05,.64-slip-extra));
        s=[physical(1:3) body.omega([2 5]) physical(9)];
        power(k)=body.power;
        v=body.speed;yaw=body.yawRate;lost(k)=mean(abs(body.slip));
    else
        [s,power(k)]=roverStep(s,u,slips,force,c);
    rim=s(4:5)*c.radius; ground=rim.*(1-slips);
    v=.5*(ground(1)+ground(2)); yaw=(ground(2)-ground(1))/c.track;
    lost(k)=sum(abs(rim).*slips)/max(.001,sum(abs(rim)));
    end
    gaps(k)=segmentClearance(old,s,points,r); contact=contact||gaps(k)<=0;
    range=forwardRange(s,points,r,gaps(k)); hit=zeros(0,2);
    if scanning
        % Only register new cells in sensor range. The planner receives the
        % cumulative scan so the buffer around earlier cells remains active.
        visible=sum((targets-s(1:2)).^2,2)<=c.lookout^2;
        if any(visible & ~known)
            known=known|visible;
            panel=targets(known,:); hit=panel;
        end
    elseif deployed && ~seen && min((panel(:,1)-s(1)).^2+(panel(:,2)-s(2)).^2)<=c.lookout^2
        % The classic scenario reports one registered panel.
        hit=panel;
    end
    if ~isempty(hit)
        seen=true;
        plans(end+1)=struct('time',t,'path',zeros(0,2),'panel',hit,'wh',inf,'length',inf); %#ok<AGROW>
    end
    bias=bias+.00003*noise(k,9);
    eligible=mod(k,fixStride)==0 && ~schedule.hidden(k);
    z=observeRover(s,(v-v0)/c.dt,yaw+bias+schedule.bias(k),range,eligible,m.landmarks,noise(k,:),c);
    if isV5
        if ~isempty(hit),knownObs=hit;end
        if mod(k-1,2)==0,scan=v5.scan(s,points,auxNoise(k,1:31));end
        if six
            tilt=[body.roll body.pitch];
        else
            n=reshape(rawMap.normals,[],3);g=-n(idx,1:2)/n(idx,3);
            tilt=atan(g*[-sin(s(3)) cos(s(3));cos(s(3)) sin(s(3))]);
        end
        tilt=tilt+.0015*auxNoise(k,32:33);
        z(9)=max(0,min(c.capacity,s(6)+.0002*auxNoise(k,34)));
    end
    if lag>0
        packets(k,:)=z(5:7);
        if k>lag,z(5:7)=packets(k-lag,:);else,z(5:7)=[0 nan nan];end
    end
    v0=v; obs(k,:)=z; commands(k,:)=u;
    if trackIMU,[velocity,deficits(k)]=v3.advanceIMU(velocity,z,c.dt);end
    fixTime=t;
    if isV4
        % The simulated bus supplies the acquisition timestamp with each
        % arriving packet. Only delivered measurements enter the estimator.
        if z(5)>0,stamp(k)=k-lag;end
        [x,P,w,ok,drift,corr,history]=v4.estimate(x,P,w,z,m.landmarks,c,history,k,stamp(k));
        fixTime=stamp(k)*c.dt;accepted(k)=ok;
        margin(k)=v4.margin(P,c);
    else
        [x,P,w,ok,drift,corr]=estimateStep(x,P,w,z,m.landmarks,c);
    end
    if strcmp(c.method,'A'),ok=z(5)>0;drift=abs(z(3)-(z(2)-z(1))/c.track)>.18;end
    if ok,residual=corr/max(fixTime-lastFix,c.dt);lastFix=fixTime;end
    age=t-lastFix;
    if age>1.25,residual=nan;end
    if mod(k,sampleStride)==0
        count=count+1; win=max(1,k-width+1):k;
        f=slipFeatures(obs(win,:),commands(win,:),age,residual,c);
        if trackIMU
            sensorFeatures(count,:)=v3.features(obs(win,:),deficits(win),residual,c.track);
        end
        if newTree
            raw=treePredict(c.model,sensorFeatures(count,:));
            if guarded && k>width
                raw=raw || v3.onset(obs(k-width:k,:),c.dt);
            end
        elseif useML
            raw=treePredict(c.model,f);
        else
            raw=ruleDetector(f,alert,c);
        end
        if raw,held=t+c.alertHold;end
        alert=t<=held; features(count,:)=f; alarm(count)=alert;
        label(count)=mean(lost(win))>=c.labelThreshold && f(1)>.15;
    end
    if strcmp(c.method,'A'),pose=w;else,pose=x(1:3)';end
    % Controller receives observations only. Protective overrides run every tick.
    if k>=brakeTick && isempty(p.stopping)
        % Retain the timeout outcome. Never report a deadline stop as an arrival.
        u=[0 0];p.mode='brake';p.reason='deadline stop';
    elseif mod(k-1,ctrlStride)==0 || ~isempty(hit)||ok||brakeRequired(z,c)||drift||~isempty(p.stopping)
        wasLatched=~isempty(p.stopping);
        if isV4
            [p,u,changed]=v4.control(p,pose,z,age,ok,drift,alert,hit,t,c,margin(k));
            if ~isempty(hit) && ~p.pending
                plans(end).path=p.route;plans(end).wh=p.wh;plans(end).length=p.length;
            end
        else
            [p,u,changed]=controlTick(p,pose,z,age,ok,drift,alert,hit,t,c);
        end
        if ~isV4 && isfield(c,'turnLimit')
            % Preserve the requested forward speed and protective stops.
            half=.5*c.track*c.turnLimit/c.radius;
            u=mean(u)+[-1 1]*max(-half,min(half,(u(2)-u(1))/2));
        end
        if wasLatched && any(u~=0),restarts=restarts+1;end
        if changed
            plans(end+1)=struct('time',t,'path',p.route,'panel',panel,'wh',p.wh,'length',p.length); %#ok<AGROW>
        end
    end
    if isV5
        if isempty(p.stopping) && ~strcmp(p.mode,'arrive')
            [u,why]=v5.guidance(u,pose,m,c,tilt,scan);
            if ~isempty(why),p.stopping='abort';p.mode='brake';p.reason=why;end
        end
        frames{k}=v5.frame(t,s,pose,z,P,scan,tilt,alert,p.mode,p.reason,p.route,body,knownObs);
        frames{k}.detector=c.detector;
        if fallback,frames{k}.detector='rule';end
        if ~isempty(rawConfig.onFrame) && (mod(k-1,4)==0 || contact || ...
                ismember(p.mode,{'arrive','abort'}) || k==N)
            rawConfig.onFrame(frames{k});
        end
    end
    if ~strcmp(p.mode,lastState)||~strcmp(p.reason,lastReason)
        events(end+1)=struct('time',t,'mode',p.mode,'reason',p.reason,...
            'evidence',[z(8) age z(9) alert z(3)],'previous',lastState); %#ok<AGROW>
        lastState=p.mode;lastReason=p.reason;
    end
    truth(k,:)=s; estimated(k,:)=pose; filter(k,:)=x'; wheel(k,:)=w;
    sigma(k,:)=[P(1) P(2) P(6)]; mode{k}=p.mode; active(k,:)=[alert age>1.5 drift seen];
    if contact || strcmp(p.mode,'arrive')||strcmp(p.mode,'abort'),break;end
end
c=rawConfig; m=rawMap;
ix=1:k; ids=1:count; xy=truth(ix,1:2); dist=norm(s(1:2)-m.goal);
outcome=scoreStop(p.mode,dist,t,s(6)/c.capacity,max(abs(s(4:5)))<.01,contact,c);
summary=struct('key',c.key,'outcome',outcome,'reason',p.reason,'time',t,'charge',s(6)/c.capacity,...
    'distance',dist,'gap',min(gaps(ix)),'residual',max(abs(s(4:5))),'restarts',restarts,...
    'replans',p.retries,'wheelMSE',mean(sum((wheel(ix,1:2)-xy).^2,2)),...
    'filterMSE',mean(sum((filter(ix,1:2)-xy).^2,2)),...
    'fallback',fallback,'slipped',any(label(ids)),'dropout',any(schedule.hidden(ix)),...
    'obstacle',seen,'alerts',sum(diff([0;double(alarm(ids))])>0),'ticks',k);
if isV5
    out.frames=frames(ix);
    if six && (any(cellfun(@(a)a.body.margin<=0,out.frames)) || ~body.parked)
        summary.outcome='unsafe';summary.reason='unstable or not parked';
    end
end
out.summary=summary; out.config=c;out.map=m;out.events=events;out.plans=plans;
out.t=ix'*c.dt;out.truth=truth(ix,:);out.estimate=estimated(ix,:);out.ekf=filter(ix,:);out.wheel=wheel(ix,:);
out.obs=obs(ix,:); out.commands=commands(ix,:);out.cov=sigma(ix,:);out.flags=active(ix,:);
out.mode=mode(ix);out.power=power(ix);out.clearance=gaps(ix);
out.X=features(ids,:);out.label=label(ids);out.alarm=alarm(ids);
if trackIMU,out.sensorFeatures=sensorFeatures(ids,:);end
if isV4
    out.search=p.search;out.margin=margin(ix);
    out.fixStamp=stamp(ix);out.fixAccepted=accepted(ix);
end
end
