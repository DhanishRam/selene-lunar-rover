function runV3Tests(includeUI)
%RUNV3TESTS Exercise the shipped model and live extensions from a clean checkout.
if nargin==0,includeUI=true;end
root=setupSelene();
f=load(fullfile(root,'models','selene-v3.mat'));
assert(v3.valid(f.model)&&isequal(treePredict(f.model,f.parity.X),f.parity.y));
assert(isempty(intersect(f.meta.training,f.meta.validation)));
assert(isequal(f.meta.training,4001:4024) && isequal(f.meta.validation,4101:4108));
assert(isequal(f.meta.featureNames,v3.names()));
checkV3Slip(f.model);
testDetector(f.model);
testSensors();
testScans();
checkTerrain3();
checkReplanning();
checkEvidence();
if includeUI,checkConsole3();end
fprintf('V3 detector, sensor, terrain and planner checks passed. Dashboard included: %d.\n',includeUI);
end

function testDetector(m)
% An alarm outside the matching interval is a miss even when the rover arrives.
v=v3.evaluate([5009 5010],.64,"combined",["tree","guarded"],m);
assert(all(v.outcome=="success") && all(v.episodes==2) && ~any(v.fallback));
assert(all(v.missed(v.policy=="tree")==1)&&all(v.missed(v.policy=="guarded")==0));
q=runMission(selene3Config(901,'slip','rule'));
c=selene3Config(901,'slip','tree');assert(c.onsetGuard);
a=runMission(c);assert(any(a.alarm)&&any(a.label)&&~a.summary.fallback);
c.labelThreshold=1;b=runMission(c);
assert(~any(b.label)&&isequal(a.sensorFeatures,b.sensorFeatures)&&...
    isequal(a.commands,b.commands)&&isequal(a.alarm,b.alarm));
c.labelThreshold=.2;
c.events=struct('time',12,'kind','slip','value',.8);d=runMission(c);
assert(isequal(a.sensorFeatures(1:47,:),d.sensorFeatures(1:47,:)));
assert(isequal(a.commands(1:240,:),d.commands(1:240,:))&&~isequal(a.sensorFeatures,d.sensorFeatures));
c.events=c.events([]);
bad=m;bad.children(1)=1;missing=m;missing.cut(1)=nan;
for x={[],bad,missing,struct('version',3)}
    c.model=x{1};r=runMission(c);
    assert(r.summary.fallback&&isequal(q.commands,r.commands)&&isequal(q.alarm,r.alarm));
end
% The guard needs an abrupt *disagreement*. Ordinary braking is insufficient.
z=zeros(11,4);z(:,1:2)=.6;z(4:end,1:2)=.4;z(4,4)=-4;
assert(~v3.onset(z,.05));z(4:end,1:2)=.6;assert(v3.onset(z,.05));
end

function testSensors()
c=selene3Config(6111,'nominal','tree','varied');
a=runMission(c);c.v3.fixDelay=.10;b=runMission(c);
assert(a.obs(20,5)>0 && all(b.obs(1:21,5)==0));
assert(isequal(a.obs(20,5:7),b.obs(22,5:7)));
c.v3.blackout=[5 12;24 29];q=runMission(c);
assert(all(q.obs(q.t>=5.1&q.t<12.1,5)==0)&&any(strcmp(q.mode,'relocalise')));
assert(strcmp(q.summary.outcome,'success')&&q.summary.restarts==0);
c.v3.blackout=[5 165];q=runMission(c);stopped(q,'fix timeout');
c.v3.blackout=[];c.v3.gyroDrift=.025;q=runMission(c);stopped(q,'gyro disagreement');
c.v3.gyroDrift=0;c.v3.fixDelay=.012;
try
    runMission(c);error('SELENE:test','Expected a nonintegral delay to be rejected.');
catch err
    assert(strcmp(err.identifier,'SELENE:delay'));
end
end

function stopped(q,reason)
b=q.summary;
assert(strcmp(b.outcome,'abort')&&strcmp(b.reason,reason)&&b.restarts==0);
assert(b.residual<.01&&b.gap>0&&all(q.commands(end,:)==0));
end

function testScans()
c=selene3Config(6111,'obstacle','tree','varied');
[m,h]=variableTerrain(c);[settings,map]=onboardInputs(c,m);
assert(~isfield(settings,'v3') && ~isfield(map,'panels'));
q=runMission(c);assert(isequaln(q,runMission(c)));
assert(isempty(q.plans(1).panel)&&strcmp(q.summary.outcome,'success'));
assert(q.summary.replans>=2&&q.summary.gap>0&&q.summary.restarts==0);
targets=vertcat(h.panels{:});known=zeros(0,2);
for p=q.plans(2:end)
    k=round(p.time/c.dt);
    new=setdiff(p.panel,known,'rows');
    assert(all(ismember(known,p.panel,'rows'))&&all(ismember(new,targets,'rows')));
    assert(all(sum((new-q.truth(k,1:2)).^2,2)<=c.lookout^2+1e-10));
    known=p.panel;
end
assert(size(q.plans(2).panel,1)<size(h.panel,1)&&numel(unique(known(:,1)))==2);
c.condition='combined';q=runMission(c);
assert(strcmp(q.summary.outcome,'timeout')&&strcmp(q.summary.reason,'deadline stop'));
assert(q.summary.residual<.01 && all(q.commands(end-9:end,:)==0,'all')&&q.summary.restarts==0);
c.condition='nominal';c.events=struct('time',1,'kind','obstacle','value',1);
q=runMission(c);assert(size(q.plans(end).panel,1)==9);
end
