function checkLearning(id)
% Always exercise the shipped v2 tree. Audit full recordings when present.
fixtures=fullfile(fileparts(mfilename('fullpath')),'fixtures','v2');
base=campaignFolder('training');
a=load(fullfile(fixtures,'slipTree.mat'),'model');model=a.model;
c=seleneConfig();
switch id
case 81
    f=load(fullfile(fixtures,'validation.mat'),'splits');
    checkSplits(f.splits,model);
    file=fullfile(base,'windows.mat');
    if isfile(file)
        archive=load(file,'data');
        checkSplits(archive.data,model);
        for name=["development","validation"]
            group=archive.data.(name);
            assert(isequal(group.n,f.splits.(name).n));
            assert(size(group.X,1)==sum(group.n) && numel(group.y)==sum(group.n));
        end
    end
case 82
    c=seleneConfig(901,'nominal');
    q=runMission(c);c.events=struct('time',12,'kind','slip','value',.85);r=runMission(c);
    assert(q.X(48,1)>.5,'Causality fixture must be moving during injection');
    assert(isequaln(q.X(1:47,:),r.X(1:47,:)) && ~isequaln(q.X(48:53,:),r.X(48:53,:)));
case 83
    assert(isequal(model.names,{'wheel','command','acceleration','yawMismatch','fixAge','correction','missingFix','speedLoss'}));
    assert(nargin('slipFeatures')==5&&modelAvailable(model));
    % Change only the offline target. The controller must see the same data.
    q=runMission(c);c.labelThreshold=1;r=runMission(c);
    assert(any(q.label) && ~any(r.label));
    assert(isequal(q.X,r.X) && isequal(q.alarm,r.alarm) && isequal(q.commands,r.commands));
case 84
    a=slipFeatures(zeros(10,9),zeros(10,2),2,nan,c);
    b=slipFeatures(zeros(10,9),zeros(10,2),2,0,c);
    assert(all(isfinite(a))&&a(7)&&~b(7)&&a(6)==0);
case 85
    f=load(fullfile(fixtures,'validation.mat'),'sample','boundary');
    assert(isequal(size(f.sample.X),[64 8]) && isequal(size(f.boundary.X),[9 8]));
    assert(isequal(treePredict(model,f.sample.X),f.sample.y),'Native prediction mismatch');
    assert(isequal(treePredict(model,f.boundary.X),f.boundary.y),'Split threshold mismatch');
    if isfile(fullfile(base,'slipTree.mat'))
        saved=load(fullfile(base,'slipTree.mat'),'model');
        assert(isequaln(saved.model,model),'Archived model differs from the v2 fixture');
    end
    if isfile(fullfile(base,'parity.mat'))
        saved=load(fullfile(base,'parity.mat'),'parity');
        p=saved.parity;
        assert(size(p.X,1)==model.validationWindows && isequal(treePredict(model,p.X),p.y));
        assert(isequal(p.X(f.sample.rows,:),f.sample.X) && isequal(p.y(f.sample.rows),f.sample.y));
    end
case 86
    q=runMission(c); c.detector='tree';
    wrong=model;wrong.version=2;
    cyclic=model;cyclic.children(1)=1;
    for m={[],struct('version',0),wrong,cyclic}
        c.model=m{1};
        assert(~modelAvailable(c.model));
        r=runMission(c);
        assert(r.summary.fallback && isequal(r.commands,q.commands) && isequal(r.alarm,q.alarm));
    end
case 87
    q=runMission(c);c.model=model;c.detector='tree';r=runMission(c);
    assert(~r.summary.fallback&&islogical(q.alarm)&&islogical(r.alarm)&&isequal(fieldnames(q),fieldnames(r)));
    assert(size(q.X,2)==size(r.X,2)&&any(q.alarm)&&any(r.alarm));
    expected=movmax(treePredict(model,r.X),[floor(c.alertHold/.25) 0]);
    assert(isequal(r.alarm,logical(expected)),'Tree alarms must respect the configured hold duration');
case 88
    M=runList('extension');
    assert(height(M)==400&&sum(M.policy=="rule")==200&&sum(M.policy=="tree")==200);
    fields={'pair','map','seed','condition','rep','noise'};
    rule=M(M.policy=="rule",fields);tree=M(M.policy=="tree",fields);
    assert(isequal(rule,tree)&&numel(unique(rule.pair))==200);
    assert(height(unique(rule(:,{'map','condition','rep'})))==200);
    assert(isequal(unique(rule.map),(41:48)') && isequal(unique(rule.rep),(1:5)'));
    assert(isequal(unique(rule.condition),["combined";"loss";"nominal";"obstacle";"slip"]));
    if isfile(fullfile(campaignFolder('extension'),'summary.csv'))
        saved=load(fullfile(campaignFolder('extension'),'manifest.mat'),'model');
        assert(isequaln(saved.model,model),'Unexpected model in paired evaluation');
        pairs=pairResults(auditSplit("extension"));assert(height(pairs)==200);
    end
otherwise,error('Unknown learning check');
end
end

function checkSplits(d,model)
for name=["development","validation"]
    M=runList(name);M=M(M.policy=="C",:);group=d.(name);
    assert(isequal(group.key,M.key)&&isequal(group.seed,M.seed),'Training assignment changed');
    assert(isequal(size(group.n),size(group.seed))&&all(group.n>0));
end
assert(isequal(unique(d.development.seed),1100+37*(1:24)'));
assert(isequal(unique(d.validation.seed),1100+37*(25:32)'));
assert(sum(d.development.n)==model.trainWindows && sum(d.validation.n)==model.validationWindows);
M=runList("extension");F=runList("final");
assert(isempty(intersect([d.development.seed;d.validation.seed],[M.seed;F.seed])));
end
