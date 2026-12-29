function checkEvidence()
%CHECKEVIDENCE Audit both released ML comparisons without rerunning them.
root=fileparts(fileparts(mfilename('fullpath')));
folder=fullfile(root,'documentation','evidence');
for part=["v3" "confirmation"]
    path=fullfile(folder,part);
    R=readtable(fullfile(path,'trials.csv'),'TextType','string');
    policies=["legacy","rule","tree"];seeds=5001:5012;
    if part=="confirmation",policies=["legacy","rule","tree","guarded"];seeds=5201:5212;end
    assert(isequal(unique(R.seed),seeds')&&isequal(unique(R.policy),sort(policies)'));
    assert(isequal(unique(R.speed),[.52 .64 .70 .71 .72 .86 .95 1.02]'));
    assert(isequal(unique(R.condition),["combined";"loss";"nominal";"obstacle";"slip"]));
    key=R(:,{'seed','condition','speed','policy'});
    assert(height(R)==480*numel(policies)&&height(unique(key))==height(R));
    assert(~any(R.fallback|R.restarts|R.minGap<=0) && all(R.time<=145));
    assert(all(R.missed>=0 & R.missed<=R.episodes & R.overlap<=R.positiveWindows));
    ids=findgroups(R.seed);
    assert(all(splitapply(@(x)max(x)-min(x),R.wheelRatio,ids)==0));
    groups={{'policy'},{'policy','speed'},{'policy','condition'}};
    names=["totals","speeds","conditions"];
    for k=1:numel(groups)
        expected=readtable(fullfile(path,names(k)+".csv"),'TextType','string');
        actual=v3.summarize(R,groups{k});
        assert(isequal(expected.Properties.VariableNames,actual.Properties.VariableNames));
        for field=string(actual.Properties.VariableNames)
            a=actual.(field);b=expected.(field);
            if isnumeric(a)
                assert(all(abs(a-b)<1e-9 | (isnan(a)&isnan(b))));
            else
                assert(isequal(a,b));
            end
        end
    end
end
guard=R.policy=="guarded";rule=R.policy=="rule";
assert(sum(R.episodes(guard))==273 && ~any(R.missed(guard)));
assert(all(R.outcome(guard)=="success")&&sum(R.falseStarts(guard))<sum(R.falseStarts(rule)));
V=readtable(fullfile(folder,'varied.csv'),'TextType','string');
assert(height(V)==144&&height(unique(V(:,{'seed','condition','detector'})))==144);
assert(all(V.minGap>0 & V.restarts==0 & V.wheelResidual<.01));
assert(nnz(V.outcome=="success")==139&&nnz(V.outcome=="timeout")==5);
end
