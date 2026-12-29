function model=trainSlip5()
%TRAINSLIP5 Rebuild the optional display using fresh synthetic light-plant runs.
% No input data, persisted mission logs or lunar sites enter this procedure.
root=setupSelene();
out=fullfile(root,'results','v5');
if ~isfolder(out),mkdir(out);end
train=collect(12001:12012,"fit");
model=fitBins(train);
disp(model)
% Freeze the lookup before running any independent checks.
writetable(model,fullfile(root,'models','v5','slip-calibration.csv'));
clear v5.slipProbability
check=collect(12101:12106,"check");
writetable([train;check],fullfile(out,'slip-windows.csv'));
scores=scoreBins(train,check,model);
writetable(scores,fullfile(out,'slip-check.csv'));
disp(scores)
end

function z=collect(seeds,split)
% Two conditions on each map share the same noise. A no-launch contributes
% two zero-count rows to keep every requested assignment in the record.
rows=cell(8*numel(seeds),1); i=0;
for seed=seeds
    for d=["rule" "tree"]
        for condition=["nominal" "slip"]
            c=selene5Config('synthetic',seed,condition,d,'light');
            q=runMission(c);
            a=false(0,1); y=a;
            if q.summary.ticks>0
                assert(~q.summary.fallback,'SELENE:detector','Missing frozen detector');
                a=q.alarm(:); y=q.label(:);
                ix=round(.25/c.dt)*(1:numel(a));
                assert(isequal(a,reshape(cellfun(@(f)f.slip,q.frames(ix)),[],1)));
            end
            for flag=[0 1]
                i=i+1;
                rows{i}=struct('split',split,'seed',seed,'detector',d,...
                    'condition',condition,'outcome',string(q.summary.outcome),...
                    'alert',flag,'windows',nnz(a==flag),'positive',nnz(y & a==flag));
            end
        end
    end
    fprintf('Slip display %s seed %d\n',split,seed);
end
z=struct2table(vertcat(rows{:}));
end

function m=fitBins(t)
assert(all(t.split=="fit") && isequal(unique(t.seed)',12001:12012));
rows=cell(4,1);i=0;
for d=["rule" "tree"]
    for flag=[0 1]
        a=t(t.detector==d & t.alert==flag,:);
        n=sum(a.windows); k=sum(a.positive);
        maps=numel(unique(a.seed(a.windows>0)));
        assert(n>=50 && maps>=4,'SELENE:support','Insufficient training support');
        i=i+1;
        rows{i}=struct('detector',d,'alert',flag,'windows',n,'positive',k,'maps',maps);
    end
end
m=struct2table(vertcat(rows{:}));
end

function s=scoreBins(train,t,m)
assert(isempty(intersect(train.seed,t.seed)) && all(t.split=="check"));
rows=cell(2,1);i=0;
for d=["rule" "tree"]
    b=m(m.detector==d,:);
    base=(sum(b.positive)+.5)/(sum(b.windows)+1);
    a=t(t.detector==d,:);
    rates=(b.positive+.5)./(b.windows+1);
    p=rates(a.alert+1);
    mse=@(v)sum(a.positive.*(1-v).^2+(a.windows-a.positive).*v.^2)/sum(a.windows);
    i=i+1;
    rows{i}=struct('detector',d,'windows',sum(a.windows),'positive',sum(a.positive),...
        'brierDisplay',mse(p),'brierBase',mse(base),'brierBinary',mse(a.alert));
end
s=struct2table(vertcat(rows{:}));
end
