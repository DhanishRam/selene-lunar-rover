function R=evaluate(seeds,speeds,conditions,policies,model,changeTraction)
% Each detector closes its own loop. No stored teacher commands are replayed.
if nargin<6,changeTraction=true;end
if any(ismember(policies,["tree","guarded"]))
    assert(v3.valid(model),'SELENE:schema','Scoring requires a v3 model.');
end
if any(policies=="legacy")
    root=fileparts(fileparts(mfilename('fullpath')));
    old=load(fullfile(root,'tests','fixtures','v2','slipTree.mat'),'model');
    assert(modelAvailable(old.model),'SELENE:schema','Legacy fixture invalid.');
end
assert(isrow(seeds)&&isrow(speeds)&&isrow(conditions)&&isrow(policies));
count=numel(seeds)*numel(speeds)*numel(conditions)*numel(policies);
rows=cell(count,19);i=0;
for seed=seeds
    s=RandStream('mt19937ar','Seed',200000+seed);
    ratio=1+.12*(rand(s)-.5); % Constant across detectors and cruise speeds
    for speed=speeds
        for scenario=conditions
            base=selene3Config(seed,scenario,'rule');
            base.speed=speed;
            if changeTraction
                base.v3.wheelRatio=ratio;
                % Allow low cruise speeds to reach the same physical goal.
                base.deadline=145;base.capacity=.65;base.startWh=base.capacity;
            end
            for policy=policies
                c=base;
                switch policy
                    case "legacy",c.detector='tree';c.model=old.model;
                    case "tree",c.detector='tree';c.model=model;
                    case "guarded",c.detector='tree';c.model=model;c.onsetGuard=true;
                    case "rule"
                    otherwise,error('SELENE:policy','Unknown detector');
                end
                q=runMission(c);b=q.summary;
                assert(~b.fallback,'SELENE:fallback','Refusing to score a missing tree.');
                s1=episodeMetrics(q.label,q.alarm,numel(q.label),.25);
                i=i+1;
                rows(i,:)={seed,speed,scenario,policy,c.v3.wheelRatio,b.outcome,b.time,b.charge,...
                    b.gap,b.restarts,s1.episodes,s1.missed,s1.falseStarts,s1.minutes,...
                    s1.delaySeconds,sum(q.label),sum(q.label&q.alarm),b.alerts,b.fallback};
            end
        end
    end
end
R=cell2table(rows,'VariableNames',{'seed','speed','condition','policy','wheelRatio','outcome',...
    'time','charge','minGap','restarts','episodes','missed','falseStarts','minutes',...
    'meanDelay','positiveWindows','overlap','alerts','fallback'});
assert(height(unique(R(:,{'seed','speed','condition','policy'})))==count);
end
