function [X,Y,groups]=training(seeds)
% Policy B never slows on a slip alert. Energy checks can still use it.
% For each speed and seed use both slip and clean motion.
Xblocks=cell(numel(seeds)*12,1); Yblocks=Xblocks;G=Xblocks;i=0;
for seed=seeds(:)'
    r=RandStream('mt19937ar','Seed',seed+70000);
    speeds=[.48+.11*rand(r),.6+.16*rand(r),.78+.23*rand(r)];
    for speed=speeds
        for scenario=["nominal","obstacle","slip","pulse"]
            i=i+1;
            c=selene3Config(seed,'nominal','rule');
            c.method='B';c.speed=speed;c.deadline=140;
            c.noiseSeed=100*seed+round(50*speed);
            c.v3.wheelRatio=.94+.12*rand(r);
            if scenario=="pulse"
                t1=4+5*rand(r);t2=t1+1.2+7*rand(r);amplitude=.10+.46*rand(r);
                c.events=struct('kind',{'slip','slip'},'time',{t1,t2},'value',{amplitude,0});
            else
                c.condition=char(scenario);
            end
            q=runMission(c);
            Xblocks{i}=q.sensorFeatures;Yblocks{i}=q.label;
            G{i}=repmat(seed,numel(q.label),1);
        end
    end
end
X=vertcat(Xblocks{:});Y=vertcat(Yblocks{:});groups=vertcat(G{:});
assert(size(X,2)==numel(v3.names())&&all(isfinite(X),'all')&&any(Y)&&any(~Y));
end
