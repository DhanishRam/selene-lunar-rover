function T=measureEnergy4()
%MEASUREENERGY4 Compare launch estimates with each nominal drive's battery use.
% Reprice each drive's initial route under both models to isolate pricing.
seeds=[6101:6112 6201:6212 6551:6574];
rows=cell(2*numel(seeds),15); i=0;
for seed=seeds
    split="diagnostic";
    if seed>=6551, split="additional"; end
    for version=3:4
        if version==3
            c=selene3Config(seed,'nominal','rule','varied');
        else
            c=selene4Config(seed,'nominal','rule','varied');
        end
        q=runMission(c);
        plan=q.plans(1);
        assert(~q.summary.obstacle && ~q.summary.dropout && q.summary.replans==0);
        assert(~isempty(plan.path) && isfinite(plan.wh) && plan.time==0);
        used=c.startWh-q.truth(end,6);
        assert(abs(used-sum(q.power)*c.dt/3600)<1e-10);
        if version==3
            path3=plan.path;
            same=false;
        else
            same=isequal(path3,plan.path);
            rows{i,13}=same;
        end
        wh=reprice(plan.path,q.map,c);
        assert(abs(wh(version-2)-plan.wh)<1e-10,'Pricing differs from the launch plan');
        i=i+1;
        rows(i,:)={seed,version,q.summary.outcome,q.summary.time,plan.length, ...
            size(plan.path,1)-2,plan.wh,used,plan.wh-used,abs(plan.wh-used), ...
            wh(1),wh(2),same,wh(3),split};
    end
end
T=cell2table(rows,'VariableNames',{'seed','version','outcome','seconds','lengthM', ...
    'corners','predictedWh','usedWh','signedErrorWh','absErrorWh', ...
    'v3OnPathWh','v4OnPathWh','sameInitialPath','v4SeparateOnPathWh','split'});
assert(height(T)==96 && height(unique(T(:,{'version','seed'})))==96);
end

function wh=reprice(path,m,c)
% Both versions launch at heading zero and a nominal slip fraction of 0.035.
loss=.035;
legs=diff(path,1,1);
heading=[0;atan2(legs(:,2),legs(:,1))];
angles=abs(mod(diff(heading)+pi,2*pi)-pi);
angle=sum(angles);
assert(all(angles==0 | angles>=.6),'Expected cardinal headings at launch');
distance=sum(abs(legs),'all');
base=distance*(6+c.idleW/(c.speed*(1-loss)))+c.turnW*angle;
for j=1:size(legs,1)
    xy=path(j,:)+(0:norm(legs(j,:)))'*sign(legs(j,:));
    id=sub2ind(size(m.z),xy(:,2)+1,xy(:,1)+1);
    base=base+sum(8*m.penalty(id(2:end))+9*max(0,diff(m.z(id))));
end
slipWork=2*c.slipW*distance*loss;
legsCount=size(legs,1);
stopSeconds=.5*c.speed/c.radius*(1/c.wheelAccel+1/c.brakeAccel);
v3=(base+slipWork+c.idleW*angle/1.25)/3600+.004*(legsCount-1);
separate=(base+slipWork/(1-loss)+c.idleW*(angle/c.turnLimit+legsCount*stopSeconds))/3600;
overlap=.40*nnz(angles)/c.turnLimit;
wh=[v3 separate-c.idleW*overlap/3600 separate];
end
