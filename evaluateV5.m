function T=evaluateV5(group)
%EVALUATEV5 MATLAB controller evaluation. Keep the independent portable panel separate.
if nargin<1,group='practice';end
root=setupSelene();dest=fullfile(root,'results','v5');
if ~isfolder(dest),mkdir(dest);end
configs={};
switch char(group)
    case {'lunar','contact'}
        plant='light';if strcmp(group,'contact'),plant='six';end
        for site=["Site01" "Site04" "Site20" "Site23"]
            for j=1:25
                configs{end+1}=selene5Config(site,j,'nominal','rule',plant); %#ok<AGROW>
            end
        end
    case {'paired','practice'}
        seeds=9301:9325;
        if strcmp(group,'practice'),seeds=6111;end
        for seed=seeds
            for cond=["nominal" "combined"]
                for policy=["rule" "tree"]
                    a=selene4Config(seed,cond,policy);a.v3.fixDelay=.1;
                    b=selene5Config('synthetic',seed,cond,policy);
                    configs(end+1:end+2)={a,b}; %#ok<AGROW>
                end
            end
        end
    case 'faults'
        for cond=["wall" "battery" "drift" "blackout" "loss" "slip" "obstacle" "combined"]
            for plant=["light" "six"]
                configs{end+1}=selene5Config('Site01',13,cond,'rule',plant); %#ok<AGROW>
            end
        end
    otherwise,error('SELENE:group','Unknown group');
end
rows=cell(numel(configs),1);
for j=1:numel(configs)
    c=configs{j};tic5=tic;v=4;site="synthetic";tile=c.seed;plant="light";
    if isfield(c,'v5'),v=5;site=string(c.site);tile=c.tile;plant=string(c.plant);end
    q=runMission(c);wall=toc(tic5);b=q.summary;
    rmse=nan;peak=nan;distance=0;pitch=nan;roll=nan;rest=nan;stability=nan;
    if b.ticks>0
        err=vecnorm(q.estimate(:,1:2)-q.truth(:,1:2),2,2);
        rmse=sqrt(mean(err.^2));peak=max(err);
        distance=sum(vecnorm(diff([q.map.start;q.truth(:,1:2)]),2,2));
        rest=b.residual;
        if v==5
            pitch=max(abs(cellfun(@(f)rad2deg(f.tilt(2)),q.frames)));
            roll=max(abs(cellfun(@(f)rad2deg(f.tilt(1)),q.frames)));
            if plant=="six",stability=min(cellfun(@(f)f.body.margin,q.frames));end
        end
    end
    rows{j}=struct('version',v,'site',site,'tile',tile,'plant',plant,...
        'scenario',string(c.condition),'detector',string(c.detector),'outcome',string(b.outcome),...
        'reason',string(b.reason),'seconds',b.time,'Wh',c.startWh-b.charge*c.capacity,...
        'gapM',b.gap,'replans',b.replans,'distanceM',distance,'rmseM',rmse,...
        'maxErrorM',peak,'maxPitchIMU',pitch,'maxRollIMU',roll,'minSupportM',stability,...
        'endWheelRadSec',rest,'wallSeconds',wall,'rtf',b.time/wall);
    if mod(j,10)==0 || j==numel(configs)
        T=struct2table(vertcat(rows{1:j}));
        writetable(T,fullfile(dest,"matlab-"+string(group)+".csv"));
        fprintf('%s %d/%d\n',group,j,numel(configs));
    end
end
end
