function T=evaluateV4(group,versions,destination)
%EVALUATEV4 Paired drives with fixed budgets and no hidden map information.
root=setupSelene();
if nargin<1,group='fresh';end
if nargin<2,versions=[3 4];end
if nargin<3,destination=fullfile(root,'results','v4');end
if ~isfolder(destination),mkdir(destination);end
switch char(group)
    case 'fresh',seeds=7401:7500;
    case 'regression',seeds=[6101:6112 6201:6212];
    case 'practice',seeds=6401:6412;
    case 'repeat',seeds=7601:7700;
    otherwise,error('SELENE:split','Unknown evaluation split.');
end
assert(isrow(versions)&&all(ismember(versions,[3 4]))&&numel(unique(versions))==numel(versions));
T=table();
for version=versions
    results=cell(numel(seeds)*6,1);i=0;timer=tic;
    for seed=seeds
        for scenario=["obstacle" "combined" "delayed"]
            for detector=["rule" "tree"]
                c=v4.trial(version,seed,scenario,detector);
                q=runMission(c);b=q.summary;
                repairs=0;expanded=nan;buffer=c.margin;
                if version==4
                    repairs=sum([q.search.reused]);expanded=sum([q.search.expanded]);
                    buffer=q.margin;
                end
                i=i+1;
                results{i}=struct('seed',seed,'scenario',scenario,'detector',detector,'version',version,...
                    'outcome',string(b.outcome),'reason',string(b.reason),'seconds',b.time,...
                    'usedWh',c.startWh-b.charge*c.capacity,'minGap',b.gap,'marginBreach',b.gap<c.margin,...
                    'restarts',b.restarts,'wheelResidual',b.residual,'fallback',b.fallback,...
                    'goalError',b.distance,'rmse',sqrt(b.filterMSE),'replans',b.replans,...
                    'repairs',repairs,'expanded',expanded,'travelM',sum(hypot(diff([q.map.start(1);q.truth(:,1)]),...
                    diff([q.map.start(2);q.truth(:,2)]))),'yawRad',sum(abs(diff(unwrap([0;q.truth(:,3)])))),...
                    'alerts',b.alerts,'minHeadroom',min(q.clearance-buffer),...
                    'belowBufferS',sum(q.clearance<buffer)*c.dt);
            end
        end
        if mod(i,60)==0,fprintf('v%d %d/%d drives in %.1f s\n',version,i,numel(results),toc(timer));end
    end
    R=struct2table(vertcat(results{:}));
    assert(height(unique(R(:,{'seed','scenario','detector'})))==6*numel(seeds));
    writetable(R,fullfile(destination,sprintf('%s-v%d.csv',group,version)));
    T=[T;R]; %#ok<AGROW>
end
end
