function T=evaluateTerrainV3(destination)
%EVALUATETERRAINV3 Live, partially observed traverses and delayed landmarks.
root=setupSelene();
if nargin==0,destination=fullfile(root,'results','v3','varied');end
if ~isfolder(destination),mkdir(destination);end
rows=cell(24*3*2,15);i=0;
for seed=[6101:6112 6201:6212]
    group="practice";if seed>6200,group="additional";end
    for scenario=["obstacle","combined","delayed"]
        for method=["rule","tree"]
            c=selene3Config(seed,'obstacle',method,'varied');
            if scenario=="combined",c.condition='combined';end
            if scenario=="delayed"
                c.v3.fixDelay=.10;c.v3.blackout=[5 12;24 29];
            end
            q=runMission(c);b=q.summary;
            assert(~b.fallback);
            if strcmp(b.outcome,'timeout')
                assert(b.residual<.01 && all(q.commands(end,:)==0));
            end
            sensed=numel(unique(q.plans(end).panel(:,1)));
            [~,h]=variableTerrain(c);targets=vertcat(h.panels{:});
            previous=zeros(0,2);
            for p=q.plans(2:end)
                % Every reported cell was actually within range at its first observation.
                new=setdiff(p.panel,previous,'rows');
                assert(all(ismember(previous,p.panel,'rows'))&&all(ismember(new,targets,'rows')));
                k=round(p.time/c.dt);
                assert(all(sum((new-q.truth(k,1:2)).^2,2)<=c.lookout^2+1e-10));
                previous=p.panel;
            end
            i=i+1;
            rows(i,:)={seed,group,scenario,method,b.outcome,b.reason,b.time,b.charge,...
                b.gap,b.restarts,b.replans,sensed,b.distance,b.residual,b.alerts};
        end
    end
end
T=cell2table(rows,'VariableNames',{'seed','group','condition','detector','outcome','reason',...
    'seconds','charge','minGap','restarts','replans','panels','goalDistance','wheelResidual','alerts'});
writetable(T,fullfile(destination,'varied.csv'));
disp(groupsummary(T,{'group','condition','detector','outcome'}));
end
