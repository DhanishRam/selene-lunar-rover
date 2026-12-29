function S=safetyCases()
r={};
for scenario={'wall','battery','blackout','drift','compound'}
    for method='ABC'
        q=runMission(seleneConfig(990,scenario{1},method));b=q.summary;
        ix=find(ismember(q.mode,{'brake','relocalise','abort'}),1);
        assert(~isempty(ix),'No stop in %s',scenario{1})
        noDrive=~any(q.commands(ix+1:end,:)~=0,'all');
        switch scenario{1}
            case 'wall', expected=strcmp(b.reason,'no route');
            case 'battery',expected=strcmp(b.reason,'energy reserve');
            case 'drift',expected=strcmp(b.reason,'gyro disagreement');
            otherwise,expected=ismember(b.reason,{'fix timeout','landmarks lost'});
        end
        pass=strcmp(b.outcome,'abort')&&b.restarts==0&&b.gap>0&&b.residual<.01&&noDrive&&expected;
        r(end+1,:)={scenario{1},method,b.reason,q.t(ix),b.time,b.gap,b.residual,b.restarts,pass}; %#ok<AGROW>
    end
end
S=cell2table(r,'VariableNames',{'scenario','method','reason','brakeTime','terminalTime','minGap','endRadSec','restarts','pass'});
folder=campaignFolder('safety');if ~isfolder(folder),mkdir(folder);end
writetable(S,fullfile(folder,'cases.csv'));disp(S);assert(all(S.pass),'Stop case failure');
end
