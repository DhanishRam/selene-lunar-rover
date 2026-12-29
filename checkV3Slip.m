function scores=checkV3Slip(model)
% Closed-loop regression across both sides of the old 0.7165 m/s split.
root=setupSelene();
if nargin==0
    saved=load(fullfile(root,'models','selene-v3.mat'),'model'); model=saved.model;
end
speeds=[.70 .71 .72 .86]; rows=zeros(numel(speeds),5);
for i=1:numel(speeds)
    for seed=3001:3003
        c=seleneConfig(seed,'slip','C',1);c.speed=speeds(i);c.model=model;c.detector='tree';
        q=runMission(c);
        assert(~q.summary.fallback,'SELENE:missingDetector','Missing detector during test');
        s=episodeMetrics(q.label,q.alarm,numel(q.label),.25);
        rows(i,:)=rows(i,:)+[1 s.episodes s.missed s.falseStarts strcmp(q.summary.outcome,'success')];
    end
end
scores=array2table([speeds' rows],'VariableNames',{'speed','missions','episodes','missed','falseStarts','arrived'});
disp(scores);
assert(all(scores.episodes>=scores.missions & scores.missed==0),'SELENE:missedSlip',...
    'The rover must detect slip at every test speed, even when it arrives.');
assert(all(scores.arrived==scores.missions),'SELENE:arrival','Detection must preserve completion');
end
