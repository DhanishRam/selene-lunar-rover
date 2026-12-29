function [T,metrics]=runCampaign(group,limit,base)
% Checkpoint each key by atomic rename after successful simulation and save.
if nargin<2,limit=inf;end
if nargin<3,base=campaignFolder(group);end
if ~isfolder(base),mkdir(base);end
folder=fullfile(base,'records');if ~isfolder(folder),mkdir(folder);end
M=runList(group);plan=fullfile(base,'manifest.mat');model=[];
if strcmp(group,'extension')
    a=load(fullfile(campaignFolder('training'),'slipTree.mat'),'model');model=a.model;
    assert(modelAvailable(model),'Freeze a valid portable tree first');
end
if isfile(plan)
    previous=load(plan);
    assert(isequaln(previous.M,M)&&isequaln(previous.model,model),'Manifest or tree changed');
else
    checks=prepareMaps(M);writetable(checks,fullfile(base,'feasibility.csv'));
    writetable(M,fullfile(base,'manifest.csv'));save(plan,'M','model');
end
timer=tic; submitted=0; skipped=0; maxBytes=0;
for i=1:height(M)
    key=M.key(i); file=fullfile(folder,key+".mat");
    if isfile(file),skipped=skipped+1;continue;end
    if submitted>=limit,break;end
    c=missionFor(M(i,:),model);
    out=runMission(c);summary=out.summary;events=out.events;
    payload=struct();
    if M.policy(i)=="C" && ismember(M.split(i),["development","validation"])
        payload.X=out.X;payload.label=out.label;payload.alarm=out.alarm;
    end
    if (M.split(i)=="final" && M.policy(i)=="C") || ~strcmp(summary.outcome,'success') || ...
            M.rep(i)==1 && ismember(M.seed(i),[min(M.seed) 901:910])
        payload.trace=out;
    end
    info=whos('out');maxBytes=max(maxBytes,info.bytes);
    part=fullfile(folder,key+".part.mat");
    save(part,'c','summary','events','payload','-v7');
    assert(~isfile(file),'Duplicate key %s',key);
    [ok,msg]=movefile(part,file);assert(ok,'%s',msg);
    submitted=submitted+1;
    if mod(submitted,100)==0,fprintf('%s   %d/%d   %.1f s\n',group,i,height(M),toc(timer));end
end
files=dir(fullfile(folder,'*.mat'));
metrics=struct('new',submitted,'skipped',skipped,'seconds',toc(timer),...
    'bytes',sum([files.bytes]),'maxRunBytes',maxBytes);
T=table;
if skipped+submitted==height(M)
    T=savedSummary(M,folder);
    if ~isfile(fullfile(base,'summary.csv')),writetable(T,fullfile(base,'summary.csv'));end
    disp(groupsummary(T,{'policy','outcome'}))
end
end
