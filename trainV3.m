function [model,score]=trainV3(destination)
% Rebuild candidates from synthetic development data in an isolated folder.
% Fitting requires Statistics and Machine Learning Toolbox. Inference does not.
setupSelene();
if nargin==0,destination=tempname;end
if ~isfolder(destination),mkdir(destination);end
trainSeeds=4001:4024; validationSeeds=4101:4108;
[X,Y,G]=v3.training(trainSeeds);
limits=[3 7 15];candidates=cell(size(limits)); refs=cell(size(limits));
score=table();
for i=1:numel(limits)
    [m,refs{i}]=v3.fit(X,Y,limits(i));candidates{i}=m;
    trials=v3.evaluate(validationSeeds,[.54 .69 .74 .82 .98],...
        ["nominal","slip","loss","obstacle","combined"],"tree",m);
    row=v3.summarize(trials,{'policy'});row.splitLimit=limits(i);
    score=[score;row]; %#ok<AGROW>
end
[~,order]=sortrows(score,{'collisions','restarts','missed','falsePerMinute','delaySeconds','splitLimit'});
pick=order(1);model=candidates{pick};score.selected=score.splitLimit==limits(pick);
% Compact prediction fixture, including positive windows and every fitted map.
reference=refs{pick};ix=unique([round(linspace(1,numel(Y),100))';find(Y,12);find(reference,12)]);
parity=struct('X',X(ix,:),'y',reference(ix),'seed',G(ix));
meta=struct('training',trainSeeds,'validation',validationSeeds,'windows',numel(Y),...
    'positive',nnz(Y),'splitLimit',limits(pick),'collectionMethod','B','featureNames',{v3.names()});
save(fullfile(destination,'selene-v3.mat'),'model','meta','parity');
writetable(score,fullfile(destination,'selection.csv'));
disp(score);disp(meta);fprintf('Candidate saved in %s\n',destination);
end
