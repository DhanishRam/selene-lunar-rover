function [model,scores,parity]=fitPortable(inputFile,destination)
% Can be run separately in MATLAB Online with only the synthetic input MAT
% and files in this folder. No final-map data needed or accepted.
if nargin<1,inputFile='windows.mat';end
if nargin<2,destination=pwd;end
if ~isfolder(destination),mkdir(destination);end
a=load(inputFile,'data'); d=a.data; train=d.development; val=d.validation;
assert(isequal(d.names,featureNames())&&numel(unique(train.seed))==24&&numel(unique(val.seed))==8);
assert(isequal(unique(train.seed),1100+37*(1:24)')&&isequal(unique(val.seed),1100+37*(25:32)'));
assert(all(startsWith(train.key,'P1-'))&&all(startsWith(val.key,'P1-')));
scores=episodeMetrics(val.y,val.rule,val.n,d.seconds);scores.splits=0;
sizes=[4 8 16 32]; candidates=cell(size(sizes));
for i=1:numel(sizes)
    tr=fitctree(train.X,double(train.y),'PredictorNames',d.names,'MaxNumSplits',sizes(i),...
        'MinLeafSize',35,'Surrogate','off','Prune','off');
    [~,idx]=ismember(tr.CutPredictor,d.names);
    nodeLabels=string(tr.NodeClass);
    assert(all(ismember(nodeLabels,["0","1"])),'Unexpected class in exported tree');
    model=struct('version',1,'names',{d.names},'column',idx(:),'cut',tr.CutPoint,...
        'children',tr.Children(:,1),'label',nodeLabels=="1");
    assert(modelAvailable(model),'Malformed portable tree');
    assert(all(tr.Children(idx>0,1)+1==tr.Children(idx>0,2)));
    portable=treePredict(model,val.X);
    assert(isequal(portable,logical(predict(tr,val.X))),'Portable inference mismatch');
    sustained=false(size(portable));offset=0;
    for j=1:numel(val.n)
        ix=offset+(1:val.n(j));offset=offset+val.n(j);
        sustained(ix)=movmax(portable(ix),[floor(d.hold/d.seconds) 0]);
    end
    row=episodeMetrics(val.y,sustained,val.n,d.seconds);row.splits=sizes(i);
    scores=[scores;row];candidates{i}=model; %#ok<AGROW>
end
[~,order]=sortrows(scores(2:end,:),{'missed','alarmsPerMin','delaySeconds','splits'});
model=candidates{order(1)};model.maxSplits=sizes(order(1));model.trainWindows=numel(train.y);
model.validationWindows=numel(val.y);model.missing='zero correction plus explicit missingFix';
parity.X=val.X;parity.y=treePredict(model,val.X);
scores.selected=scores.splits==model.maxSplits;disp(scores);
save(fullfile(destination,'slipTree.mat'),'model');
save(fullfile(destination,'parity.mat'),'parity');
writetable(scores,fullfile(destination,'detection.csv'));
end
