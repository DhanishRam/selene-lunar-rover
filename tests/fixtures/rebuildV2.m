function destination = rebuildV2()
%REBUILDV2 Recreate the small regression fixtures in a new temporary folder.
% Requires the full v2 training archive and Statistics and Machine Learning
% Toolbox. From the project root run setupSelene; addpath('tests/fixtures');
% folder = rebuildV2(); then inspect the files before replacing the fixtures.
source = campaignFolder('training');
load(fullfile(source,'slipTree.mat'),'model');
load(fullfile(source,'windows.mat'),'data');
load(fullfile(source,'parity.mat'),'parity');
train = data.development;
val = data.validation;

% Refit only the selected candidate with the original fitPortable options.
native = fitctree(train.X,double(train.y),'PredictorNames',data.names, ...
    'MaxNumSplits',model.maxSplits,'MinLeafSize',35,'Surrogate','off','Prune','off');
[labels,~,leaf] = predict(native,val.X);
assert(isequaln(native.CutPoint,model.cut) && isequal(parity.X,val.X));
assert(isequal(logical(labels),parity.y,treePredict(model,val.X)), ...
    'Native, archived and portable outputs must agree across the validation split.');

% Save every mission assignment and window count, without the training rows.
for name = ["development","validation"]
    group = data.(name);
    splits.(name) = struct('key',group.key,'seed',group.seed,'n',group.n);
end

% Keep the first and last validation row for each (map, leaf) combination.
mapSeed = repelem(val.seed,val.n);
[~,first] = unique([mapSeed leaf],'rows','first');
[~,last] = unique([mapSeed leaf],'rows','last');
rows = unique([first;last]);
assert(isequal(unique(leaf(rows)),find(~native.IsBranchNode)));
sample = struct('rows',rows,'X',val.X(rows,:),'y',logical(labels(rows)));

% The selected v2 tree has one positive leaf. Probe all three splits on
% that path at and immediately to either side of the exact cut point.
nodes = find(native.IsBranchNode);
probes = repmat(val.X(find(labels,1),:),3*numel(nodes),1);
for k = 1:numel(nodes)
    cut = native.CutPoint(nodes(k));
    probes(3*k-2:3*k,model.column(nodes(k))) = cut + [-1;0;1]*eps(cut);
end
boundary = struct('X',probes,'y',logical(predict(native,probes)));
assert(all(any(diff(reshape(boundary.y,3,[])),1)), ...
    'Each cut should have probes on both sides of the classification boundary.');

destination = tempname;
mkdir(destination);
copyfile(fullfile(source,'slipTree.mat'),destination);
save(fullfile(destination,'validation.mat'),'splits','sample','boundary','-v7');
end
