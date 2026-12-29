function model=trainSlip()
folder=campaignFolder('training');
if isfile(fullfile(folder,'slipTree.mat'))
    s=load(fullfile(folder,'slipTree.mat'),'model');model=s.model;
    assert(modelAvailable(model));return
end
prepareTraining();
model=fitPortable(fullfile(folder,'windows.mat'),folder);
root=fileparts(mfilename('fullpath'));
files={'fitPortable.m','episodeMetrics.m','modelAvailable.m','featureNames.m','treePredict.m'};
for i=1:numel(files),copyfile(fullfile(root,files{i}),folder);end
zip(fullfile(folder,'MATLAB-Online.zip'),[files {'windows.mat'}],folder);
end
