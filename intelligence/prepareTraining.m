function data=prepareTraining()
% Load only C recordings from the development and validation splits.
groups=["development","validation"];data=struct();
for name=groups
    M=runList(name); M=M(M.policy=="C",:);
    cellX=cell(height(M),1); Y=cellX; A=cellX;
    for i=1:height(M)
        d=load(fullfile(campaignFolder(name),'records',M.key(i)+".mat"),'payload','summary');
        assert(d.summary.key==M.key(i));
        cellX{i}=d.payload.X; Y{i}=d.payload.label;A{i}=d.payload.alarm;
    end
    group.X=vertcat(cellX{:});group.y=vertcat(Y{:});group.rule=vertcat(A{:});
    group.n=cellfun(@numel,Y);group.seed=M.seed;group.key=M.key;
    assert(all(isfinite(group.X),'all') && size(group.X,2)==8 && size(group.X,1)==sum(group.n));
    data.(name)=group;
end
data.names=featureNames();data.seconds=.25;data.hold=.8;
assert(isempty(intersect(data.development.seed,data.validation.seed)));
folder=campaignFolder('training');if ~isfolder(folder),mkdir(folder);end
save(fullfile(folder,'windows.mat'),'data');
end
