function freezeStudy(phase,commit)
% Archive the executable policy and report sources verbatim before holdout.
root=fileparts(fileparts(mfilename('fullpath')));
folder=campaignFolder(sprintf('freeze%d',phase));if ~isfolder(folder),mkdir(folder);end
names={'runMission.m','generateReport.m','documentation/PROTOCOL.md'};
for dirName={'config','rover','navigation','terrain','localisation','faultRecovery','intelligence','experiments'}
    list=dir(fullfile(root,dirName{1},'*.m'));
    for j=1:numel(list),names{end+1}=fullfile(dirName{1},list(j).name);end %#ok<AGROW>
end
source=cellfun(@(name)fileread(fullfile(root,name)),names,'UniformOutput',false);
config=seleneConfig(); model=[];M=runList('final');
if phase==2
    M=runList('extension');a=load(fullfile(campaignFolder('training'),'slipTree.mat'));model=a.model;
    assert(modelAvailable(model));
end
file=fullfile(folder,'snapshot.mat');
if isfile(file)
    a=load(file);assert(isequaln(a.source,source)&&isequaln(a.model,model)&&isequaln(a.M,M),'Frozen snapshot differs');
    return
end
save(file,'source','names','commit','M','config','model');
writelines([string(commit);string(config.revision);string(names(:))],fullfile(folder,'revision.txt'));
end
