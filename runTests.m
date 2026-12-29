function results=runTests(ids)
%RUNTESTS Run each numbered acceptance check and preserve failures by ID.
root=setupSelene();
if nargin==0,ids=1:88;end
assert(all(ismember(ids,1:88)) && numel(ids)==numel(unique(ids)));
names=splitlines(strtrim(fileread(fullfile(root,'tests','inventory.txt'))));
assert(numel(names)==88,'Expected 88 test descriptions');
passed=false(numel(ids),1);message=strings(size(passed));duration=zeros(size(passed));
for j=1:numel(ids)
    id=ids(j);timer=tic;
    try
        if ismember(id,[21:28 30:34]),checkDrive(id);
        elseif id>=61&&id<=70,checkDashboard(id);
        elseif id>=81,checkLearning(id);
        else,checkCore(id);
        end
        passed(j)=true;
    catch err
        message(j)=string(getReport(err,'basic','hyperlinks','off'));
        fprintf(2,'T%02d %s failed\n%s\n',id,names{id},message(j));
    end
    duration(j)=toc(timer);
end
results=table(compose('T%02d',ids(:)),string(names(ids(:))),passed,duration,message,...
    'VariableNames',{'test','description','passed','seconds','diagnostic'});
folder=campaignFolder('tests');if ~isfolder(folder),mkdir(folder);end
file=sprintf('checks-%02d-%02d-n%d.csv',ids(1),ids(end),numel(ids));
writetable(results,fullfile(folder,file));fprintf('%d/%d checks passed.\n',sum(passed),numel(ids));
assert(all(passed),'SELENE:test','Failed IDs %s',strjoin(results.test(~passed),', '));
end
