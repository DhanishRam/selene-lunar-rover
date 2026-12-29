function auditConfigurations(phase)
% Confirm the saved inputs, independent of the compact CSV summaries.
setupSelene(); groups=["development","validation","final"];
if phase==2,groups(end+1)="extension";end
total=0;
for group=groups
    folder=campaignFolder(group); manifest=load(fullfile(folder,'manifest.mat'));
    M=runList(group);assert(isequaln(M,manifest.M));
    for i=1:height(M)
        key=M.key(i);
        d=load(fullfile(folder,'records',key+".mat"),'c','summary');
        expected=missionFor(M(i,:),manifest.model);
        assert(isequaln(d.c,expected) && isempty(d.c.events),'Input mismatch %s',key);
        assert(strcmp(d.summary.key,key) && ~d.summary.fallback && d.summary.restarts==0,'Unexpected state %s',key);
        total=total+1;
    end
end
assert(total==3000+400*(phase-1));fprintf('%d mission input records matched their assignments.\n',total);
end
