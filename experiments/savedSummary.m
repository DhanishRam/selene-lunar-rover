function T=savedSummary(M,folder)
records=cell(height(M),1);
assert(numel(unique(M.key))==height(M),'Duplicate mission IDs');
for i=1:height(M)
    f=fullfile(folder,M.key(i)+".mat");
    tmp=load(f,'summary'); b=tmp.summary;
    assert(strcmp(b.key,M.key(i)),'Unexpected record in %s',f);
    records{i}=b;
end
R=struct2table(vertcat(records{:}),'AsArray',true); R.key=[];
R.outcome=string(R.outcome);R.reason=string(R.reason); T=[M R];
end
