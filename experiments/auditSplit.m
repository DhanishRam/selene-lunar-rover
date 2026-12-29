function T=auditSplit(name)
base=campaignFolder(name); D=load(fullfile(base,'manifest.mat'));
M=runList(name);assert(isequaln(D.M,M),'Assignment changed');
folder=fullfile(base,'records'); names=dir(fullfile(folder,'*.mat'));
assert(numel(names)==height(M)&&numel(unique(M.key))==height(M),'Record count mismatch');
T=savedSummary(M,folder);
assert(all(ismember(T.outcome,["success","abort","timeout","collision","offTarget"])));
assert(all(isfinite(T.time)&T.time>0&T.ticks==round(T.time/.05)));
assert(~any(T.outcome=="success" & (T.distance>1|T.residual>=.01|T.charge<.10|T.gap<=0|T.time>108)));
assert(~any(T.gap<=0 & T.outcome~="collision"),'Unrecorded contact');
assert(all(T.restarts==0),'Illegal restart');
if name=="extension",assert(~any(T.fallback),'Unexpected fallback');end
end
