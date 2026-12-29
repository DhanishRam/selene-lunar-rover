function verifyRelease(phase)
%VERIFYRELEASE Offline verification without creating any new benchmark keys.
if nargin==0,phase=2;end
root=setupSelene();
assert(~isempty(which('SeleneDashboard'))&&isfile(fullfile(root,'rover','roverDynamics.slx')));
r=referenceRoutes();
assert(isequal([r.distance,size(r.weighted,1)-1,round(r.cost,3),size(r.detour,1)-1,round(r.remaining,3)],...
    [70 96 108.045 72 114.942])&&isempty(r.none)&&all(r.command==0));
safetyCases();
auditConfigurations(phase);
a=replayRun('P1-M01-F1-R1-C');b=replayRun('P1-M01-F3-R1-A');
assert(strcmp(a.summary.outcome,'success')&&strcmp(b.summary.outcome,'abort'));
for p=1:phase
    checkSnapshot(p);
    folder=campaignFolder(sprintf('v%d',p));file=fullfile(folder,'outcomes.csv');
    before=fileread(file);[T,R]=generateReport(p);
    assert(strcmp(before,fileread(file)) && R.missions==200 && height(T)==3000+(p-1)*400);
    v=VideoReader(fullfile(folder,'SELENE.mp4'));assert(abs(v.Duration-90)<.1);
    for t=[1 17 38 56 86],v.CurrentTime=t;img=readFrame(v);assert(std(double(img(:)))>12);end
end
if phase==2
    checkLearning(85);checkLearning(88);
    q=replayRun('P2-M41-F5-R1-tree');assert(~q.summary.fallback);
end
fprintf('Verification completed from %s. No new study keys.\n',root);
end
