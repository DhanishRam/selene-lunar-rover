function T=runStudy(phase)
%RUNSTUDY Rebuild in an empty results folder or resume only missing keys.
if nargin<1,phase=2;end
assert(ismember(phase,[1 2]));setupSelene();
runPilot();safetyCases();
runCampaign('development');runCampaign('validation');
runTests(1:80);
if ~isfile(fullfile(campaignFolder('freeze1'),'snapshot.mat')),freezeStudy(1,'local rebuild');end
checkSnapshot(1);
runCampaign('final');T=generateReport(1);
if phase==2
    trainSlip();runTests(81:88);
    if ~isfile(fullfile(campaignFolder('freeze2'),'snapshot.mat')),freezeStudy(2,'local rebuild');end
    checkSnapshot(2);
    runCampaign('extension');checkLearning(88);T=generateReport(2);
end
end
