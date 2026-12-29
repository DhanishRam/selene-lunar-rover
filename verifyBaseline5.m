function verifyBaseline5()
%VERIFYBASELINE5 Repeat release tests without touching the historical evidence.
root=fileparts(mfilename('fullpath'));old=pwd;back=onCleanup(@()cd(old));cd(root);
out=fullfile(root,'results','v5');if ~isfolder(out), mkdir(out); end
logfile=fullfile(out,'baseline.log');
diary(logfile); closeLog=onCleanup(@()diary('off'));
fprintf('Baseline verification %s\n',string(datetime('now')));
inventory=checkSelene5();writetable(inventory,fullfile(out,'inventory.csv'));
checks=runTests();writetable(checks,fullfile(out,'baseline.csv'));
runV3Tests();runV4Tests();
fprintf('Baseline suites completed.\n');
end
