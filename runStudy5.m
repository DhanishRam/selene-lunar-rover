function runStudy5(groups)
%RUNSTUDY5 Log native checks and persist results for every assignment group.
if nargin==0,groups=["checks" "practice" "lunar" "faults" "paired" "contact"];end
root=setupSelene();out=fullfile(root,'results','v5');
if ~isfolder(out),mkdir(out);end
diary(fullfile(out,'study.log'));diaryCleanup=onCleanup(@()diary('off'));
failed=strings(0);
for group=string(groups)
    fprintf('Begin %s at %s\n',group,datetime('now'));
    try
        switch group
            case "checks",verifyV5();
            case "network",runNetwork5(false);
            case "grid",runNetwork5(false,false,true);
            case "resumegrid",runNetwork5(false,true,2);
            case "lost",runNetwork5(true,true);
            case "rerun",runNetwork5(false,true);
            case "source",for site=["Site01" "Site04" "Site20" "Site23"],v5.lunarImport(site);fprintf('Verified TIFF %s\n',site);end
            case "sweep",benchStudy5();benchStudy5(5,"fine");
            case "calibrate",trainSlip5();testSlip5();
            case {"practice","lunar","contact","paired","faults"},evaluateV5(group);
            otherwise,verifyV5(group);
        end
    catch err
        failed(end+1)=group; %#ok<AGROW>
        fprintf(2,'%s\n',getReport(err,'extended','hyperlinks','off'));
    end
    fprintf('Finished %s at %s\n',group,datetime('now'));
end
assert(isempty(failed),'SELENE:study','See study.log. Failed groups %s',strjoin(failed,', '));
end
