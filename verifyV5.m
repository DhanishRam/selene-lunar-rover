function results=verifyV5(groups)
%VERIFYV5 Run the requested checks independently. Always retain failing rows.
root=setupSelene();dest=fullfile(root,'results','v5');
if ~isfolder(dest),mkdir(dest);end
if nargin<1,groups=["terrain","drive","plant","detector","simulink","dds","multibody"];end
groups=string(groups);rows=cell(numel(groups),1);
for i=1:numel(groups)
    name=groups(i);clock=tic;passed=false;message="";
    fprintf('Running %s\n',name);
    try
        switch name
            case "terrain",testLunar();
            case "drive",testDrive5();
            case "guard",testGridGuard5();
            case "plant",testPhysics5();
            case "detector",v5.rosBenchmark();
            case "simulink",testPhysics5(false,false,true);
            case "multibody",testPhysics5(false,true,false);
            case "dds",testDds5();
            case "dashboard",testDashboard5();
            case "controls",testControls5();
            otherwise,error('SELENE:suite','Unknown suite');
        end
        passed=true;
    catch err
        message=string(getReport(err,'extended','hyperlinks','off'));
        fprintf(2,'%s\n',message);
    end
    rows{i}=struct('suite',name,'passed',passed,'seconds',toc(clock),'diagnostic',message);
    results=struct2table(vertcat(rows{1:i}));
    writetable(results(end,:),fullfile(dest,"check-"+name+".csv"));
    fprintf('%s status %d\n',name,passed);
end
assert(all(results.passed),'SELENE:test','Failed suites %s',strjoin(results.suite(~results.passed),', '));
end
