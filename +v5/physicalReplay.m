function q = physicalReplay(z,commands,start)
%PHYSICALREPLAY Run the reduced six-contact plant from held v,w commands.
% q = v5.physicalReplay() uses a synthetic asymmetric obstacle course.
% q = v5.physicalReplay(map, [seconds, metresPerSec, radiansPerSec], [x y yaw])
% Each demand applies until the next timestamp. The last row ends replay.
% z may be a v5.lunarTerrain map or a south-first 1 m grid of elevations.
% Returns simulation truth for plotting and scoring only.
root=fileparts(fileparts(mfilename('fullpath')));
oldFolder=pwd;
restore=onCleanup(@()cd(oldFolder)); %#ok<NASGU>
cd(root);
base=fullfile('results','v5');if ~isfolder(base),mkdir(base);end
[~,name]=fileparts(tempname);
assert(~isempty(regexp(name,'^[a-zA-Z0-9_-]+$','once')),'Unexpected temporary file name.');
folder=fullfile(base,name);mkdir(folder);
cleanup=onCleanup(@()rmdir(fullfile(root,folder),'s')); %#ok<NASGU>
out=fullfile(folder,'trace.csv');
cmd=sprintf('python3 tools/physics5.py --out %s',out);
if nargin>0
    assert(nargin>=2,'SELENE:demCommands','Provide an N by 3 command matrix.');
    if nargin<3,start=[2 12 0];end
    if isstruct(z)
        m=z;z=m.z;
        assert(~isfield(m,'spacing') || m.spacing==1,'SELENE:spacing','Expected metre-spaced heights.');
        if isfield(m,'missing'),z(m.missing)=nan;end
    end
    validateattributes(z,{'numeric'},{'nonempty','real','2d'});
    validateattributes(start,{'numeric'},{'size',[1 3],'real','finite'});
    validateattributes(commands,{'numeric'},{'ncols',3,'real','finite'});
    assert(size(commands,1)>=2 && commands(1,1)==0 && ...
        all(diff(commands(:,1))>0 & diff(commands(:,1))<=1), ...
        'SELENE:commands','Time must start at zero and advance by at most 1 s.');
    heights=fullfile(folder,'height.csv');demand=fullfile(folder,'command.csv');
    writematrix(z,heights);
    writetable(array2table(commands,'VariableNames',{'t','v','w'}),demand);
    cmd=sprintf('%s --dem %s --commands %s --start %.17g %.17g %.17g', ...
        cmd,heights,demand,start(1),start(2),start(3));
end
[code,logText]=system([cmd ' 2>&1']);
assert(code==0 && isfile(out),'SELENE:physicalBridge', ...
    'Python reduced-model execution failed. Check python3 on the MATLAB PATH. %s',logText);
q=readtable(out);
assert(q.t(1)==0 && all(diff(q.t)>0) && all(isfinite(q{:,:}),'all'), ...
    'SELENE:physicalData','Invalid trace from reduced model.');
end
