function [model,folder] = buildMultibody(runBench)
%BUILDMULTIBODY Generate a floating lunar drive bench with six disk contacts.
% Requires MATLAB R2026b, Simulink, Simscape and Simscape Multibody.
% [model, folder] = v5.buildMultibody(true) also runs a two-second step.
% Generated files are isolated in a new results/v5 folder on every build.
% This is an experimental flat-plane test rig, separate from physicalReplay.
if nargin==0,runBench=false;end
assert(~isempty(which('smimport')) && ~isempty(which('simscape.addConnection')), ...
    'SELENE:multibody','Install Simscape and Simscape Multibody before building the bench.');
root=fileparts(fileparts(mfilename('fullpath')));
urdf=fullfile(root,'ros2_ws','src','selene_ros','urdf','selene.urdf');
model='selene5LunarBench';
assert(~bdIsLoaded(model),'SELENE:benchOpen','Close the previous bench before rebuilding.');
base=fullfile(root,'results','v5');
if ~isfolder(base),mkdir(base);end
folder=tempname(base); mkdir(folder);
oldFolder=pwd;restore=onCleanup(@()cd(oldFolder)); %#ok<NASGU>
% The installer leaves the ROS description unchanged. smimport grounds the
% root. Give it a static parent and a 6-DOF joint 2 mm above first contact.
world=['<link name="laboratory"/>' newline ...
    '<joint name="free_base" type="floating"><parent link="laboratory"/>' ...
    '<child link="base_link"/><origin xyz="0 0 0.342"/></joint>' newline];
txt=fileread(urdf);
assert(contains(txt,'<link name="base_link">'),'SELENE:rootLink','Missing URDF chassis.');
txt=strrep(txt,'<link name="base_link">',[world '<link name="base_link">']);
fil=fullfile(folder,'floating.urdf');
fid=fopen(fil,'w');assert(fid>=0,'SELENE:write','Cannot open generated URDF.');
fprintf(fid,'%s',txt);fclose(fid);
cd(folder);
load_system('simulink');load_system('sm_lib');load_system('nesl_utility');
h=smimport(fil,'ModelName',model);
assert(strcmp(get_param(h,'Name'),model),'SELENE:model','Unexpected smimport model name.');
set_param(h,'Solver','ode15s','MaxStep','0.001','RelTol','1e-5',...
    'StopTime','2','ReturnWorkspaceOutputs','on');
% Find imported blocks by their joint names and library references.
worldBlock=libraryBlock(model,'World Frame');
gravity=libraryBlock(model,'Mechanism Configuration');
configure(gravity,{'GravityVector','Gravity','GravityValue','UniformGravityVector'},{'[0 0 -1.62]'});
plane=add_block('sm_lib/Curves and Surfaces/Infinite Plane',[model '/Level plane']);
connect(worldBlock,'W',plane,'R');
% Keep each drive independent. PD steering references are in radians.
for side={'left','right'}
    for axle={'front','middle','rear'}
        label=[side{1} '_' axle{1}];
        joint=resolve(model,[label '_spin']);
        % A Revolute Joint's F frame has +Z on its axle. The Disk lies
        % in that frame's XY plane, independent of the URDF visual rotation.
        disk=add_block('sm_lib/Curves and Surfaces/Disk',[model '/' label '_disk']);
        configure(disk,{'DiskRadius','Radius','RadiusValue'},{'0.14'});
        contact=add_block('sm_lib/Forces and Torques/Spatial Contact Force', ...
            [model '/' label '_contact']);
        connect(joint,'F',disk,'R');connect(plane,'G',contact,'B');
        connect(disk,'G',contact,'F');
        % Keep the R2026b contact defaults. These are numerical settings
        % for a rigid level surface and do not represent measured regolith.
        controlJoint(model,joint,label,0,0.65,0.95,'2.5');
        if ~strcmp(axle{1},'middle')
            steer=resolve(model,[label '_steer']);
            controlJoint(model,steer,[label '_steering'],8,0.35,1.5,'0');
        end
    end
end
% Equal restoring torques resist common-mode rocker rotation, allowing
% opposite rocker articulation. This finite-stiffness differential avoids
% changing the ROS kinematic tree into a closed loop.
for side={'left','right'}
    id=side{1};
    rocker=resolve(model,[id '_rocker_joint']);
    rate=measure(model,rocker,[id '_rockerRate'],'w','rad/s');
    angle=measure(model,rocker,[id '_rockerAngle'],'q','rad');
    enableTorque(rocker);
    jointHandles.(id)=rocker;
    sideTorque.(id)=feedback(model,[id '_rocker'],angle,rate,'0',20,2);
end
total=add_block('simulink/Math Operations/Sum',[model '/Differential'],'Inputs','++');
wire(model,sideTorque.left,total,1);wire(model,sideTorque.right,total,2);
for side={'left','right'}
    drive(model,jointHandles.(side{1}),[side{1} '_rocker'],total,15);
end
Simulink.BlockDiagram.arrangeSystem(model);
set_param(h,'SimulationCommand','update');
save_system(h,fullfile(folder,[model '.slx']));
if runBench
    out=sim(model);
    assert(out.tout(end)>1.99,'SELENE:benchTime','Incomplete simulation.');
    for side={'left','right'}
        for axle={'front','middle','rear'}
            speeds=out.get([side{1} '_' axle{1} '_velocity_log']);
            assert(all(isfinite(speeds.Data(:))) && max(speeds.Data(:))>.1, ...
                'SELENE:benchShaft','A wheel failed to turn or became nonfinite.');
        end
    end
    save(fullfile(folder,'bench.mat'),'out');
end
end

function b=resolve(model,joint)
allBlocks=find_system(model,'SearchDepth',1,'Type','Block');
names=regexprep(lower(string(get_param(allBlocks,'Name'))),'[^a-z0-9]','');
match=names==regexprep(lower(string(joint)),'[^a-z0-9]','');
assert(nnz(match)==1,'SELENE:joint','Could not resolve joint %s.',joint);
b=get_param(allBlocks{match},'Handle');
end

function b=libraryBlock(model,name)
blocks=find_system(model,'SearchDepth',1,'Type','Block');
refs=string(get_param(blocks,'ReferenceBlock'));
labels=string(get_param(blocks,'Name'));
match=endsWith(regexprep(refs,'\s+',' '),['/' name]) | ...
    strcmpi(regexprep(labels,'\s+',' '),name);
assert(nnz(match)==1,'SELENE:libraryBlock','Could not resolve block %s.',name);
b=get_param(blocks{match},'Handle');
end

function configure(block,keys,values)
% Fail visibly if the installed release has a different mask. Never leave
% a gravity, radius or actuator selection at an unintended default.
available=fieldnames(get_param(block,'DialogParameters'));
reason='parameter name absent';
for n=1:numel(keys)
    key=keys{n};
    if ismember(['Rz' key],available),key=['Rz' key];end
    if ~ismember(key,available),continue;end
    for k=1:numel(values)
        try
            set_param(block,key,values{k});return
        catch err
            reason=err.message;
        end
    end
end
error('SELENE:mask','%s needs %s (%s). Available fields: %s', ...
    getfullname(block),strjoin(keys,', '),reason,strjoin(available,', '));
end

function p=port(b,key)
info=simscape.connectionPortProperties(b);
names=string({info.Name});labels=string({info.Label});
idx=find(names==string(key),1);
if isempty(idx),idx=find(labels==string(key),1);end
if isempty(idx),idx=find(strcmpi(names,key),1);end
if isempty(idx) && numel(info)==1,idx=1;end
assert(~isempty(idx),'SELENE:port','Missing %s at %s. Available ports: %s', ...
    key,getfullname(b),strjoin(names,', '));
p=info(idx).Name;
end

function connect(a,ka,b,kb)
simscape.addConnection(a,port(a,ka),b,port(b,kb));
end

function wire(model,a,b,k)
ap=get_param(a,'PortHandles');bp=get_param(b,'PortHandles');
add_line(model,ap.Outport(1),bp.Inport(k),'autorouting','on');
end

function enableTorque(j)
configure(j,{'TorqueActuationMode','TorqueActuation'},...
    {'InputTorque','ProvidedByInput','Provided by Input','Input'});
end

function converter=measure(model,j,name,quantity,units)
if strcmp(quantity,'w')
    configure(j,{'SenseVelocity','VelocitySensing','SensingVelocity','VelocitySensor'},{'on'});
else
    configure(j,{'SensePosition','PositionSensing','SensingPosition','PositionSensor'},{'on'});
end
converter=add_block('nesl_utility/PS-Simulink Converter',[model '/' name],'Unit',units);
connect(j,quantity,converter,'input');
logger=add_block('simulink/Sinks/To Workspace',[model '/' name '_record'], ...
    'VariableName',[name '_log'],'SaveFormat','Timeseries');
wire(model,converter,logger,1);
end

function total=feedback(model,name,angle,rate,command,kp,kd)
target=add_block('simulink/Sources/Step',[model '/' name '_reference'], ...
    'Time','0.25','Before','0','After',command);
err=add_block('simulink/Math Operations/Sum',[model '/' name '_error'],'Inputs','+-');
wire(model,target,err,1);
if kp==0
    wire(model,rate,err,2);
    total=add_block('simulink/Math Operations/Gain',[model '/' name '_P'],'Gain',num2str(kd));
    wire(model,err,total,1);
else
    wire(model,angle,err,2);
    p=add_block('simulink/Math Operations/Gain',[model '/' name '_P'],'Gain',num2str(kp));
    d=add_block('simulink/Math Operations/Gain',[model '/' name '_D'],'Gain',num2str(kd));
    total=add_block('simulink/Math Operations/Sum',[model '/' name '_PD'],'Inputs','+-');
    wire(model,err,p,1);wire(model,rate,d,1);
    wire(model,p,total,1);wire(model,d,total,2);
end
end

function drive(model,j,name,signal,limit)
sat=add_block('simulink/Discontinuities/Saturation',[model '/' name '_limit'], ...
    'UpperLimit',num2str(limit),'LowerLimit',num2str(-limit));
actuator=add_block('nesl_utility/Simulink-PS Converter',[model '/' name '_Nm'],...
    'Unit','N*m','FilteringAndDerivatives','filter','InputFilterTimeConstant','0.001');
wire(model,signal,sat,1);wire(model,sat,actuator,1);connect(actuator,'output',j,'t');
end

function controlJoint(model,j,name,kp,kd,limit,command)
enableTorque(j);
rate=measure(model,j,[name '_velocity'],'w','rad/s');angle=[];
if kp>0,angle=measure(model,j,[name '_angle'],'q','rad');end
drive(model,j,name,feedback(model,name,angle,rate,command,kp,kd),limit);
end
