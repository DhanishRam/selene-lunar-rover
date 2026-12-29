function buildDriveModels()
%BUILDDRIVEMODELS Rebuild both self-contained SLX files with standard blocks.
% Add rover to the MATLAB path before running. Close the two models first.
c = roverConfig();
folder = fileparts(mfilename('fullpath'));
load_system('simulink');
build('motionController',@controller,c,folder);
build('roverDynamics',@plant,c,folder);
end

function build(name,construct,c,folder)
assert(~bdIsLoaded(name),'Close %s before rebuilding it.',name);
% Build under a fresh name so the existing file remains on the MATLAB path.
model = new_system();
cleanup = onCleanup(@() close_system(model,0));
m = get_param(model,'Name');
ws = get_param(m,'ModelWorkspace');
fields = fieldnames(c);
for k = 1:numel(fields)
    assignin(ws,fields{k},c.(fields{k}));
end
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep',num2str(c.dt),'StopTime','60','SaveFormat','Array', ...
    'SaveTime','on','SaveOutput','on','ReturnWorkspaceOutputs','on', ...
    'LimitDataPoints','off');
construct(m);
layout(m);
save_system(model,fullfile(folder,[name '.slx']));
end

function controller(m)
inputs(m,{'Speed','Yaw rate'});
node(m,'Half difference','Gain',{'Yaw rate'},'Gain','track/2');
node(m,'Left ground','Sum',{'Speed','Half difference'},'Inputs','+-');
node(m,'Right ground','Sum',{'Speed','Half difference'},'Inputs','++');
% An effective radius equal to or greater than r scales both outputs.
for side = {'Left','Right'}
    name = side{1};
    node(m,[name ' magnitude'],'Abs',{[name ' ground']});
end
node(m,'Peak speed','MinMax',{'Left magnitude','Right magnitude'}, ...
    'Function','max','Inputs','2');
node(m,'Radius needed','Gain',{'Peak speed'},'Gain','1/maxWheel');
node(m,'Wheel radius','Constant',{},'Value','radius');
node(m,'Effective radius','MinMax',{'Wheel radius','Radius needed'}, ...
    'Function','max','Inputs','2');
node(m,'Left rate','Product',{'Left ground','Effective radius'},'Inputs','*/');
node(m,'Right rate','Product',{'Right ground','Effective radius'},'Inputs','*/');
outputs(m,{'Target L','Target R'},{'Left rate','Right rate'});
end

function plant(m)
inputs(m,{'Target L','Target R','Slip L','Slip R','Resistance'});
node(m,'Remaining','UnitDelay',{},'InitialCondition','capacity','SampleTime','dt');
subsystem(m,'Left motor',@motor,{'Target L','Remaining'});
subsystem(m,'Right motor',@motor,{'Target R','Remaining'});
subsystem(m,'Traction and power',@traction, ...
    {'Left motor','Right motor','Slip L','Slip R','Resistance'});
subsystem(m,'Axle pose',@pose,{'Traction and power/1','Traction and power/2'});
node(m,'Wh consumed','Gain',{'Traction and power/3'},'Gain','dt/3600');
node(m,'Discharge','Sum',{'Remaining','Wh consumed'},'Inputs','+-');
node(m,'Capacity limits','Saturate',{'Discharge'},'LowerLimit','0','UpperLimit','capacity');
connect(m,'Remaining',{'Capacity limits'});
outputs(m,{'East','North','Heading','Wheel L','Wheel R','Charge Wh','Load W'}, ...
    {'Axle pose/1','Axle pose/2','Axle pose/3', ...
    'Left motor/2','Right motor/2','Remaining','Traction and power/3'});
end

function motor(m)
inputs(m,{'Target','Energy'});
node(m,'Stored','UnitDelay',{},'InitialCondition','0','SampleTime','dt');
node(m,'Limits','Saturate',{'Target'},'LowerLimit','-maxWheel','UpperLimit','maxWheel');
node(m,'Zero','Constant',{},'Value','0');
node(m,'Direction product','Product',{'Limits','Stored'});
node(m,'Brake before reverse','Switch',{'Limits','Direction product','Zero'}, ...
    'Criteria','u2 >= Threshold','Threshold','0');
node(m,'Enabled','Switch',{'Brake before reverse','Energy','Zero'}, ...
    'Criteria','u2 > Threshold','Threshold','0');
node(m,'Rate error','Sum',{'Enabled','Stored'},'Inputs','+-');
node(m,'Drive slew','Saturate',{'Rate error'}, ...
    'LowerLimit','-wheelAccel*dt','UpperLimit','wheelAccel*dt');
node(m,'Brake slew','Saturate',{'Rate error'}, ...
    'LowerLimit','-brakeAccel*dt','UpperLimit','brakeAccel*dt');
node(m,'Demand','Abs',{'Enabled'});
node(m,'Speed','Abs',{'Stored'});
node(m,'Change','Sum',{'Demand','Speed'},'Inputs','+-');
node(m,'Select limit','Switch',{'Drive slew','Change','Brake slew'}, ...
    'Criteria','u2 >= Threshold','Threshold','0');
node(m,'Advance','Sum',{'Stored','Select limit'},'Inputs','++');
connect(m,'Stored',{'Advance'});
outputs(m,{'Next','Current'},{'Advance','Stored'});
end

function traction(m)
inputs(m,{'Wheel L','Wheel R','Slip L','Slip R','Force'});
for side = {'L','R'}
    s = side{1};
    node(m,['Rim ' s],'Gain',{['Wheel ' s]},'Gain','radius');
    node(m,['Lost ' s],'Product',{['Rim ' s],['Slip ' s]});
    node(m,['Ground ' s],'Sum',{['Rim ' s],['Lost ' s]},'Inputs','+-');
    node(m,['Slip speed ' s],'Abs',{['Lost ' s]});
end
node(m,'Total','Sum',{'Ground L','Ground R'},'Inputs','++');
node(m,'Difference','Sum',{'Ground R','Ground L'},'Inputs','+-');
node(m,'Forward','Gain',{'Total'},'Gain','0.5');
node(m,'Angular','Gain',{'Difference'},'Gain','1/track');
node(m,'Speed','Abs',{'Forward'});
node(m,'Yaw magnitude','Abs',{'Angular'});
node(m,'Lost travel','Sum',{'Slip speed L','Slip speed R'},'Inputs','++');
node(m,'Electronics','Constant',{},'Value','idleW');
node(m,'Rolling loss','Product',{'Force','Speed'});
node(m,'Turning loss','Gain',{'Yaw magnitude'},'Gain','turnW');
node(m,'Slip loss','Gain',{'Lost travel'},'Gain','slipW');
node(m,'Total watts','Sum',{'Electronics','Rolling loss','Turning loss','Slip loss'}, ...
    'Inputs','++++');
outputs(m,{'Velocity','Yaw rate','Load'},{'Forward','Angular','Total watts'});
end

function pose(m)
inputs(m,{'Velocity','Yaw rate'});
node(m,'Angle','UnitDelay',{},'InitialCondition','0','SampleTime','dt');
node(m,'Rotation','Gain',{'Yaw rate'},'Gain','dt');
node(m,'Half rotation','Gain',{'Rotation'},'Gain','0.5');
node(m,'Midpoint','Sum',{'Angle','Half rotation'},'Inputs','++');
node(m,'Next angle','Sum',{'Angle','Rotation'},'Inputs','++');
% atan2(sin,cos) wraps independently of MATLAB's modulo expression.
node(m,'Sine','Trigonometry',{'Next angle'},'Operator','sin');
node(m,'Cosine','Trigonometry',{'Next angle'},'Operator','cos');
node(m,'Wrapped','Trigonometry',{'Sine','Cosine'},'Operator','atan2');
connect(m,'Angle',{'Wrapped'});
node(m,'Distance','Gain',{'Velocity'},'Gain','dt');
for axis = {'X','Y'}
    a = axis{1};
    if a=='X', f='cos'; else, f='sin'; end
    node(m,a,'UnitDelay',{},'InitialCondition','0','SampleTime','dt');
    node(m,[a ' direction'],'Trigonometry',{'Midpoint'},'Operator',f);
    node(m,[a ' step'],'Product',{'Distance',[a ' direction']});
    node(m,[a ' next'],'Sum',{a,[a ' step']},'Inputs','++');
    connect(m,a,{[a ' next']});
end
outputs(m,{'East','North','Heading'},{'X','Y','Angle'});
end

function subsystem(m,name,buildSection,sources)
path = [m '/' name];
add_block('built-in/SubSystem',path);
buildSection(path);
layout(path);
connect(m,name,sources);
end

function inputs(m,names)
for k = 1:numel(names)
    node(m,names{k},'Inport',{},'Port',num2str(k),'Interpolate','off');
end
end

function outputs(m,names,sources)
for k = 1:numel(names)
    node(m,names{k},'Outport',sources(k),'Port',num2str(k));
end
end

function node(m,name,kind,sources,varargin)
add_block(['built-in/' kind],[m '/' name],varargin{:});
connect(m,name,sources);
end

function connect(m,destination,sources)
for k = 1:numel(sources)
    src = sources{k};
    if ~contains(src,'/'), src = strcat(src,'/1'); end
    add_line(m,src,sprintf('%s/%d',destination,k));
end
end

function layout(m)
Simulink.BlockDiagram.arrangeSystem(m);
set_param(m,'ZoomFactor','FitSystem');
end
