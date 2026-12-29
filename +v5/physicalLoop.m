function [out,file] = physicalLoop(map,commands,start)
%PHYSICALLOOP Build and run a native 20 Hz closed loop, without Simscape.
% [out,file] = v5.physicalLoop(); plot(out.truth.Time,out.truth.Data(:,1))
% The optional arguments are a map structure from v5.lunarTerrain, a matrix
% of time (s), speed (m/s), yaw rate (rad/s) and the initial [x y yaw].
if nargin<1,map=v5.lunarTerrain(struct('site','Site01','tile',13));end
if nargin<2
    t=(0:.05:8)';commands=[t .4*(t<6) .08*(t>=2.75 & t<4.75)];
end
if nargin<3,start=[2 12 0];end
validateattributes(start,{'numeric'},{'size',[1 3],'finite','real'});
validateattributes(commands,{'numeric'},{'2d','ncols',3,'finite','real'});
assert(size(commands,1)>1 && commands(1,1)==0 && ...
    all(abs(diff(commands(:,1))-.05)<1e-8),'SELENE:times','Expected 20 Hz commands from t=0.');
assert(map.spacing==1,'SELENE:spacing','Expected a metre-spaced DEM.');
Z=map.z;Z(map.missing)=nan;
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'models','v5'));
folder=fullfile(root,'results','v5');if ~isfolder(folder),mkdir(folder);end
folder=tempname(folder);mkdir(folder);
% Use a distinct name so the archived diagram cannot shadow this build.
model='selene5PhysicalLoopRun';
assert(~bdIsLoaded(model),'SELENE:openLoop','Close the previous model before rebuilding.');
file=fullfile(folder,[model '.slx']);
load_system('simulink');new_system(model);
ws=get_param(model,'ModelWorkspace');
assignin(ws,'surfaceZ',Z);assignin(ws,'initialPose',start);assignin(ws,'demand',commands);
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','0.05', ...
    'StopTime',num2str(commands(end,1),17),'ReturnWorkspaceOutputs','on','SaveTime','on');
node('Sources/From Workspace','Demand',[35 165 150 205], ...
    'VariableName','demand','Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime','0.05');
node('Math Operations/Sum','Error',[240 50 270 90],'Inputs','+-');
node('Math Operations/Gain','Correction',[310 50 365 90],'Gain','0.25');
node('Math Operations/Sum','Request',[425 115 455 155],'Inputs','++');
node('Signal Routing/Switch','Zero override',[540 160 590 210],'Criteria','u2 ~= 0');
node('Discontinuities/Saturation','Limit',[635 160 690 210], ...
    'UpperLimit','[1 0.75]','LowerLimit','[-1 -0.75]');
node('User-Defined Functions/Level-2 MATLAB S-Function','Six contacts',[765 145 955 225], ...
    'FunctionName','seleneWheelPlant5','Parameters','surfaceZ,initialPose');
node('Sinks/To Workspace','Simulation truth',[1030 245 1160 285], ...
    'VariableName','truth','SaveFormat','Timeseries');
node('Sinks/To Workspace','Encoder and gyro',[1010 35 1160 75], ...
    'VariableName','sensors','SaveFormat','Timeseries');
node('Sinks/To Workspace','Applied demand',[715 295 875 335], ...
    'VariableName','applied','SaveFormat','Timeseries');
line('Demand/1','Error/1');line('Error/1','Correction/1');
line('Correction/1','Request/1');line('Demand/1','Request/2');
line('Request/1','Zero override/1');line('Demand/1','Zero override/2');
line('Demand/1','Zero override/3');line('Zero override/1','Limit/1');
line('Limit/1','Six contacts/1');line('Limit/1','Applied demand/1');
line('Six contacts/1','Encoder and gyro/1');line('Six contacts/1','Error/2');
line('Six contacts/2','Simulation truth/1');
set_param(model,'SimulationCommand','update');save_system(model,file);
out=sim(model);
assert(numel(out.truth.Time)==size(commands,1) && all(isfinite(out.truth.Data),'all'), ...
    'SELENE:loopResult','Incomplete or nonfinite Simulink trajectory.');
save(fullfile(folder,'response.mat'),'out');

    function node(library,name,position,varargin)
        add_block(['simulink/' library],[model '/' name],'Position',position,varargin{:});
    end

    function line(source,destination)
        add_line(model,source,destination,'autorouting','on');
    end
end
