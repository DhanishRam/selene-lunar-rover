function result = checkDrive(id,showOverlay)
%CHECKDRIVE Execute one SELENE regression. checkDrive(30,true) plots replays.
if nargin < 2, showOverlay = false; end
result = [];
c = roverConfig();
s = [0 0 0 0 0 c.capacity];
dt = c.dt;
ticks = round(60/dt);
switch id
    case 21  % An idle rover holds a nontrivial launch pose.
        s(1:3) = [4 9 -1.2];
        out = runConstant(s,[0 0],ticks,c);
        assert(norm(out(1:5)-s(1:5)) < 1e-12);
    case 22  % Analytic straight line with no initial acceleration transient.
        s(3:5) = [pi/3 4 4];
        out = runConstant(s,s(4:5),ticks,c);
        expected = 60*c.radius*4*[cos(s(3)) sin(s(3))];
        assert(norm(out(1:2)-expected) < 1e-9 && abs(out(3)-s(3)) < 1e-12);
    case 23  % Midpoint chord approximation against the continuous circle.
        s(4:5) = [3 5];
        v = 4*c.radius;
        rate = 2*c.radius/c.track;
        for k = 1:ticks
            s = roverStep(s,[3 5],[0 0],0,c);
            angle = k*dt*rate;
            xy = v/rate*[sin(angle) 1-cos(angle)];
            assert(norm(s(1:2)-xy) < 1e-4 && abs(wrapped(s(3)-angle)) < 1e-10);
        end
    case 24
        s(4:5) = [-4 4];
        out = runConstant(s,s(4:5),ticks,c);
        assert(norm(out(1:2)) < 1e-12 && abs(out(3)) <= pi);
        assert(abs(wrapped(out(3)-60*8*c.radius/c.track)) < 1e-10);
    case 25  % Curvature is preserved even when only one motor would clip.
        u = wheelController(1,2,c);
        assert(abs(u(2)-c.maxWheel) < 1e-12);
        assert(abs(u(1)/u(2)-(1-c.track)/(1+c.track)) < 1e-12);
        out = runConstant(s,[100 -100],100,c);
        assert(isequal(out(4:5),[c.maxWheel -c.maxWheel]));
    case 26
        for k = 1:30
            s = roverStep(s,[8 -8],[0 0],0,c);
            expected = min(c.maxWheel,k*c.wheelAccel*dt)*[1 -1];
            assert(norm(s(4:5)-expected) < 1e-12);
        end
        s(4:5) = [0.3 -0.3];
        s = roverStep(s,[-8 8],[0 0],0,c);
        assert(all(s(4:5)==0),'Reversals must brake to rest first.');
    case 27
        s(4:5) = c.maxWheel;
        n = ceil(c.maxWheel/(dt*c.brakeAccel));
        for k = 1:n+1
            s = roverStep(s,[0 0],[0 0],0,c);
            expected = max(0,c.maxWheel-k*dt*c.brakeAccel);
            assert(all(abs(s(4:5)-expected)<1e-12));
        end
        assert(all(s(4:5)==0) && s(1)>0 && s(1)<c.radius*c.maxWheel*n*dt/2);
    case 28
        s(4:5) = [4 4];
        [out,p] = roverStep(s,[4 4],[0.5 0],0,c);
        yaw = 2*c.radius/c.track;
        assert(abs(out(3)-yaw*dt) < 1e-12 && out(2)>0);
        assert(abs(p-c.idleW-c.turnW*yaw-c.slipW*2*c.radius) < 1e-12);
    case 30
        result = compareModels(c,showOverlay);
    case 31
        out = runConstant(s,[0 0],ticks,c);
        assert(abs(out(6)-(c.capacity-60*c.idleW/3600)) < 1e-12);
    case 32
        [forward,p0] = roverStep(s,[4 4],[0 0],0,c);
        [rotation,p] = roverStep(s,[-4 4],[0 0],0,c);
        assert(rotation(6)<forward(6) && abs(p-p0-c.turnW*rotation(3)/dt)<1e-12);
    case 33  % Resistance costs energy in either direction.
        s(4:5) = [-5 -5];
        [out,p] = roverStep(s,s(4:5),[0 0],7,c);
        assert(out(1)<0 && abs(p-c.idleW-7*5*c.radius)<1e-12);
        assert(abs(out(6)-s(6)+p*dt/3600)<1e-12);
    case 34
        s(6) = c.idleW*dt/7200;
        out = runConstant(s,[0 0],1,c);
        assert(out(6)==0);
        out = runConstant(out,[8 8],100,c);
        assert(all(out(1:6)==0),'An empty battery must prevent restart.');
    otherwise
        error('SELENE:DriveTest','Test T%d is not a drive check.',id);
end
end

function s = runConstant(s,target,n,c)
for k = 1:n
    s = roverStep(s,target,[0 0],0,c);
end
end

function a = wrapped(a)
a = atan2(sin(a),cos(a));
end

function report = compareModels(c,showOverlay)
root = fileparts(fileparts(mfilename('fullpath')));
oldPath = path;
restorePath = onCleanup(@() path(oldPath));
addpath(fullfile(root,'navigation'));
controller = 'motionController';
dynamics = 'roverDynamics';
closeController = loadForTest(root,controller); %#ok<NASGU>
closeDynamics = loadForTest(root,dynamics); %#ok<NASGU>
t = (0:round(60/c.dt))'*c.dt;
cases = ["Straight";"Arc";"Spin";"Braking";"Asymmetric slip"; ...
    "Slip slowdown";"Obstacle stop";"Waypoints";"Depletion"];
errors = zeros(numel(cases),6);
for k = 1:numel(cases)
    [vw,environment,commands,states,power] = reference(cases(k),t,c);
    actualCommands = replay(controller,t,vw);
    plant = replay(dynamics,t,[actualCommands environment]);
    distance = vecnorm(plant(:,1:2)-states(:,1:2),2,2);
    heading = rad2deg(wrapped(plant(:,3)-states(:,3)));
    charge = 100*(plant(:,6)-states(:,6))/c.capacity;
    errors(k,:) = [max(distance), max(abs(heading)), max(abs(charge)), ...
        max(abs(actualCommands-commands),[],'all'), ...
        max(abs(plant(:,4:5)-states(:,4:5)),[],'all'), ...
        max(abs(plant(1:end-1,7)-power))];
    assert(all(errors(k,:) <= [0.01 0.1 0.1 1e-10 1e-10 1e-9]), ...
        'Drive mismatch for %s. Errors %s',cases(k),mat2str(errors(k,:)));
    if showOverlay
        row = mod(k-1,3)+1;
        if row == 1
            fig = figure('Name',sprintf('SELENE drive agreement %d',ceil(k/3)), ...
                'Position',[50 50 1080 720]);
            theme(fig,'light');
            panel = tiledlayout(fig,3,3,'TileSpacing','compact');
        end
        plotRun(panel,row,cases(k),t,states,plant,c);
    end
end
report = array2table(errors,'VariableNames',{'Position_m','Heading_deg', ...
    'Charge_pp','Command_rad_s','Wheel_rad_s','Load_W'},'RowNames',cellstr(cases));
end

function cleanup = loadForTest(root,m)
file = fullfile(root,'rover',[m '.slx']);
if bdIsLoaded(m)
    assert(strcmp(get_param(m,'FileName'),file) && strcmp(get_param(m,'Dirty'),'off'), ...
        'Close the modified or conflicting %s before checking the saved model.',m);
    cleanup = [];
else
    load_system(file);
    cleanup = onCleanup(@() close_system(m,0));
end
end

function signals = replay(m,t,inputs)
in = Simulink.SimulationInput(m);
in = setExternalInput(in,[t inputs]);
out = sim(in);
assert(isequal(size(out.tout),size(t)) && max(abs(out.tout-t)) < 1e-10, ...
    'Time samples differ in %s.',m);
signals = out.yout;
end

function [vw,env,u,s,p] = reference(name,t,c)
n = numel(t);
vw = zeros(n,2);
env = repmat([0 0 5],n,1); % Left slip, right slip, resistance (N).
route = [];
switch name
    case "Straight"
        vw(:,1) = 0.84;
    case "Arc"
        vw(:,:) = repmat([0.6 0.35],n,1);
    case "Spin"
        vw(:,2) = -1.4;
    case "Braking"
        vw(t<18,1) = 1.4;
        vw(t>=24 & t<40,1) = -0.7;
    case "Asymmetric slip"
        vw(:,1) = 0.7;
        env(:,1:2) = repmat([0.34 0.08],n,1);
    case "Slip slowdown"
        vw(:,1) = 0.86;
        env(t>=8 & t<22,1) = 0.6;
        env(t>=8 & t<22,2) = 0.4;
        vw(t>=9 & t<25,1) = 0.24;
    case "Obstacle stop"
        vw(t<10,1) = 0.94;
        vw(t>=13 & t<16,2) = 1.1;
        vw(t>=16 & t<26,1) = 0.8;
    case "Waypoints"
        route = [8 0;8 6;1 6;1 2];
    case "Depletion"
        vw(:,1) = 1.2;
        vw(:,2) = 0.3;
        env(:,3) = 55;
    otherwise
        error('SELENE:DriveReplay','Unknown replay %s.',name);
end
s = zeros(n,6);
s(1,6) = c.capacity;
p = zeros(n-1,1);
u = zeros(n,2);
odometry = [0 0 0]; % Known launch pose, ideal wheel encoders in this fixture.
for i = 1:n
    if ~isempty(route)
        if norm(odometry(1:2)-route(1,:)) < 0.23
            route(1,:) = [];
        end
        vw(i,:) = followRoute(route,odometry,0.86);
    end
    u(i,:) = wheelController(vw(i,1),vw(i,2),c);
    if i < n
        [s(i+1,:),p(i)] = roverStep(s(i,:),u(i,:),env(i,1:2),env(i,3),c);
        rim = c.radius*s(i+1,4:5);
        step = (rim(1)+rim(2))*0.5*c.dt;
        delta = (rim(2)-rim(1))/c.track*c.dt;
        mid = odometry(3)+delta/2;
        odometry = odometry+[step*cos(mid) step*sin(mid) delta];
        odometry(3) = mod(odometry(3)+pi,2*pi)-pi;
    end
end
assert(isempty(route),'The reference waypoint tracker failed to finish.');
if name=="Depletion"
    assert(all(s(end,4:6)==0),'Reference did not deplete and stop.');
end
end

function plotRun(panel,k,name,t,s,y,c)
x1 = [s(:,1), t, t]; x2 = [y(:,1), t, t];
y1 = [s(:,2), unwrap(s(:,3)), 100*s(:,6)/c.capacity];
y2 = [y(:,2), unwrap(y(:,3)), 100*y(:,6)/c.capacity];
labels = ["Path (m)" "Unwrapped heading (rad)" "Battery (%)"];
for j = 1:3
    ax = nexttile(panel);
    traces = plot(ax,x1(:,j),y1(:,j),'-',x2(:,j),y2(:,j),'--','LineWidth',1.5);
    grid(ax,'on');
    axis(ax,'padded');
    if k==1, title(ax,labels(j)); end
    if j==1
        ylabel(ax,name);
        if ~any(y1(:,j)) && any(x1(:,j))
            ylim(ax,0.32*diff(xlim(ax))*[-1 1]);
        end
        daspect(ax,[1 1 1]);
        traces(2).Marker = 'o';
        traces(2).MarkerIndices = [1 numel(t)];
    end
    if k==1 && j==3, legend(ax,'MATLAB','Simulink','Location','northeast'); end
    if k==3 && j>1, xlabel(ax,'Time (s)'); end
end
end
