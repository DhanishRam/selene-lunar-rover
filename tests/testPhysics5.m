function testPhysics5(runBridge,runSimscape,runLoop)
%TESTPHYSICS5 Independent telemetry audit. Set optional flags for live tests.
if nargin<1,runBridge=false;end
if nargin<2,runSimscape=false;end
if nargin<3,runLoop=false;end
root=fileparts(fileparts(mfilename('fullpath')));
base=fullfile(root,'documentation','evidence','v5');
q=readtable(fullfile(base,'physics-drive.csv'));
assert(height(q)==321 && max(abs(diff(q.t)-.05))<1e-8);
assert(q.parked(end)==1 && q.speed(end)==0 && all(q.stop==0));
assert(abs((q.wh(1)-q.wh(end))*3600-dot(diff(q.t),q.power(2:end)))<5e-6);
fields=string(q.Properties.VariableNames);
normal=q{:,startsWith(fields,'normal_')};
torque=q{:,startsWith(fields,'torque_')};
assert(size(normal,2)==6 && all(normal>=0,'all') && max(abs(torque),[],'all')<=.95);
weight=27.2*1.62./sqrt(1+tan(q.pitch).^2+tan(q.roll).^2);
assert(max(abs(sum(normal,2)-weight))<1e-6);
a=readtable(fullfile(base,'physics-runs.csv'),'TextType','string','VariableNamingRule','preserve');
assert(height(a)==60 && sum(a.final_park)==55);
cases=a{:,1};
assert(all((a.final_park==0)==(cases=="low_grip_descent")));
assert(all(a.braking_travel_m(cases=="brake")<a.braking_travel_m(cases=="descent")));
assert(max(abs(a.x_before_m(cases=="fine")-a.x_before_m(cases=="crest")))<.01);
% Verify the analytical specialisation against the unmodified v4 source.
setupSelene();
comparison=readtable(fullfile(base,'physics-comparison.csv'));
c=roverConfig();c.capacity=.75;
for j=1:height(comparison)
    original=[0 0 0 0 0 c.capacity];
    for k=1:180
        if k==121,position=original(1);end
        demand=(k<=120)*comparison.speed_mps(j)/c.radius;
        original=roverStep(original,[demand demand],[0 0],6,c);
    end
    assert(abs(original(1)-comparison.light_x_m(j))<1e-7);
    assert(abs(original(1)-position-comparison.light_brake_m(j))<1e-7);
    assert(abs(c.capacity-original(6)-comparison.light_Wh(j))<1e-7);
end
% Native implementation compared with committed Python telemetry.
s=v5.roverInitial([0 0 0]);
for n=0:319
    v=.52*(n<272);w=.22*(n>=196 && n<235)-.16*(n>=235 && n<268);
    [s,state]=v5.roverStep(s,[],[v w]);
    k=n+2;
    assert(norm(s(1:3)-[q.x(k) q.y(k) q.yaw(k)])<1e-5);
    assert(abs(state.wh-q.wh(k))<1e-6 && abs(state.pitch-q.pitch(k))<1e-5);
    assert(max(abs(state.normal-normal(k,:)))<1e-4);
end
if runLoop
    [response,file]=v5.physicalLoop();
    assert(isfile(file) && response.truth.Data(end,1)>3);
    assert(response.truth.Data(end,29)==1 && size(response.sensors.Data,2)==2);
    reference=readtable(fullfile(base,'physics-site01-tile13.csv'));
    assert(max(abs(response.truth.Data(:,1)-reference.x))<1e-4);
    assert(max(abs(response.truth.Data(:,2)-reference.y))<1e-4);
    [~,builtModel]=fileparts(file);
    assert(strcmp(get_param(builtModel,'FileName'),file));
    close_system(builtModel,0);
end
if runBridge
    live=v5.physicalReplay();
    assert(isequal(size(q),size(live)) && max(abs(live.x-q.x))<1e-6);
    t=(0:.05:8)';
    m=v5.lunarTerrain(struct('site','Site01','tile',13));
    u=v5.physicalReplay(m,[t .4*(t<6) zeros(size(t))]);
    assert(height(u)==numel(t) && u.x(end)>3 && u.parked(end)==1);
end
if runSimscape
    [mdl,folder]=v5.buildMultibody(true);
    assert(isfile(fullfile(folder,'bench.mat')));
    close_system(mdl,0);
end
fprintf('Physics evidence checked. Python bridge %d, Simscape %d, Simulink %d.\n',runBridge,runSimscape,runLoop);
end
