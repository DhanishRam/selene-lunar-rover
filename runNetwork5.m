function T=runNetwork5(fault,reuse,campaign)
%RUNNETWORK5 Real local DDS feedback from Simscape on a gridded NASA segment.
% The controller receives sensor messages only. Ground truth is scored here.
% Use runStudy5("grid") for the fixed 50-case follow-up.
if nargin==0,fault=false;end
if nargin<3,campaign=false;end
if nargin<2,reuse=false;end
root=setupSelene();addpath(fullfile(root,'models','v5'));
dest=fullfile(root,'results','v5');if ~isfolder(dest),mkdir(dest);end
name='network';if fault,name='network-loss';end
model='selene5GridBench';
assert(~bdIsLoaded(model),'Close the SELENE bench first.');
raw=selene5Config('Site01',13,'nominal','rule','six');raw.speed=.21;raw.turnLimit=.16;
map=v5.lunarTerrain(raw);map.goal=[3 12];
map.riskPenalty=(27.2*1.62/.78)*map.slope.^2/3600;
assert(~any(map.missing,'all'));
cache=fullfile(dest,'grid', [model '.slx']);
if reuse && isfile(cache) && isfile([cache '.ready'])
    load_system(cache);cleanup=onCleanup(@()release(model));
    bus=get_param([model '/SELENE ROS 2'],'Handle');
else
    % A unique working filename keeps the level-plane model out of the
    % simulation and prevents shadowing when a cached setup is reloaded.
    if ~isfolder(fileparts(cache)),mkdir(fileparts(cache));end
    source=fullfile(root,'models','v5','selene5LunarBench.slx');
    if isfile([cache '.ready']),delete([cache '.ready']);end
    copyfile(source,cache);
    load_system(cache);
    cleanup=onCleanup(@()release(model));
    load_system('nesl_utility');load_system('sm_lib');load_system('simulink');
    set_param(model,'StopTime','9','MaxStep','0.003','RelTol','5e-5');
    if isfield(get_param(model,'ObjectParameters'),'SimMechanicsOpenEditorOnUpdate')
        set_param(model,'SimMechanicsOpenEditorOnUpdate','off');
    end
    % Local x,y origin at the start. Keep original grade and avoid pre-penetration.
    Z=map.z-map.z(13,3)-.045;
    replace_block(model,'SearchDepth',1,'Name','Level plane','sm_lib/Curves and Surfaces/Grid Surface','noprompt');
    set_param([model '/Level plane'],'XGridVector','-2:34','YGridVector','-12:12',...
        'ZHeights',mat2str(Z',15));
    labels={'left_front','left_middle','left_rear','right_front','right_middle','right_rear'};
    theta=(0:31)'*2*pi/32;rim=.14*[cos(theta) sin(theta) zeros(32,1)];
    for k=1:6
        id=labels{k};
        replace_block(model,'SearchDepth',1,'Name',[id '_disk'],'sm_lib/Curves and Surfaces/Point Cloud','noprompt');
        set_param([model '/' id '_disk'],'CoordinatesMatrix',mat2str(rim,14));
        set_param([model '/' id '_contact'],'NormalStiffness','8000','NormalDamping','85',...
            'NormalTransitionRegionWidth','0.001','CoefficientOfStaticFriction','0.6',...
            'CoefficientOfDynamicFriction','0.45','FrictionalCriticalVelocity','0.025');
    end
    % x, y, vx, vy, quaternion, body yaw rate, 6 wheel rates and 6 torque limits.
    mux=add_block('simulink/Signal Routing/Mux',[model '/Observations'],'Inputs','18');
    bus=add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/SELENE ROS 2'],...
        'FunctionName','seleneBus5');
    demux=add_block('simulink/Signal Routing/Demux',[model '/References'],'Outputs','10');
    wire(model,mux,1,bus,1);wire(model,bus,1,demux,1);
    fields={'PxSensePosition','PySensePosition','PxSenseVelocity','PySenseVelocity','SphSensePosition','SphSenseVelocityZ'};
    units={'m','m','m/s','m/s','1','rad/s'};
    for k=1:6
        base=[model '/free_base'];p=simscape.connectionPortProperties(base);
        set_param(base,fields{k},'on');p2=simscape.connectionPortProperties(base);
        port=setdiff(string({p2.Name}),string({p.Name}));assert(isscalar(port));
        cv=add_block('nesl_utility/PS-Simulink Converter',[model '/' fields{k}],'Unit',units{k});
        pin=simscape.connectionPortProperties(cv);
        simscape.addConnection(base,port(1),cv,pin(1).Name);
        wire(model,cv,1,mux,k);
    end
    j=6;
    for k=1:6
        id=labels{k};
        wire(model,[model '/' id '_velocity'],1,mux,k+6);
        wire(model,[model '/' id '_limit'],1,mux,k+12);
        swap(model,id,demux,k);
        if ~ismember(k,[2 5]),j=j+1;swap(model,[id '_steering'],demux,j);end
    end
    save_system(model,cache);
    fid=fopen([cache '.ready'],'w');assert(fid>=0);fclose(fid);
    fprintf('Assembled grid and sensors.\n');
end
old=getenv('ROS_LOCALHOST_ONLY');restore=onCleanup(@()setenv('ROS_LOCALHOST_ONLY',old));
setenv('ROS_LOCALHOST_ONLY','1');
fprintf('Starting two localhost ROS 2 nodes.\n');
link=v5.feedbackBus(raw,map,fault);
fprintf('DDS warm-up complete.\n');
% Disconnect the nested callback before closing the model. The callback
% otherwise retains the workspace, model cleanup guards and ROS entities.
set_param(bus,'UserData',struct('update',@update),'UserDataPersistent','off');
records={};n=0;powerWh=0;lastV=0;stream=[];points=[];
try
    if campaign
        T=series();
    else
        [T,wall]=drive(413);
        writetable(T,fullfile(dest,[name '.csv']));
        metrics=score(T,wall,fault);
        fprintf('Local grid and DDS %d ticks in %.3f s. Final speed %.5f. Error %.4f m.\n',...
            height(T),wall,T.speed(end),metrics.errorM);
        assert(metrics.passed,'SELENE:grid','The pilot missed a criterion. See results/v5.');
    end
catch problem
    release(model);
    rethrow(problem)
end
release(model);

    function scores=series()
        % Fixed in documentation/GRID-PROTOCOL5.md. Reuse the DDS entities
        % only. New model initial conditions and estimation for each run.
        % Exercise the estimator and dispatch with stationary packets before
        % timing any trial. A restart discards this entire training state.
        for warm=1:10
            link.exchange(warm,[zeros(1,7) 4 raw.capacity],[0 0],4*ones(1,31));
        end
        tiles=[7 13 18 20 23];sites=["Site01" "Site01" "Site01" "Site01" "Site04"];
        scores=table();outdir=fullfile(dest,'segments');
        if ~isfolder(outdir),mkdir(outdir);end
        % Resume only an intact, ordered prefix after a process interruption.
        % Keep prior summary fields exactly as written. Never replace a
        % completed failure in order to improve the reported count.
        completed=0;caseID=0;
        if campaign==2
            scores=readtable(fullfile(dest,'grid.csv'),'TextType','string');
            completed=height(scores);
            assert(completed<50 && isequal(scores.id,(1:completed)'));
            for flag=["loss" "guardOK" "positionOK" "motionOK" "passed"]
                scores.(flag)=logical(scores.(flag));
            end
        end
        for idx=1:numel(tiles)
            raw=selene5Config(sites(idx),tiles(idx),'nominal','rule','six');
            raw.speed=.21;raw.turnLimit=.16;
            map=v5.lunarTerrain(raw);map.goal=[3 12];
            map.riskPenalty=(27.2*1.62/.78)*map.slope.^2/3600;
            assert(~any(map.missing,'all'));
            grid=map.z-map.z(13,3)-.075;
            set_param([model '/Level plane'],'ZHeights',mat2str(grid',15));
            for seed=501:505
                for loss=[false true]
                    caseID=caseID+1;
                    if caseID<=completed
                        assert(scores.site(caseID)==sites(idx) && scores.tile(caseID)==tiles(idx) && ...
                            scores.seed(caseID)==seed && scores.loss(caseID)==loss);
                        done=readtable(fullfile(outdir,sprintf('run-%02d.csv',caseID)));
                        assert(height(done)==181 && isequal(done.tick,(1:181)'));
                        continue
                    end
                    link.restart(raw,map,loss);
                    [trace,elapsed]=drive(seed);
                    id=height(scores)+1;
                    writetable(trace,fullfile(outdir,sprintf('run-%02d.csv',id)));
                    keys=struct('id',id,'site',sites(idx),'tile',tiles(idx),'seed',seed,'loss',loss);
                    row=[struct2table(keys) struct2table(score(trace,elapsed,loss))];
                    scores=[scores;row]; %#ok<AGROW>
                    writetable(scores,fullfile(dest,'grid.csv'));
                    fprintf('Grid study %d/50. Final %.4f m/s, error %.3f m, passed %d.\n', ...
                        id,row.endSpeed,row.errorM,row.passed);
                end
            end
        end
        fprintf('Completed %d grid runs, %d met motion and command criteria.\n',height(scores),sum(scores.passed));
    end

    function [data,elapsed]=drive(seed)
        records=cell(201,1);n=0;powerWh=0;lastV=0;stream=RandStream('mt19937ar','Seed',seed);
        points=obstacles(map);
        clock=tic;out=sim(model);elapsed=toc(clock);
        assert(out.tout(end)>8.99 && n==181);
        data=struct2table(vertcat(records{1:n}));
    end
    function commands=update(t,r)
        n=n+1;assert(abs(t-(n-1)*.05)<1e-6);
        q=r(5:8);yaw=atan2(2*(q(1)*q(4)+q(2)*q(3)),1-2*sum(q(3:4).^2));
        roll=atan2(2*(q(1)*q(2)+q(3)*q(4)),1-2*sum(q(2:3).^2));
        pitch=asin(max(-1,min(1,2*(q(1)*q(3)-q(4)*q(2)))));
        pos=map.start+r(1:2);speed=norm(r(3:4));v=r(3:4)*[cos(yaw);sin(yaw)];
        omega=r(10:15);tau=r(16:21);
        if ~campaign && mod(n,20)==1,fprintf('Grid tick %d, travel %.3f m, speed %.3f m per s.\n',n,r(1),speed);end
        if n>1,powerWh=powerWh+.05*(8+sum(max(0,tau.*omega))/.78)/3600;end
        a=[pos yaw omega([2 5]) raw.capacity-powerWh];
        beams=v5.scan(a,points,.008*randn(stream,1,31));
        z=observeRover(a,(v-lastV)/.05,r(9)+.002,min(beams(13:19)),...
            mod(n,10)==0,map.landmarks,randn(stream,1,9),raw);lastV=v;
        z(9)=min(raw.capacity,z(9)+.0002*randn(stream));
        tilt=[roll -pitch]+.0015*randn(stream,1,2);
        [commands,d]=link.exchange(n,z,tilt,beams);
        records{n}=struct('tick',n,'time',t,'x',pos(1),'y',pos(2),'speed',speed,'yaw',yaw,...
            'pitch',pitch,'roll',roll,'Wh',powerWh,'estX',d.pose(1),'estY',d.pose(2),...
            'vCmd',d.u(1),'yawCmd',d.u(2),'mode',string(d.mode),'watchdog',d.stopped,...
            'fix',d.fix,'latencyMs',d.ms,'omega',omega,'tau',tau);
    end
end
function swap(model,id,demux,k)
delete_line(model,[id '_reference/1'],[id '_error/1']);delete_block([model '/' id '_reference']);
wire(model,demux,k,[model '/' id '_error'],1);
end
function wire(model,a,ka,b,kb)
p=get_param(a,'PortHandles');q=get_param(b,'PortHandles');
add_line(model,p.Outport(ka),q.Inport(kb),'autorouting','off');
end
function release(model)
if bdIsLoaded(model)
    h=getSimulinkBlockHandle([model '/SELENE ROS 2']);
    if h>0,set_param(h,'UserData',[]);end
    close_system(model,0);
end
end

function s=score(T,elapsed,loss)
s.samples=height(T);s.seconds=elapsed;s.rtf=9/elapsed;
s.endX=T.x(end);s.endY=T.y(end);s.errorM=hypot(3-s.endX,12-s.endY);
s.peakSpeed=max(T.speed);s.endSpeed=T.speed(end);s.tailSpeed=max(T.speed(end-8:end));
s.Wh=T.Wh(end);s.rmseM=sqrt(mean((T.x-T.estX).^2+(T.y-T.estY).^2));
s.peakRoll=max(abs(rad2deg(T.roll)));s.peakPitch=max(abs(rad2deg(T.pitch)));
s.guardTick=0;
if any(T.watchdog),s.guardTick=find(T.watchdog,1);end
if loss
    s.guardOK=s.guardTick==52 && all(T.watchdog(52:end)) && ...
        all(T.vCmd(52:end)==0 & T.yawCmd(52:end)==0);
    s.positionOK=s.endX<2.8;
    delivered=1:47;
else
    s.guardOK=~any(T.watchdog);
    s.positionOK=s.errorM<.35;
    delivered=1:height(T);
end
s.medianMs=median(T.latencyMs(delivered));s.maxMs=max(T.latencyMs(delivered));
s.motionOK=s.peakSpeed>.06 && s.tailSpeed<.025;
s.passed=all(isfinite(T.x)) && s.motionOK && s.guardOK && s.positionOK;
end
